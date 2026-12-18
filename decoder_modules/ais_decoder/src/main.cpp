#include <imgui.h>
#include <config.h>
#include <core.h>
#include <gui/gui.h>
#include <gui/style.h>
#include <gui/tuner.h>
#include <signal_path/signal_path.h>
#include <module.h>
#include <dsp/sink/handler_sink.h>
#include <utils/flog.h>
#include <utils/net.h>
#include <atomic>
#include <ctime>
#include <deque>
#include <map>
#include <mutex>
#include <set>
#include <decoder_probe.h>
#include "ais_dsp.h"
#include "ais_parser.h"

#define CONCAT(a, b) ((std::string(a) + b).c_str())

SDRPP_MOD_INFO{
    /* Name:            */ "ais_decoder",
    /* Description:     */ "AIS (GMSK 9600) decoder, both channels from one VFO",
    /* Author:          */ "CR34L",
    /* Version:         */ 0, 1, 0,
    /* Max instances    */ -1
};

ConfigManager config;

// One VFO centred on 162.000 MHz covers AIS 1 (161.975) and AIS 2 (162.025). A third sub-channel at the
// VFO centre makes the decoder also work when the VFO sits on one of the channels (e.g. moved there by
// Signal Analysis).
#define AIS_SAMPLERATE      96000.0
#define AIS_VFO_BANDWIDTH   62500.0
#define AIS_CHAN_BANDWIDTH  25000.0
#define AIS_CENTER_FREQ     162.000e6
#define AIS_FREQ_A          161.975e6
#define AIS_FREQ_B          162.025e6
#define AIS_MAX_MESSAGES    500
#define AIS_UDP_HOST        "127.0.0.1"
#define AIS_UDP_PORT        10110

static const double SUB_OFFSETS[3] = { -25000.0, 0.0, 25000.0 };

// Sidebar / VFO icon: a small ship
static void drawShipIcon(ImDrawList* dl, ImVec2 c, float size, ImU32 color, void* ctx) {
    float s = size * 0.5f;
    ImVec2 hull[4] = { ImVec2(c.x - s * 0.95f, c.y + s * 0.20f), ImVec2(c.x + s * 0.95f, c.y + s * 0.20f),
                       ImVec2(c.x + s * 0.60f, c.y + s * 0.70f), ImVec2(c.x - s * 0.60f, c.y + s * 0.70f) };
    dl->AddConvexPolyFilled(hull, 4, color);
    dl->AddRectFilled(ImVec2(c.x - s * 0.45f, c.y - s * 0.25f), ImVec2(c.x + s * 0.35f, c.y + s * 0.12f), color);
    dl->AddRectFilled(ImVec2(c.x - s * 0.15f, c.y - s * 0.75f), ImVec2(c.x + s * 0.10f, c.y - s * 0.30f), color);
}

class AISDecoderModule : public ModuleManager::Instance {
public:
    AISDecoderModule(std::string name) : rx(AIS_SAMPLERATE, std::vector<double>(SUB_OFFSETS, SUB_OFFSETS + 3)) {
        this->name = name;

        config.acquire();
        if (!config.conf.contains(name)) { config.conf[name] = json::object(); }
        if (config.conf[name].contains("udp")) { udpEnabled = config.conf[name]["udp"]; }
        config.release(true);
        if (udpEnabled) { openUdp(); }

        rx.onMessage = [this](int ch, const std::vector<uint8_t>& p) { messageHandler(ch, p); };

        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, 0, AIS_VFO_BANDWIDTH, AIS_SAMPLERATE, AIS_VFO_BANDWIDTH, AIS_VFO_BANDWIDTH, true);
        vfo->setSnapInterval(500);
        sink.init(vfo->output, sinkHandler, this);
        sink.start();

        gui::menu.registerEntry(name, menuHandler, this, this);
        gui::menu.setEntryIcon(name, drawShipIcon, NULL, ImVec4(0.35f, 0.70f, 0.95f, 1.0f));
        core::modComManager.registerInterface("ais_decoder", name, moduleInterfaceHandler, this);
    }

    ~AISDecoderModule() {
        core::modComManager.unregisterInterface(name);
        gui::menu.removeEntry(name);
        gui::menu.clearEntryIcon(name);
        if (enabled) {
            sink.stop();
            sigpath::vfoManager.deleteVFO(vfo);
        }
        std::lock_guard<std::mutex> lck(udpMtx);
        if (udp) { udp->close(); udp.reset(); }
    }

    void postInit() {}

    void enable() {
        if (enabled) { return; }
        double bw = gui::waterfall.getBandwidth();
        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, std::clamp<double>(0, -bw / 2.0, bw / 2.0), AIS_VFO_BANDWIDTH, AIS_SAMPLERATE, AIS_VFO_BANDWIDTH, AIS_VFO_BANDWIDTH, true);
        vfo->setSnapInterval(500);
        sink.setInput(vfo->output);
        sink.start();
        enabled = true;
    }

    void disable() {
        if (!enabled) { return; }
        sink.stop();
        sigpath::vfoManager.deleteVFO(vfo);
        vfo = NULL;
        enabled = false;
    }

    bool isEnabled() {
        return enabled;
    }

private:
    struct LogEntry {
        std::string time;
        std::string chan;
        ais::Message msg;
        std::string nmea;
    };

    struct Vessel {
        uint32_t mmsi = 0;
        std::string cls, name, callsign, destination;
        int shipType = -1;
        int navStatus = -1;
        bool hasPos = false;
        double lat = 0, lon = 0, sog = -1, cog = -1;
        int count = 0;
        time_t lastSeen = 0;
    };

    static void sinkHandler(dsp::complex_t* data, int count, void* ctx) {
        AISDecoderModule* _this = (AISDecoderModule*)ctx;
        if (_this->clearRequested.exchange(false)) { _this->rx.resetStats(); }
        // absolute frequency of the VFO centre, for the A/B channel names
        if (_this->vfo) { _this->vfoFreq = gui::waterfall.getCenterFrequency() + _this->vfo->getOffset(); }
        const uint64_t ok0 = _this->rx.framesOk(), bad0 = _this->rx.framesBad();
        _this->rx.process((const std::complex<float>*)data, (size_t)count);
        _this->probeOk += (uint32_t)(_this->rx.framesOk() - ok0);
        _this->probeBad += (uint32_t)(_this->rx.framesBad() - bad0);
        _this->framesOk = _this->rx.framesOk();
        _this->framesBad = _this->rx.framesBad();
    }

    std::string channelName(int ch) {
        double f = vfoFreq + SUB_OFFSETS[ch];
        if (std::fabs(f - AIS_FREQ_A) < 6000.0) { return "A"; }
        if (std::fabs(f - AIS_FREQ_B) < 6000.0) { return "B"; }
        return "";
    }

    void messageHandler(int ch, const std::vector<uint8_t>& payload) {
        LogEntry e;
        if (!ais::parse(payload, e.msg)) { return; }
        e.chan = channelName(ch);
        if (e.chan == "A") { chanCount[0]++; }
        else if (e.chan == "B") { chanCount[1]++; }

        std::vector<std::string> sentences = ais::toNmea(payload, e.chan, nmeaSeq++);
        for (auto& s : sentences) { e.nmea += s + "\n"; }
        if (!e.nmea.empty()) { e.nmea.pop_back(); }

        {
            std::lock_guard<std::mutex> lck(udpMtx);
            if (udpEnabled && udp && udp->isOpen()) {
                for (auto& s : sentences) { udp->sendstr(s + "\r\n"); }
            }
        }

        time_t now = time(NULL);
        tm ltm;
        localtime_r(&now, &ltm);
        char tbuf[32];
        strftime(tbuf, sizeof(tbuf), "%H:%M:%S", &ltm);
        e.time = tbuf;

        {
            std::lock_guard<std::mutex> lck(probeMtx);
            probeVessels.insert(e.msg.mmsi);
        }

        std::lock_guard<std::mutex> lck(mtx);
        const ais::Message& m = e.msg;
        Vessel& v = vessels[m.mmsi];
        v.mmsi = m.mmsi;
        if (!m.cls.empty()) { v.cls = m.cls; }
        if (!m.name.empty()) { v.name = m.name; }
        if (!m.callsign.empty()) { v.callsign = m.callsign; }
        if (!m.destination.empty()) { v.destination = m.destination; }
        if (m.shipType >= 0) { v.shipType = m.shipType; }
        if (m.navStatus >= 0) { v.navStatus = m.navStatus; }
        if (m.hasPos) {
            v.hasPos = true;
            v.lat = m.lat;
            v.lon = m.lon;
        }
        if (m.sog >= 0) { v.sog = m.sog; }
        if (m.cog >= 0) { v.cog = m.cog; }
        v.count++;
        v.lastSeen = now;

        messages.push_front(std::move(e));
        while (messages.size() > AIS_MAX_MESSAGES) { messages.pop_back(); }
    }

    void openUdp() {
        std::lock_guard<std::mutex> lck(udpMtx);
        if (udp) { return; }
        try {
            udp = net::openudp(AIS_UDP_HOST, AIS_UDP_PORT);
        }
        catch (const std::exception& e) {
            flog::error("AIS: cannot open UDP output {}:{}: {}", AIS_UDP_HOST, AIS_UDP_PORT, e.what());
            udp.reset();
        }
    }

    void closeUdp() {
        std::lock_guard<std::mutex> lck(udpMtx);
        if (udp) {
            udp->close();
            udp.reset();
        }
    }

    // Decoder probe interface (decoder_probe.h), used by Signal Analysis
    static void moduleInterfaceHandler(int code, void* in, void* out, void* ctx) {
        AISDecoderModule* _this = (AISDecoderModule*)ctx;
        if (code == DECODER_PROBE_CMD_GET_INFO && out) {
            DecoderProbeInfo* info = (DecoderProbeInfo*)out;
            info->version = DECODER_PROBE_VERSION;
            info->system = "AIS";
            info->modulations = "GMSK";
            info->symbolRate = 9600;
            info->bandwidth = AIS_CHAN_BANDWIDTH;
            info->bands = "161.975 / 162.025 MHz";
            info->settleMs = 15000;
            info->modes = "";
        }
        else if (code == DECODER_PROBE_CMD_GET_STATUS && out) {
            DecoderProbeStatus* ps = (DecoderProbeStatus*)out;
            const uint32_t ok = _this->probeOk, bad = _this->probeBad;
            size_t nves;
            {
                std::lock_guard<std::mutex> lck(_this->probeMtx);
                nves = _this->probeVessels.size();
            }
            ps->version = DECODER_PROBE_VERSION;
            ps->synced = ok > 0;
            // CRC-16 plus a parsable message: one is near certain, two are certain
            ps->confidence = ok >= 2 ? 1.0f : ok == 1 ? 0.8f : (bad > 0 ? 0.1f : 0.0f);
            ps->framesOk = ok;
            ps->framesBad = bad;
            ps->mode[0] = 0;
            if (ok > 0) { snprintf(ps->detail, sizeof(ps->detail), "%d vessel%s, %u msgs", (int)nves, nves == 1 ? "" : "s", ok); }
            else { ps->detail[0] = 0; }
        }
        else if (code == DECODER_PROBE_CMD_RESET_STATUS) {
            _this->probeOk = 0;
            _this->probeBad = 0;
            std::lock_guard<std::mutex> lck(_this->probeMtx);
            _this->probeVessels.clear();
        }
        // DECODER_PROBE_CMD_SET_MODE: no modes, ignored
    }

    static std::string ageString(time_t t, time_t now) {
        long d = (long)(now - t);
        char buf[32];
        if (d < 60) { snprintf(buf, sizeof(buf), "%lds", d); }
        else if (d < 3600) { snprintf(buf, sizeof(buf), "%ldm", d / 60); }
        else { snprintf(buf, sizeof(buf), "%ldh%02ldm", d / 3600, (d % 3600) / 60); }
        return buf;
    }

    static void menuHandler(void* ctx) {
        AISDecoderModule* _this = (AISDecoderModule*)ctx;
        float menuWidth = ImGui::GetContentRegionAvail().x;

        if (!_this->enabled) { style::beginDisabled(); }

        if (ImGui::Button(CONCAT("Tune 162.000 MHz (AIS 1 + 2)##ais_tune_", _this->name), ImVec2(menuWidth, 0)) && _this->enabled) {
            tuner::tune(tuner::TUNER_MODE_NORMAL, _this->name, AIS_CENTER_FREQ);
        }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("Both channels (161.975 and 162.025 MHz) are decoded from one VFO centred on 162.000 MHz.\n"
                              "A channel at the VFO centre is decoded as well.");
        }

        uint64_t ok = _this->framesOk, bad = _this->framesBad;
        ImGui::Text("Messages: %llu  CRC errors: %llu", (unsigned long long)ok, (unsigned long long)bad);
        ImGui::Text("AIS 1 (A): %llu  AIS 2 (B): %llu", (unsigned long long)_this->chanCount[0].load(), (unsigned long long)_this->chanCount[1].load());

        char udpLabel[96];
        snprintf(udpLabel, sizeof(udpLabel), "NMEA UDP %s:%d##ais_udp_%s", AIS_UDP_HOST, AIS_UDP_PORT, _this->name.c_str());
        bool udpEn = _this->udpEnabled;
        if (ImGui::Checkbox(udpLabel, &udpEn)) {
            if (udpEn) {
                _this->openUdp();
            }
            else {
                _this->closeUdp();
            }
            {
                std::lock_guard<std::mutex> lck(_this->udpMtx);
                _this->udpEnabled = udpEn;
            }
            config.acquire();
            config.conf[_this->name]["udp"] = udpEn;
            config.release(true);
        }
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Send !AIVDM sentences to %s:%d (OpenCPN, gpsd ...)", AIS_UDP_HOST, AIS_UDP_PORT); }
        ImGui::SameLine();
        if (ImGui::Button(CONCAT("Clear##ais_clear_", _this->name), ImVec2(ImGui::GetContentRegionAvail().x, 0))) {
            std::lock_guard<std::mutex> lck(_this->mtx);
            _this->messages.clear();
            _this->vessels.clear();
            _this->framesOk = 0;
            _this->framesBad = 0;
            _this->chanCount[0] = 0;
            _this->chanCount[1] = 0;
            _this->clearRequested = true;
        }

        {
            std::lock_guard<std::mutex> lck(_this->mtx);
            time_t now = time(NULL);
            ImGuiTableFlags flags = ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_Resizable | ImGuiTableFlags_ScrollY | ImGuiTableFlags_ScrollX | ImGuiTableFlags_SizingFixedFit;

            ImGui::Text("Vessels (%d)", (int)_this->vessels.size());
            if (ImGui::BeginTable(CONCAT("##ais_vessels_", _this->name), 10, flags, ImVec2(0, 220))) {
                ImGui::TableSetupScrollFreeze(1, 1);
                ImGui::TableSetupColumn("MMSI");
                ImGui::TableSetupColumn("Name");
                ImGui::TableSetupColumn("Callsign");
                ImGui::TableSetupColumn("Type");
                ImGui::TableSetupColumn("Lat");
                ImGui::TableSetupColumn("Lon");
                ImGui::TableSetupColumn("SOG");
                ImGui::TableSetupColumn("COG");
                ImGui::TableSetupColumn("Msgs");
                ImGui::TableSetupColumn("Seen");
                ImGui::TableHeadersRow();
                std::vector<const Vessel*> list;
                for (auto& [k, v] : _this->vessels) { list.push_back(&v); }
                std::sort(list.begin(), list.end(), [](const Vessel* a, const Vessel* b) { return a->lastSeen > b->lastSeen; });
                for (auto v : list) {
                    ImGui::TableNextRow();
                    ImGui::TableSetColumnIndex(0);
                    ImGui::Text("%09u", v->mmsi);
                    if (ImGui::IsItemHovered()) {
                        std::string tip = "Class " + (v->cls.empty() ? std::string("?") : v->cls);
                        if (v->shipType >= 0) { tip += "\nShip type " + std::to_string(v->shipType) + " " + ais::shipTypeName(v->shipType); }
                        if (ais::navStatusName(v->navStatus)[0]) { tip += std::string("\nStatus: ") + ais::navStatusName(v->navStatus); }
                        if (!v->destination.empty()) { tip += "\nDestination: " + v->destination; }
                        ImGui::SetTooltip("%s", tip.c_str());
                    }
                    ImGui::TableSetColumnIndex(1);
                    ImGui::TextUnformatted(v->name.c_str());
                    ImGui::TableSetColumnIndex(2);
                    ImGui::TextUnformatted(v->callsign.c_str());
                    ImGui::TableSetColumnIndex(3);
                    if (v->shipType >= 0) { ImGui::Text("%s %s", v->cls.c_str(), ais::shipTypeName(v->shipType)); }
                    else { ImGui::TextUnformatted(v->cls.c_str()); }
                    ImGui::TableSetColumnIndex(4);
                    if (v->hasPos) { ImGui::Text("%.5f", v->lat); }
                    ImGui::TableSetColumnIndex(5);
                    if (v->hasPos) { ImGui::Text("%.5f", v->lon); }
                    ImGui::TableSetColumnIndex(6);
                    if (v->sog >= 0) { ImGui::Text("%.1f", v->sog); }
                    ImGui::TableSetColumnIndex(7);
                    if (v->cog >= 0) { ImGui::Text("%.1f", v->cog); }
                    ImGui::TableSetColumnIndex(8);
                    ImGui::Text("%d", v->count);
                    ImGui::TableSetColumnIndex(9);
                    ImGui::TextUnformatted(ageString(v->lastSeen, now).c_str());
                }
                ImGui::EndTable();
            }

            ImGui::TextUnformatted("Messages");
            if (ImGui::BeginTable(CONCAT("##ais_msgs_", _this->name), 5, flags, ImVec2(0, 220))) {
                ImGui::TableSetupScrollFreeze(0, 1);
                ImGui::TableSetupColumn("Time");
                ImGui::TableSetupColumn("Ch");
                ImGui::TableSetupColumn("Type");
                ImGui::TableSetupColumn("MMSI");
                ImGui::TableSetupColumn("Content");
                ImGui::TableHeadersRow();
                for (auto& e : _this->messages) {
                    ImGui::TableNextRow();
                    ImGui::TableSetColumnIndex(0);
                    ImGui::TextUnformatted(e.time.c_str());
                    ImGui::TableSetColumnIndex(1);
                    ImGui::TextUnformatted(e.chan.empty() ? "?" : e.chan.c_str());
                    ImGui::TableSetColumnIndex(2);
                    ImGui::Text("%d", e.msg.type);
                    ImGui::TableSetColumnIndex(3);
                    ImGui::Text("%09u", e.msg.mmsi);
                    ImGui::TableSetColumnIndex(4);
                    ImGui::TextUnformatted(e.msg.summary.c_str());
                    if (ImGui::IsItemHovered()) { ImGui::SetTooltip("%s", e.nmea.c_str()); }
                }
                ImGui::EndTable();
            }
        }

        if (!_this->enabled) { style::endDisabled(); }
    }

    std::string name;
    bool enabled = true;

    VFOManager::VFO* vfo = NULL;
    dsp::sink::Handler<dsp::complex_t> sink;
    ais::Receiver rx;
    std::atomic<double> vfoFreq{ AIS_CENTER_FREQ };
    std::atomic<bool> clearRequested{ false };
    std::atomic<uint64_t> framesOk{ 0 };
    std::atomic<uint64_t> framesBad{ 0 };
    std::atomic<uint64_t> chanCount[2] = { { 0 }, { 0 } };
    int nmeaSeq = 0;

    // Decoder probe counters since the last DECODER_PROBE_CMD_RESET_STATUS
    std::atomic<uint32_t> probeOk{ 0 };
    std::atomic<uint32_t> probeBad{ 0 };
    std::mutex probeMtx; // guards probeVessels
    std::set<uint32_t> probeVessels;

    std::mutex mtx; // guards messages, vessels
    std::deque<LogEntry> messages;
    std::map<uint32_t, Vessel> vessels;

    std::mutex udpMtx; // guards udp, udpEnabled
    bool udpEnabled = false;
    std::shared_ptr<net::Socket> udp;
};

MOD_EXPORT void _INIT_() {
    json def = json({});
    config.setPath(core::args["root"].s() + "/ais_decoder_config.json");
    config.load(def);
    config.enableAutoSave();
}

MOD_EXPORT ModuleManager::Instance* _CREATE_INSTANCE_(std::string name) {
    return new AISDecoderModule(name);
}

MOD_EXPORT void _DELETE_INSTANCE_(void* instance) {
    delete (AISDecoderModule*)instance;
}

MOD_EXPORT void _END_() {
    config.disableAutoSave();
    config.save();
}
