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
#include <atomic>
#include <ctime>
#include <deque>
#include <fstream>
#include <map>
#include <mutex>
#include <set>
#include <decoder_probe.h>
#include "aprs_dsp.h"
#include "aprs_parser.h"

#define CONCAT(a, b) ((std::string(a) + b).c_str())

SDRPP_MOD_INFO{
    /* Name:            */ "aprs_decoder",
    /* Description:     */ "APRS / AX.25 AFSK1200 decoder",
    /* Author:          */ "CR34L",
    /* Version:         */ 0, 1, 0,
    /* Max instances    */ -1
};

ConfigManager config;

#define APRS_SAMPLERATE     48000.0
#define APRS_BANDWIDTH      12500.0
#define APRS_MAX_PACKETS    500

class APRSDecoderModule : public ModuleManager::Instance {
public:
    APRSDecoderModule(std::string name) : rx(APRS_SAMPLERATE) {
        this->name = name;

        // Per instance log file name
        std::string safe;
        for (char c : name) { safe += (isalnum((unsigned char)c) || c == '-' || c == '_') ? c : '_'; }
        logPath = core::args["root"].s() + "/aprs_log_" + safe + ".txt";

        // Load config
        config.acquire();
        if (!config.conf.contains(name)) { config.conf[name] = json::object(); }
        if (config.conf[name].contains("log")) { logEnabled = config.conf[name]["log"]; }
        config.release(true);

        rx.onPacket = [this](const std::vector<uint8_t>& f) { packetHandler(f); };

        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, 0, APRS_BANDWIDTH, APRS_SAMPLERATE, APRS_BANDWIDTH, APRS_BANDWIDTH, true);
        vfo->setSnapInterval(500);
        sink.init(vfo->output, sinkHandler, this);
        sink.start();

        gui::menu.registerEntry(name, menuHandler, this, this);
        gui::menu.setEntryIcon(name, menuicons::MAP_PIN, ImVec4(0.30f, 0.80f, 0.55f, 1.0f)); // own sidebar/VFO icon
        core::modComManager.registerInterface("aprs_decoder", name, moduleInterfaceHandler, this);
    }

    ~APRSDecoderModule() {
        core::modComManager.unregisterInterface(name);
        gui::menu.removeEntry(name);
        gui::menu.clearEntryIcon(name);
        if (enabled) {
            sink.stop();
            sigpath::vfoManager.deleteVFO(vfo);
        }
        std::lock_guard<std::mutex> lck(mtx);
        if (logFile.is_open()) { logFile.close(); }
    }

    void postInit() {}

    void enable() {
        if (enabled) { return; }
        double bw = gui::waterfall.getBandwidth();
        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, std::clamp<double>(0, -bw / 2.0, bw / 2.0), APRS_BANDWIDTH, APRS_SAMPLERATE, APRS_BANDWIDTH, APRS_BANDWIDTH, true);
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
    struct PacketEntry {
        std::string time;
        aprs::Packet pkt;
    };

    struct Station {
        std::string call;
        bool hasPos = false;
        double lat = 0, lon = 0;
        std::string comment;
        int count = 0;
        time_t lastHeard = 0;
    };

    static void sinkHandler(dsp::complex_t* data, int count, void* ctx) {
        APRSDecoderModule* _this = (APRSDecoderModule*)ctx;
        if (_this->clearRequested.exchange(false)) { _this->rx.resetStats(); }
        const uint64_t ok0 = _this->rx.framesOk(), bad0 = _this->rx.crcErrors();
        _this->rx.processIQ((const float*)data, count);
        _this->probeOk += (uint32_t)(_this->rx.framesOk() - ok0);
        _this->probeBad += (uint32_t)(_this->rx.crcErrors() - bad0);
        _this->framesOk = _this->rx.framesOk();
        _this->crcErrors = _this->rx.crcErrors();
    }

    void packetHandler(const std::vector<uint8_t>& frame) {
        PacketEntry e;
        if (!aprs::parseAx25(frame.data(), (int)frame.size(), e.pkt)) { return; }

        time_t now = time(NULL);
        tm ltm;
        localtime_r(&now, &ltm);
        char tbuf[32];
        strftime(tbuf, sizeof(tbuf), "%H:%M:%S", &ltm);
        e.time = tbuf;

        {
            std::lock_guard<std::mutex> lck(probeMtx);
            probeStations.insert(e.pkt.src);
            probeLastCall = e.pkt.src;
        }

        std::lock_guard<std::mutex> lck(mtx);

        // Station list: objects and items are keyed by their name
        std::string key = e.pkt.name.empty() ? e.pkt.src : e.pkt.name;
        Station& st = stations[key];
        st.call = key;
        st.count++;
        st.lastHeard = now;
        if (e.pkt.hasPos) {
            st.hasPos = true;
            st.lat = e.pkt.lat;
            st.lon = e.pkt.lon;
        }
        if (!e.pkt.comment.empty()) { st.comment = aprs::detail::printable(aprs::detail::trim(e.pkt.comment)); }

        // Log
        if (logEnabled) {
            if (!logFile.is_open()) { logFile.open(logPath, std::ios::app); }
            if (logFile.is_open()) {
                char dbuf[32];
                strftime(dbuf, sizeof(dbuf), "%Y-%m-%d %H:%M:%S", &ltm);
                logFile << dbuf << " " << e.pkt.src << ">" << e.pkt.pathString() << ":" << aprs::detail::printable(e.pkt.info)
                        << "  [" << e.pkt.type << "] " << e.pkt.summary << "\n";
                logFile.flush();
            }
        }

        packets.push_front(std::move(e));
        while (packets.size() > APRS_MAX_PACKETS) { packets.pop_back(); }
    }

    // Decoder probe interface (decoder_probe.h), used by Signal Analysis
    static void moduleInterfaceHandler(int code, void* in, void* out, void* ctx) {
        APRSDecoderModule* _this = (APRSDecoderModule*)ctx;
        if (code == DECODER_PROBE_CMD_GET_INFO && out) {
            DecoderProbeInfo* info = (DecoderProbeInfo*)out;
            info->version = DECODER_PROBE_VERSION;
            info->system = "APRS / AX.25";
            info->modulations = "AFSK1200";
            info->symbolRate = 1200;
            info->bandwidth = APRS_BANDWIDTH;
            info->bands = "144.39, 144.80 MHz";
            info->settleMs = 15000;
            info->modes = "";
        }
        else if (code == DECODER_PROBE_CMD_GET_STATUS && out) {
            DecoderProbeStatus* ps = (DecoderProbeStatus*)out;
            const uint32_t ok = _this->probeOk, bad = _this->probeBad;
            size_t stations;
            std::string last;
            {
                std::lock_guard<std::mutex> lck(_this->probeMtx);
                stations = _this->probeStations.size();
                last = _this->probeLastCall;
            }
            ps->version = DECODER_PROBE_VERSION;
            ps->synced = ok > 0;
            // one valid frame is near certain (16 bit FCS), a second one makes it certain
            ps->confidence = ok >= 2 ? 1.0f : ok == 1 ? 0.8f : (bad > 0 ? 0.1f : 0.0f);
            ps->framesOk = ok;
            ps->framesBad = bad;
            ps->mode[0] = 0;
            if (stations > 0) { snprintf(ps->detail, sizeof(ps->detail), "%d stations, last %s", (int)stations, last.c_str()); }
            else { ps->detail[0] = 0; }
        }
        else if (code == DECODER_PROBE_CMD_RESET_STATUS) {
            _this->probeOk = 0;
            _this->probeBad = 0;
            std::lock_guard<std::mutex> lck(_this->probeMtx);
            _this->probeStations.clear();
            _this->probeLastCall.clear();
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
        APRSDecoderModule* _this = (APRSDecoderModule*)ctx;
        float menuWidth = ImGui::GetContentRegionAvail().x;

        if (!_this->enabled) { style::beginDisabled(); }

        // Quick tune
        float btnWidth = (menuWidth - ImGui::GetStyle().ItemSpacing.x) / 2.0f;
        if (ImGui::Button(CONCAT("EU 144.800##aprs_eu_", _this->name), ImVec2(btnWidth, 0)) && _this->enabled) {
            tuner::tune(tuner::TUNER_MODE_NORMAL, _this->name, 144.800e6);
        }
        ImGui::SameLine();
        if (ImGui::Button(CONCAT("US 144.390##aprs_us_", _this->name), ImVec2(btnWidth, 0)) && _this->enabled) {
            tuner::tune(tuner::TUNER_MODE_NORMAL, _this->name, 144.390e6);
        }

        uint64_t ok = _this->framesOk;
        uint64_t bad = _this->crcErrors;
        ImGui::Text("Packets: %llu  CRC OK: %llu", (unsigned long long)(ok + bad), (unsigned long long)ok);

        if (ImGui::Checkbox(CONCAT("Log to file##aprs_log_", _this->name), &_this->logEnabled)) {
            {
                std::lock_guard<std::mutex> lck(_this->mtx);
                if (!_this->logEnabled && _this->logFile.is_open()) { _this->logFile.close(); }
            }
            config.acquire();
            config.conf[_this->name]["log"] = _this->logEnabled;
            config.release(true);
        }
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip("%s", _this->logPath.c_str()); }
        ImGui::SameLine();
        if (ImGui::Button(CONCAT("Clear##aprs_clear_", _this->name), ImVec2(ImGui::GetContentRegionAvail().x, 0))) {
            std::lock_guard<std::mutex> lck(_this->mtx);
            _this->packets.clear();
            _this->stations.clear();
            _this->framesOk = 0;
            _this->crcErrors = 0;
            _this->clearRequested = true;
        }

        {
            std::lock_guard<std::mutex> lck(_this->mtx);
            time_t now = time(NULL);

            ImGui::TextUnformatted("Recent packets");
            ImGuiTableFlags flags = ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_Resizable | ImGuiTableFlags_ScrollY | ImGuiTableFlags_ScrollX | ImGuiTableFlags_SizingFixedFit;
            if (ImGui::BeginTable(CONCAT("##aprs_packets_", _this->name), 5, flags, ImVec2(0, 220))) {
                ImGui::TableSetupScrollFreeze(0, 1);
                ImGui::TableSetupColumn("Time");
                ImGui::TableSetupColumn("From");
                ImGui::TableSetupColumn("To / Path");
                ImGui::TableSetupColumn("Type");
                ImGui::TableSetupColumn("Summary");
                ImGui::TableHeadersRow();
                for (auto& e : _this->packets) {
                    ImGui::TableNextRow();
                    ImGui::TableSetColumnIndex(0);
                    ImGui::TextUnformatted(e.time.c_str());
                    ImGui::TableSetColumnIndex(1);
                    ImGui::TextUnformatted(e.pkt.src.c_str());
                    ImGui::TableSetColumnIndex(2);
                    std::string path = e.pkt.pathString();
                    ImGui::TextUnformatted(path.c_str());
                    ImGui::TableSetColumnIndex(3);
                    ImGui::TextUnformatted(e.pkt.type.c_str());
                    ImGui::TableSetColumnIndex(4);
                    ImGui::TextUnformatted(e.pkt.summary.c_str());
                    if (ImGui::IsItemHovered()) {
                        std::string raw = e.pkt.src + ">" + path + ":" + aprs::detail::printable(e.pkt.info);
                        ImGui::SetTooltip("%s", raw.c_str());
                    }
                }
                ImGui::EndTable();
            }

            ImGui::Text("Stations (%d)", (int)_this->stations.size());
            if (ImGui::BeginTable(CONCAT("##aprs_stations_", _this->name), 6, flags, ImVec2(0, 200))) {
                ImGui::TableSetupScrollFreeze(0, 1);
                ImGui::TableSetupColumn("Callsign");
                ImGui::TableSetupColumn("Lat");
                ImGui::TableSetupColumn("Lon");
                ImGui::TableSetupColumn("Count");
                ImGui::TableSetupColumn("Age");
                ImGui::TableSetupColumn("Comment");
                ImGui::TableHeadersRow();
                // Most recently heard first
                std::vector<const Station*> list;
                for (auto& [k, st] : _this->stations) { list.push_back(&st); }
                std::sort(list.begin(), list.end(), [](const Station* a, const Station* b) { return a->lastHeard > b->lastHeard; });
                for (auto st : list) {
                    ImGui::TableNextRow();
                    ImGui::TableSetColumnIndex(0);
                    ImGui::TextUnformatted(st->call.c_str());
                    ImGui::TableSetColumnIndex(1);
                    if (st->hasPos) { ImGui::Text("%.4f", st->lat); }
                    ImGui::TableSetColumnIndex(2);
                    if (st->hasPos) { ImGui::Text("%.4f", st->lon); }
                    ImGui::TableSetColumnIndex(3);
                    ImGui::Text("%d", st->count);
                    ImGui::TableSetColumnIndex(4);
                    ImGui::TextUnformatted(ageString(st->lastHeard, now).c_str());
                    ImGui::TableSetColumnIndex(5);
                    ImGui::TextUnformatted(st->comment.c_str());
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
    aprs::Receiver rx;
    std::atomic<bool> clearRequested{ false };
    std::atomic<uint64_t> framesOk{ 0 };
    std::atomic<uint64_t> crcErrors{ 0 };

    // Decoder probe counters since the last DECODER_PROBE_CMD_RESET_STATUS
    std::atomic<uint32_t> probeOk{ 0 };
    std::atomic<uint32_t> probeBad{ 0 };
    std::mutex probeMtx; // guards probeStations, probeLastCall
    std::set<std::string> probeStations;
    std::string probeLastCall;

    std::mutex mtx;
    std::deque<PacketEntry> packets;
    std::map<std::string, Station> stations;

    bool logEnabled = false;
    std::string logPath;
    std::ofstream logFile;
};

MOD_EXPORT void _INIT_() {
    json def = json({});
    config.setPath(core::args["root"].s() + "/aprs_decoder_config.json");
    config.load(def);
    config.enableAutoSave();
}

MOD_EXPORT ModuleManager::Instance* _CREATE_INSTANCE_(std::string name) {
    return new APRSDecoderModule(name);
}

MOD_EXPORT void _DELETE_INSTANCE_(void* instance) {
    delete (APRSDecoderModule*)instance;
}

MOD_EXPORT void _END_() {
    config.disableAutoSave();
    config.save();
}
