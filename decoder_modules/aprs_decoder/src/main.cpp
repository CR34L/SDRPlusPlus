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
#include "ax25.h"

#define CONCAT(a, b) ((std::string(a) + b).c_str())

SDRPP_MOD_INFO{
    /* Name:            */ "aprs_decoder",
    /* Description:     */ "Packet radio / APRS (AX.25) decoder: AFSK1200, 9600 G3RUH, HF 300",
    /* Author:          */ "CR34L",
    /* Version:         */ 0, 2, 0,
    /* Max instances    */ -1
};

ConfigManager config;

#define APRS_SAMPLERATE     48000.0
#define APRS_BANDWIDTH      12500.0
#define APRS_MAX_PACKETS    500

// Receiver modes as shown in the menu (index = aprs::RxMode)
static const char* APRS_MODE_TXT = "Auto (1200 + 9600)\0" "1200 Bd AFSK\0" "9600 Bd G3RUH\0" "300 Bd HF\0";
static const char* APRS_MODE_KEYS[] = { "auto", "1200", "9600", "300" };

// VFO bandwidth per mode: 9600 Bd G3RUH needs a 25 kHz channel, HF 300 Bd only the two tones (+/-100 Hz)
static double aprsModeBandwidth(int m) {
    switch (m) {
    case aprs::RX_MODE_1200: return APRS_BANDWIDTH;
    case aprs::RX_MODE_300: return 1000.0;
    default: return 25000.0;
    }
}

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
        if (config.conf[name].contains("mode")) {
            std::string m = config.conf[name]["mode"];
            for (int i = 0; i < 4; i++) {
                if (m == APRS_MODE_KEYS[i]) { mode = i; }
            }
        }
        config.release(true);

        rx.setMode(mode);
        rx.onPacket = [this](const std::vector<uint8_t>& f, int baud) { packetHandler(f, baud); };

        double bw = aprsModeBandwidth(mode);
        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, 0, bw, APRS_SAMPLERATE, bw, bw, true);
        vfo->setSnapInterval(mode == aprs::RX_MODE_300 ? 10 : 500);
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
        double vbw = aprsModeBandwidth(mode);
        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, std::clamp<double>(0, -bw / 2.0, bw / 2.0), vbw, APRS_SAMPLERATE, vbw, vbw, true);
        vfo->setSnapInterval(mode == aprs::RX_MODE_300 ? 10 : 500);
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

    // Every valid AX.25 frame (Packet tab)
    struct FrameEntry {
        std::string time;
        int baud = 0;
        std::string src, via, type, pid, text;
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

    void setMode(int m) {
        if (m < 0 || m > aprs::RX_MODE_300) { return; }
        mode = m;
        rx.setMode(m);
        if (enabled && vfo) {
            double bw = aprsModeBandwidth(m);
            vfo->setBandwidthLimits(bw, bw, true);
            vfo->setBandwidth(bw);
            vfo->setSnapInterval(m == aprs::RX_MODE_300 ? 10 : 500);
        }
        config.acquire();
        config.conf[name]["mode"] = APRS_MODE_KEYS[m];
        config.release(true);
    }

    void packetHandler(const std::vector<uint8_t>& frame, int baud) {
        ax25::Frame fr;
        if (!ax25::parse(frame.data(), (int)frame.size(), fr)) { return; }

        time_t now = time(NULL);
        tm ltm;
        localtime_r(&now, &ltm);
        char tbuf[32];
        strftime(tbuf, sizeof(tbuf), "%H:%M:%S", &ltm);

        {
            std::lock_guard<std::mutex> lck(probeMtx);
            probeStations.insert(fr.src);
            probeLastCall = fr.src;
            probeLastBaud = baud;
        }

        FrameEntry fe;
        fe.time = tbuf;
        fe.baud = baud;
        fe.src = fr.src;
        fe.via = fr.via();
        fe.type = fr.typeString();
        fe.pid = ax25::pidName(fr.pid);
        fe.text = ax25::escapeText(fr.info, 400);

        std::lock_guard<std::mutex> lck(mtx);
        frames.push_front(fe);
        while (frames.size() > APRS_MAX_PACKETS) { frames.pop_back(); }

        if (!fr.isAprs()) {
            // Non-APRS AX.25 frame (connected mode, NET/ROM, other PIDs): Packet tab and log only
            if (logEnabled) {
                if (!logFile.is_open()) { logFile.open(logPath, std::ios::app); }
                if (logFile.is_open()) {
                    char dbuf[32];
                    strftime(dbuf, sizeof(dbuf), "%Y-%m-%d %H:%M:%S", &ltm);
                    logFile << dbuf << " " << fe.src << ">" << fe.via << " [" << baud << " Bd " << fe.type;
                    if (!fe.pid.empty()) { logFile << " PID " << fe.pid; }
                    logFile << "]";
                    if (!fr.info.empty()) { logFile << ":" << ax25::escapeText(fr.info); }
                    logFile << "\n";
                    logFile.flush();
                }
            }
            return;
        }

        PacketEntry e;
        if (!aprs::parseAx25(frame.data(), (int)frame.size(), e.pkt)) { return; }
        e.time = tbuf;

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
            int m = _this->mode;
            info->system = "Packet radio / APRS (AX.25)";
            info->modulations = "AFSK1200,2FSK";
            info->symbolRate = (m == aprs::RX_MODE_9600) ? 9600 : (m == aprs::RX_MODE_300) ? 300 : 1200;
            info->bandwidth = aprsModeBandwidth(m);
            info->bands = "144.39, 144.80 MHz (APRS), 2 m / 70 cm packet, HF 300 Bd";
            info->settleMs = 15000;
            info->modes = "1200,9600";
        }
        else if (code == DECODER_PROBE_CMD_GET_STATUS && out) {
            DecoderProbeStatus* ps = (DecoderProbeStatus*)out;
            const uint32_t ok = _this->probeOk, bad = _this->probeBad;
            size_t stations;
            std::string last;
            int baud;
            {
                std::lock_guard<std::mutex> lck(_this->probeMtx);
                stations = _this->probeStations.size();
                last = _this->probeLastCall;
                baud = _this->probeLastBaud;
            }
            ps->version = DECODER_PROBE_VERSION;
            ps->synced = ok > 0;
            // one valid frame is near certain (16 bit FCS), a second one makes it certain
            ps->confidence = ok >= 2 ? 1.0f : ok == 1 ? 0.8f : (bad > 0 ? 0.1f : 0.0f);
            ps->framesOk = ok;
            ps->framesBad = bad;
            if (baud > 0) { snprintf(ps->mode, sizeof(ps->mode), "%d", baud); }
            else { ps->mode[0] = 0; }
            if (stations > 0) {
                snprintf(ps->detail, sizeof(ps->detail), "AX.25 %d Bd, %d station%s, last %s", baud, (int)stations, stations == 1 ? "" : "s", last.c_str());
            }
            else { ps->detail[0] = 0; }
        }
        else if (code == DECODER_PROBE_CMD_RESET_STATUS) {
            _this->probeOk = 0;
            _this->probeBad = 0;
            std::lock_guard<std::mutex> lck(_this->probeMtx);
            _this->probeStations.clear();
            _this->probeLastCall.clear();
            _this->probeLastBaud = 0;
        }
        else if (code == DECODER_PROBE_CMD_SET_MODE && in) {
            std::string m = (const char*)in;
            int nm = -1;
            if (m.empty() || m == "Auto" || m == "auto") { nm = aprs::RX_MODE_AUTO; }
            else if (m == "1200") { nm = aprs::RX_MODE_1200; }
            else if (m == "9600") { nm = aprs::RX_MODE_9600; }
            else if (m == "300") { nm = aprs::RX_MODE_300; }
            if (nm >= 0 && nm != _this->mode) { _this->setMode(nm); }
        }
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

        ImGui::LeftLabel("Mode");
        ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
        int m = _this->mode;
        if (ImGui::Combo(CONCAT("##aprs_mode_", _this->name), &m, APRS_MODE_TXT)) { _this->setMode(m); }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("Auto: AFSK1200 and 9600 Bd G3RUH in parallel (25 kHz VFO)\n"
                              "300 Bd HF: centre the VFO between the 1600/1800 Hz tones (USB dial + 1700 Hz)");
        }

        uint64_t ok = _this->framesOk;
        uint64_t bad = _this->crcErrors;
        int lb = _this->rx.lastBaud();
        if (lb > 0) { ImGui::Text("Packets: %llu  CRC OK: %llu  (last %d Bd)", (unsigned long long)(ok + bad), (unsigned long long)ok, lb); }
        else { ImGui::Text("Packets: %llu  CRC OK: %llu", (unsigned long long)(ok + bad), (unsigned long long)ok); }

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
            _this->frames.clear();
            _this->stations.clear();
            _this->framesOk = 0;
            _this->crcErrors = 0;
            _this->clearRequested = true;
        }

        {
            std::lock_guard<std::mutex> lck(_this->mtx);
            time_t now = time(NULL);

            ImGuiTableFlags flags = ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_Resizable | ImGuiTableFlags_ScrollY | ImGuiTableFlags_ScrollX | ImGuiTableFlags_SizingFixedFit;
            if (!ImGui::BeginTabBar(CONCAT("##aprs_tabs_", _this->name))) {
                if (!_this->enabled) { style::endDisabled(); }
                return;
            }
            if (ImGui::BeginTabItem(CONCAT("APRS##aprs_tab_aprs_", _this->name))) {
                ImGui::TextUnformatted("Recent APRS packets");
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
                ImGui::EndTabItem();
            }

            if (ImGui::BeginTabItem(CONCAT("Packet##aprs_tab_pkt_", _this->name))) {
                ImGui::Text("All AX.25 frames (%d)", (int)_this->frames.size());
                if (ImGui::BeginTable(CONCAT("##aprs_frames_", _this->name), 7, flags, ImVec2(0, 420))) {
                    ImGui::TableSetupScrollFreeze(0, 1);
                    ImGui::TableSetupColumn("Time");
                    ImGui::TableSetupColumn("Bd");
                    ImGui::TableSetupColumn("From");
                    ImGui::TableSetupColumn("To / Via");
                    ImGui::TableSetupColumn("Type");
                    ImGui::TableSetupColumn("PID");
                    ImGui::TableSetupColumn("Text");
                    ImGui::TableHeadersRow();
                    for (auto& f : _this->frames) {
                        ImGui::TableNextRow();
                        ImGui::TableSetColumnIndex(0);
                        ImGui::TextUnformatted(f.time.c_str());
                        ImGui::TableSetColumnIndex(1);
                        ImGui::Text("%d", f.baud);
                        ImGui::TableSetColumnIndex(2);
                        ImGui::TextUnformatted(f.src.c_str());
                        ImGui::TableSetColumnIndex(3);
                        ImGui::TextUnformatted(f.via.c_str());
                        ImGui::TableSetColumnIndex(4);
                        ImGui::TextUnformatted(f.type.c_str());
                        ImGui::TableSetColumnIndex(5);
                        ImGui::TextUnformatted(f.pid.c_str());
                        ImGui::TableSetColumnIndex(6);
                        ImGui::TextUnformatted(f.text.c_str());
                        if (ImGui::IsItemHovered() && !f.text.empty()) { ImGui::SetTooltip("%s", f.text.c_str()); }
                    }
                    ImGui::EndTable();
                }
                ImGui::EndTabItem();
            }
            ImGui::EndTabBar();
        }

        if (!_this->enabled) { style::endDisabled(); }
    }

    std::string name;
    bool enabled = true;
    std::atomic<int> mode{ aprs::RX_MODE_AUTO };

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
    int probeLastBaud = 0;

    std::mutex mtx;
    std::deque<PacketEntry> packets;
    std::deque<FrameEntry> frames;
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
