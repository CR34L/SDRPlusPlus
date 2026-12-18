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
#include "vdl2_dsp.h"
#include "offline.h"

#define CONCAT(a, b) ((std::string(a) + b).c_str())

SDRPP_MOD_INFO{
    /* Name:            */ "vdl2_decoder",
    /* Description:     */ "VDL Mode 2 (D8PSK, AVLC, ACARS over AVLC) decoder",
    /* Author:          */ "CR34L",
    /* Version:         */ 0, 1, 0,
    /* Max instances    */ -1
};

ConfigManager config;

#define VDL2_BANDWIDTH   25000.0
#define VDL2_MAX_FRAMES  500

class VDL2DecoderModule : public ModuleManager::Instance {
public:
    VDL2DecoderModule(std::string name) {
        this->name = name;

        std::string safe;
        for (char c : name) { safe += (isalnum((unsigned char)c) || c == '-' || c == '_') ? c : '_'; }
        logPath = core::args["root"].s() + "/vdl2_log_" + safe + ".txt";

        config.acquire();
        if (!config.conf.contains(name)) { config.conf[name] = json::object(); }
        if (config.conf[name].contains("log")) { logEnabled = config.conf[name]["log"]; }
        config.release(true);

        rx.onFrame = [this](const vdl2::Frame& f) { frameHandler(f); };

        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, 0, VDL2_BANDWIDTH, vdl2::SAMPLE_RATE, VDL2_BANDWIDTH, VDL2_BANDWIDTH, true);
        vfo->setSnapInterval(1000);
        sink.init(vfo->output, sinkHandler, this);
        sink.start();

        gui::menu.registerEntry(name, menuHandler, this, this);
        gui::menu.setEntryIcon(name, menuicons::PLANE, ImVec4(0.35f, 0.65f, 0.95f, 1.0f)); // own sidebar/VFO icon
        core::modComManager.registerInterface("vdl2_decoder", name, moduleInterfaceHandler, this);
    }

    ~VDL2DecoderModule() {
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
        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, std::clamp<double>(0, -bw / 2.0, bw / 2.0), VDL2_BANDWIDTH, vdl2::SAMPLE_RATE, VDL2_BANDWIDTH, VDL2_BANDWIDTH, true);
        vfo->setSnapInterval(1000);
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
    struct FrameEntry {
        std::string time;
        std::string from, to, type, text;
        std::string line; // full text line (tooltip / log)
    };

    static void sinkHandler(dsp::complex_t* data, int count, void* ctx) {
        VDL2DecoderModule* _this = (VDL2DecoderModule*)ctx;
        if (_this->clearRequested.exchange(false)) { _this->rx.resetStats(); }
        const uint64_t ok0 = _this->rx.framesOk;
        const uint64_t bad0 = _this->rx.framesBad + _this->rx.burstsBad;
        _this->rx.process((const std::complex<float>*)data, (size_t)count);
        _this->probeOk += (uint32_t)(_this->rx.framesOk - ok0);
        _this->probeBad += (uint32_t)(_this->rx.framesBad + _this->rx.burstsBad - bad0);
        _this->statSyncs = _this->rx.syncs;
        _this->statHeaders = _this->rx.headersOk;
        _this->statBurstsOk = _this->rx.burstsOk;
        _this->statFramesOk = _this->rx.framesOk;
        _this->statBad = _this->rx.framesBad + _this->rx.burstsBad;
        _this->statRsCorr = _this->rx.rsCorrected;
    }

    void frameHandler(const vdl2::Frame& f) {
        FrameEntry e;
        time_t now = time(NULL);
        tm ltm;
        localtime_r(&now, &ltm);
        char tbuf[32];
        strftime(tbuf, sizeof(tbuf), "%H:%M:%S", &ltm);
        e.time = tbuf;
        e.from = vdl2::addrString(f.src, f.srcType);
        e.to = vdl2::addrString(f.dst, f.dstType);
        e.type = f.type + (f.payloadType.empty() || f.payloadType == "XID" ? "" : " " + f.payloadType);
        if (f.payloadType == "ACARS") {
            std::string t;
            if (!f.reg.empty()) { t += "." + f.reg + " "; }
            if (!f.label.empty()) { t += "[" + f.label + "] "; }
            if (!f.flight.empty()) { t += f.flight + " "; }
            t += f.text;
            e.text = t;
        }
        e.line = vdl2_decoder_offline::frameLine(f);

        {
            std::lock_guard<std::mutex> lck(probeMtx);
            if (f.srcIsGround()) { probeGs = f.src; probeHaveGs = true; }
            else if (f.dstIsGround()) { probeGs = f.dst; probeHaveGs = true; }
            if (f.srcType == vdl2::ADDR_AIRCRAFT) { probeAircraft.insert(f.src); }
            if (f.dstType == vdl2::ADDR_AIRCRAFT) { probeAircraft.insert(f.dst); }
        }

        std::lock_guard<std::mutex> lck(mtx);
        if (f.srcType == vdl2::ADDR_AIRCRAFT) { aircraft.insert(f.src); }
        if (f.dstType == vdl2::ADDR_AIRCRAFT) { aircraft.insert(f.dst); }
        if (f.srcIsGround()) { groundStations.insert(f.src); }
        if (f.dstIsGround()) { groundStations.insert(f.dst); }

        if (logEnabled) {
            if (!logFile.is_open()) { logFile.open(logPath, std::ios::app); }
            if (logFile.is_open()) {
                char dbuf[32];
                strftime(dbuf, sizeof(dbuf), "%Y-%m-%d %H:%M:%S", &ltm);
                logFile << dbuf << " " << e.line << "\n";
                logFile.flush();
            }
        }

        frames.push_front(std::move(e));
        while (frames.size() > VDL2_MAX_FRAMES) { frames.pop_back(); }
    }

    // Decoder probe interface (decoder_probe.h), used by Signal Analysis
    static void moduleInterfaceHandler(int code, void* in, void* out, void* ctx) {
        VDL2DecoderModule* _this = (VDL2DecoderModule*)ctx;
        if (code == DECODER_PROBE_CMD_GET_INFO && out) {
            DecoderProbeInfo* info = (DecoderProbeInfo*)out;
            info->version = DECODER_PROBE_VERSION;
            info->system = "VDL Mode 2";
            info->modulations = "D8PSK";
            info->symbolRate = vdl2::SYMBOL_RATE;
            info->bandwidth = VDL2_BANDWIDTH;
            info->bands = "136.725-136.975 MHz";
            info->settleMs = 20000;
            info->modes = "";
        }
        else if (code == DECODER_PROBE_CMD_GET_STATUS && out) {
            DecoderProbeStatus* ps = (DecoderProbeStatus*)out;
            const uint32_t ok = _this->probeOk, bad = _this->probeBad;
            bool haveGs;
            uint32_t gs;
            size_t nac;
            {
                std::lock_guard<std::mutex> lck(_this->probeMtx);
                haveGs = _this->probeHaveGs;
                gs = _this->probeGs;
                nac = _this->probeAircraft.size();
            }
            ps->version = DECODER_PROBE_VERSION;
            ps->synced = ok > 0;
            // RS (255,249) plus a 16 bit FCS: one valid frame is near certain
            ps->confidence = ok >= 2 ? 1.0f : ok == 1 ? 0.9f : (bad > 0 ? 0.2f : 0.0f);
            ps->framesOk = ok;
            ps->framesBad = bad;
            ps->mode[0] = 0;
            if (ok > 0) {
                int n = snprintf(ps->detail, sizeof(ps->detail), "%u frames", ok);
                if (haveGs && n > 0 && n < (int)sizeof(ps->detail)) { n += snprintf(ps->detail + n, sizeof(ps->detail) - n, ", GS 0x%06X", gs); }
                if (nac > 0 && n > 0 && n < (int)sizeof(ps->detail)) { snprintf(ps->detail + n, sizeof(ps->detail) - n, ", %d aircraft", (int)nac); }
            }
            else { ps->detail[0] = 0; }
        }
        else if (code == DECODER_PROBE_CMD_RESET_STATUS) {
            _this->probeOk = 0;
            _this->probeBad = 0;
            std::lock_guard<std::mutex> lck(_this->probeMtx);
            _this->probeHaveGs = false;
            _this->probeGs = 0;
            _this->probeAircraft.clear();
        }
        // DECODER_PROBE_CMD_SET_MODE: no modes, ignored
    }

    static void menuHandler(void* ctx) {
        VDL2DecoderModule* _this = (VDL2DecoderModule*)ctx;
        float menuWidth = ImGui::GetContentRegionAvail().x;

        if (!_this->enabled) { style::beginDisabled(); }

        // Channels (CSC 136.975 is the common signalling channel)
        static const struct { const char* label; double freq; } channels[] = {
            { "136.975 CSC", 136.975e6 }, { "136.875", 136.875e6 }, { "136.775", 136.775e6 }, { "136.725", 136.725e6 }
        };
        float btnWidth = (menuWidth - ImGui::GetStyle().ItemSpacing.x) / 2.0f;
        for (int i = 0; i < 4; i++) {
            if (i % 2) { ImGui::SameLine(); }
            if (ImGui::Button(CONCAT(std::string(channels[i].label) + "##vdl2_ch_" + std::to_string(i) + "_", _this->name), ImVec2(btnWidth, 0)) && _this->enabled) {
                tuner::tune(tuner::TUNER_MODE_NORMAL, _this->name, channels[i].freq);
            }
        }

        ImGui::Text("Syncs: %llu  Headers: %llu  Bursts OK: %llu",
                    (unsigned long long)_this->statSyncs.load(), (unsigned long long)_this->statHeaders.load(), (unsigned long long)_this->statBurstsOk.load());
        ImGui::Text("Frames OK: %llu  Bad: %llu  RS fixed: %llu",
                    (unsigned long long)_this->statFramesOk.load(), (unsigned long long)_this->statBad.load(), (unsigned long long)_this->statRsCorr.load());
        {
            std::lock_guard<std::mutex> lck(_this->mtx);
            ImGui::Text("Aircraft: %d  Ground stations: %d", (int)_this->aircraft.size(), (int)_this->groundStations.size());
        }

        if (ImGui::Checkbox(CONCAT("Log to file##vdl2_log_", _this->name), &_this->logEnabled)) {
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
        if (ImGui::Button(CONCAT("Clear##vdl2_clear_", _this->name), ImVec2(ImGui::GetContentRegionAvail().x, 0))) {
            std::lock_guard<std::mutex> lck(_this->mtx);
            _this->frames.clear();
            _this->aircraft.clear();
            _this->groundStations.clear();
            _this->statSyncs = _this->statHeaders = _this->statBurstsOk = _this->statFramesOk = _this->statBad = _this->statRsCorr = 0;
            _this->clearRequested = true;
        }

        {
            std::lock_guard<std::mutex> lck(_this->mtx);
            ImGui::TextUnformatted("Recent frames");
            ImGuiTableFlags flags = ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_Resizable | ImGuiTableFlags_ScrollY | ImGuiTableFlags_ScrollX | ImGuiTableFlags_SizingFixedFit;
            if (ImGui::BeginTable(CONCAT("##vdl2_frames_", _this->name), 5, flags, ImVec2(0, 300))) {
                ImGui::TableSetupScrollFreeze(0, 1);
                ImGui::TableSetupColumn("Time");
                ImGui::TableSetupColumn("From");
                ImGui::TableSetupColumn("To");
                ImGui::TableSetupColumn("Type");
                ImGui::TableSetupColumn("Text");
                ImGui::TableHeadersRow();
                for (auto& e : _this->frames) {
                    ImGui::TableNextRow();
                    ImGui::TableSetColumnIndex(0);
                    ImGui::TextUnformatted(e.time.c_str());
                    ImGui::TableSetColumnIndex(1);
                    ImGui::TextUnformatted(e.from.c_str());
                    ImGui::TableSetColumnIndex(2);
                    ImGui::TextUnformatted(e.to.c_str());
                    ImGui::TableSetColumnIndex(3);
                    ImGui::TextUnformatted(e.type.c_str());
                    ImGui::TableSetColumnIndex(4);
                    ImGui::TextUnformatted(e.text.c_str());
                    if (ImGui::IsItemHovered() && !e.text.empty()) { ImGui::SetTooltip("%s", e.line.c_str()); }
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
    vdl2::Receiver rx; // used only by the DSP thread
    std::atomic<bool> clearRequested{ false };
    std::atomic<uint64_t> statSyncs{ 0 }, statHeaders{ 0 }, statBurstsOk{ 0 }, statFramesOk{ 0 }, statBad{ 0 }, statRsCorr{ 0 };

    // Decoder probe counters since the last DECODER_PROBE_CMD_RESET_STATUS
    std::atomic<uint32_t> probeOk{ 0 };
    std::atomic<uint32_t> probeBad{ 0 };
    std::mutex probeMtx; // guards the probe metadata below
    bool probeHaveGs = false;
    uint32_t probeGs = 0;
    std::set<uint32_t> probeAircraft;

    std::mutex mtx;
    std::deque<FrameEntry> frames;
    std::set<uint32_t> aircraft, groundStations;

    bool logEnabled = false;
    std::string logPath;
    std::ofstream logFile;
};

MOD_EXPORT void _INIT_() {
    json def = json({});
    config.setPath(core::args["root"].s() + "/vdl2_decoder_config.json");
    config.load(def);
    config.enableAutoSave();
}

MOD_EXPORT ModuleManager::Instance* _CREATE_INSTANCE_(std::string name) {
    return new VDL2DecoderModule(name);
}

MOD_EXPORT void _DELETE_INSTANCE_(void* instance) {
    delete (VDL2DecoderModule*)instance;
}

MOD_EXPORT void _END_() {
    config.disableAutoSave();
    config.save();
}
