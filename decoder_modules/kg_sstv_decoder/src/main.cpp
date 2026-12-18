#include <imgui.h>
#include <config.h>
#include <core.h>
#include <gui/style.h>
#include <gui/gui.h>
#include <signal_path/signal_path.h>
#include <module.h>
#include <dsp/sink/handler_sink.h>
#include <gui/widgets/symbol_diagram.h>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <deque>
#include <mutex>
#include <decoder_probe.h>
#include "kg_sstv_dsp.h"

#define CONCAT(a, b) ((std::string(a) + b).c_str())

SDRPP_MOD_INFO{
    /* Name:            */ "kg_sstv_decoder",
    /* Description:     */ "KG-SSTV Digital SSTV Decoder for SDR++",
    /* Author:          */ "Ryzerth",
    /* Version:         */ 0, 2, 0,
    /* Max instances    */ -1
};

ConfigManager config;

#define KGSSTV_SAMPLERATE   9600.0
#define KGSSTV_BANDWIDTH    3000.0
#define KGSSTV_DIAG_COUNT   480
#define KGSSTV_MAX_LOG      200

class KGSSTVDecoderModule : public ModuleManager::Instance {
public:
    KGSSTVDecoderModule(std::string name) : rx(KGSSTV_SAMPLERATE), diag(0.8f, KGSSTV_DIAG_COUNT) {
        this->name = name;

        // Load config
        config.acquire();
        if (!config.conf.contains(name)) {
            config.conf[name]["showLines"] = false;
        }
        showLines = config.conf[name]["showLines"];
        config.release(true);
        if (showLines) { setLines(); }

        rx.onSymbol = [this](float s) {
            diagBuf[diagPos++] = s;
            if (diagPos >= KGSSTV_DIAG_COUNT) {
                float* buf = diag.acquireBuffer();
                memcpy(buf, diagBuf, sizeof(diagBuf));
                diag.releaseBuffer();
                diagPos = 0;
            }
        };
        rx.onFrame = [this](const kgsstv::Frame& f) { frameHandler(f); };

        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, 0, KGSSTV_BANDWIDTH, KGSSTV_SAMPLERATE, KGSSTV_BANDWIDTH, KGSSTV_BANDWIDTH, true);
        vfo->setSnapInterval(250);
        sink.init(vfo->output, sinkHandler, this);
        sink.start();

        gui::menu.registerEntry(name, menuHandler, this, this);
        core::modComManager.registerInterface("kg_sstv_decoder", name, moduleInterfaceHandler, this);
    }

    ~KGSSTVDecoderModule() {
        core::modComManager.unregisterInterface(name);
        gui::menu.removeEntry(name);
        if (enabled) {
            sink.stop();
            sigpath::vfoManager.deleteVFO(vfo);
        }
    }

    void postInit() {}

    void enable() {
        if (enabled) { return; }
        double bw = gui::waterfall.getBandwidth();
        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, std::clamp<double>(0, -bw / 2.0, bw / 2.0), KGSSTV_BANDWIDTH, KGSSTV_SAMPLERATE, KGSSTV_BANDWIDTH, KGSSTV_BANDWIDTH, true);
        vfo->setSnapInterval(250);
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
    void setLines() {
        diag.lines.clear();
        diag.lines.push_back(-1.0f);
        diag.lines.push_back(0.0f);
        diag.lines.push_back(1.0f);
    }

    static void sinkHandler(dsp::complex_t* data, int count, void* ctx) {
        KGSSTVDecoderModule* _this = (KGSSTVDecoderModule*)ctx;
        // dsp::complex_t is layout compatible with std::complex<float> (re, im)
        _this->rx.process((const std::complex<float>*)data, count);
    }

    void frameHandler(const kgsstv::Frame& f) {
        if (f.ok) { framesOk++; probeOk++; }
        else { framesBad++; probeBad++; }
        lastFrameTime = std::chrono::steady_clock::now().time_since_epoch().count();

        char line[96];
        int p = snprintf(line, sizeof(line), "%s sync %d code %d%s  ", f.ok ? "OK " : "BAD", f.syncErrors, f.codeErrors, f.inverted ? " inv" : "");
        for (int i = 0; i < kgsstv::FRAME_BYTES && p < (int)sizeof(line) - 3; i++) { p += snprintf(line + p, sizeof(line) - p, "%02X", f.data[i]); }
        std::lock_guard<std::mutex> lck(logMtx);
        frameLog.push_front(line);
        while (frameLog.size() > KGSSTV_MAX_LOG) { frameLog.pop_back(); }
    }

    // Decoder probe interface (decoder_probe.h), used by Signal Analysis
    static void moduleInterfaceHandler(int code, void* in, void* out, void* ctx) {
        KGSSTVDecoderModule* _this = (KGSSTVDecoderModule*)ctx;
        if (code == DECODER_PROBE_CMD_GET_INFO && out) {
            DecoderProbeInfo* info = (DecoderProbeInfo*)out;
            info->version = DECODER_PROBE_VERSION;
            info->system = "KG-STV";
            info->modulations = "MSK,2FSK";
            info->symbolRate = kgsstv::BAUDRATE;
            info->bandwidth = KGSSTV_BANDWIDTH;
            info->bands = "HF/VHF/UHF amateur (e.g. 14.233, 145.5 MHz FM)";
            info->settleMs = 2500;
            info->modes = "";
        }
        else if (code == DECODER_PROBE_CMD_GET_STATUS && out) {
            DecoderProbeStatus* ps = (DecoderProbeStatus*)out;
            const uint32_t ok = _this->probeOk, bad = _this->probeBad;
            ps->version = DECODER_PROBE_VERSION;
            ps->synced = ok > 0;
            // 63 bit sync word (<= 4 errors) plus a consistent convolutional code word
            ps->confidence = ok >= 2 ? 1.0f : ok == 1 ? 0.8f : (bad > 0 ? 0.3f : 0.0f);
            ps->framesOk = ok;
            ps->framesBad = bad;
            ps->mode[0] = 0;
            if (ok + bad > 0) { snprintf(ps->detail, sizeof(ps->detail), "KG-STV frames %u", ok); }
            else { ps->detail[0] = 0; }
        }
        else if (code == DECODER_PROBE_CMD_RESET_STATUS) {
            _this->probeOk = 0;
            _this->probeBad = 0;
        }
        // DECODER_PROBE_CMD_SET_MODE: no modes, ignored
    }

    static void menuHandler(void* ctx) {
        KGSSTVDecoderModule* _this = (KGSSTVDecoderModule*)ctx;

        float menuWidth = ImGui::GetContentRegionAvail().x;

        if (!_this->enabled) { style::beginDisabled(); }

        ImGui::SetNextItemWidth(menuWidth);
        _this->diag.draw();

        if (ImGui::Checkbox(CONCAT("Show Reference Lines##kgsstv_showlines_", _this->name), &_this->showLines)) {
            if (_this->showLines) { _this->setLines(); }
            else { _this->diag.lines.clear(); }
            config.acquire();
            config.conf[_this->name]["showLines"] = _this->showLines;
            config.release(true);
        }

        int64_t last = _this->lastFrameTime;
        bool recent = last != 0 && (std::chrono::steady_clock::now().time_since_epoch().count() - last) < std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::seconds(3)).count();
        ImGui::Text("Frames OK: %llu  bad: %llu  %s", (unsigned long long)_this->framesOk.load(), (unsigned long long)_this->framesBad.load(), recent ? "[sync]" : "");

        {
            std::lock_guard<std::mutex> lck(_this->logMtx);
            if (ImGui::BeginChild(CONCAT("##kgsstv_log_", _this->name), ImVec2(0, 150), true)) {
                for (auto& l : _this->frameLog) { ImGui::TextUnformatted(l.c_str()); }
            }
            ImGui::EndChild();
        }

        if (!_this->enabled) { style::endDisabled(); }
    }

    std::string name;
    bool enabled = true;

    VFOManager::VFO* vfo = NULL;
    dsp::sink::Handler<dsp::complex_t> sink;
    kgsstv::Receiver rx; // only used from the DSP thread

    ImGui::SymbolDiagram diag;
    float diagBuf[KGSSTV_DIAG_COUNT];
    int diagPos = 0;
    bool showLines = false;

    std::atomic<uint64_t> framesOk{ 0 };
    std::atomic<uint64_t> framesBad{ 0 };
    std::atomic<int64_t> lastFrameTime{ 0 };
    std::mutex logMtx;
    std::deque<std::string> frameLog;

    // Decoder probe counters since the last DECODER_PROBE_CMD_RESET_STATUS
    std::atomic<uint32_t> probeOk{ 0 };
    std::atomic<uint32_t> probeBad{ 0 };
};

MOD_EXPORT void _INIT_() {
    json def = json({});
    config.setPath(core::args["root"].s() + "/kg_sstv_decoder_config.json");
    config.load(def);
    config.enableAutoSave();
}

MOD_EXPORT ModuleManager::Instance* _CREATE_INSTANCE_(std::string name) {
    return new KGSSTVDecoderModule(name);
}

MOD_EXPORT void _DELETE_INSTANCE_(void* instance) {
    delete (KGSSTVDecoderModule*)instance;
}

MOD_EXPORT void _END_() {
    config.disableAutoSave();
    config.save();
}
