#include <imgui.h>
#include <config.h>
#include <core.h>
#include <gui/style.h>
#include <gui/gui.h>
#include <signal_path/signal_path.h>
#include <module.h>
#include <filesystem>
#include <dsp/stream.h>
#include <dsp/buffer/reshaper.h>
#include <dsp/multirate/rational_resampler.h>
#include <dsp/sink/handler_sink.h>
#include <fstream>
#include <chrono>
#include "dab_dsp.h"
#include <gui/widgets/constellation_diagram.h>
#include <decoder_probe.h>
#include <atomic>

#define CONCAT(a, b) ((std::string(a) + b).c_str())

SDRPP_MOD_INFO{
    /* Name:            */ "dab_decoder",
    /* Description:     */ "DAB/DAB+ Decoder for SDR++",
    /* Author:          */ "Ryzerth",
    /* Version:         */ 0, 1, 0,
    /* Max instances    */ -1
};

ConfigManager config;

#define INPUT_SAMPLE_RATE   2.048e6
#define VFO_BANDWIDTH       1.6e6

class DABDecoderModule : public ModuleManager::Instance {
public:
    DABDecoderModule(std::string name)  {
        this->name = name;

        // Load config
        config.acquire();
        
        config.release(true);

        // Initialize VFO
        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, 0, VFO_BANDWIDTH, INPUT_SAMPLE_RATE, VFO_BANDWIDTH, VFO_BANDWIDTH, true);
        vfo->setSnapInterval(250);

        // Initialize DSP here
        csync.init(vfo->output, 1e-3, 246e-6, INPUT_SAMPLE_RATE);
        ffsync.init(&csync.out);
        ns.init(&ffsync.out, handler, this);

        // Start DSO Here
        csync.start();
        ffsync.start();
        ns.start();

        gui::menu.registerEntry(name, menuHandler, this, this);
        core::modComManager.registerInterface("dab_decoder", name, moduleInterfaceHandler, this);
    }

    ~DABDecoderModule() {
        core::modComManager.unregisterInterface(name);
        gui::menu.removeEntry(name);
        // Stop DSP Here
        if (enabled) {
            csync.stop();
            ffsync.stop();
            ns.stop();
            sigpath::vfoManager.deleteVFO(vfo);
        }
    }

    void postInit() {}

    void enable() {
        double bw = gui::waterfall.getBandwidth();
        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, std::clamp<double>(0, -bw / 2.0, bw / 2.0), VFO_BANDWIDTH, INPUT_SAMPLE_RATE, VFO_BANDWIDTH, VFO_BANDWIDTH, true);
        vfo->setSnapInterval(250);

        // Set Input of demod here
        csync.setInput(vfo->output);

        // Start DSP here
        csync.start();
        ffsync.start();
        ns.start();

        enabled = true;
    }

    void disable() {
        // Stop DSP here
        csync.stop();
        ffsync.stop();
        ns.stop();

        sigpath::vfoManager.deleteVFO(vfo);
        enabled = false;
    }

    bool isEnabled() {
        return enabled;
    }

private:
    static void menuHandler(void* ctx) {
        DABDecoderModule* _this = (DABDecoderModule*)ctx;

        float menuWidth = ImGui::GetContentRegionAvail().x;

        if (!_this->enabled) { style::beginDisabled(); }

        _this->constDiagram.draw();

        uint32_t ok = _this->ffsync.prsOk;
        uint32_t bad = _this->ffsync.prsBad;
        ImGui::Text("Frame sync: %s", (_this->synced()) ? "yes" : "no");
        ImGui::Text("Frames ok/bad: %u / %u", ok, bad);
        ImGui::Text("Carrier offset: %.0f Hz", (float)_this->ffsync.offsetHz);
        ImGui::TextDisabled("Sync/constellation only, FIC/ensemble not decoded");

        if (!_this->enabled) { style::endDisabled(); }
    }

    // DAB transmission frames are 96 ms long, so a present ensemble gives ~10 phase
    // reference symbols per second. Synced = most recent PRS were good.
    bool synced() {
        return enabled && ffsync.lastPrsRatio >= dab::FrameFreqSync::PRS_RATIO_OK &&
               std::chrono::steady_clock::now() - lastGoodTime() < std::chrono::milliseconds(500);
    }

    std::chrono::steady_clock::time_point lastGoodTime() {
        uint32_t ok = ffsync.prsOk;
        auto now = std::chrono::steady_clock::now();
        std::lock_guard<std::mutex> lck(syncMtx);
        if (ok != lastOkSeen) { lastOkSeen = ok; lastOkTime = now; }
        return lastOkTime;
    }

    // Decoder probe interface (decoder_probe.h), used by Signal Analysis
    static void moduleInterfaceHandler(int code, void* in, void* out, void* ctx) {
        DABDecoderModule* _this = (DABDecoderModule*)ctx;
        if (code == DECODER_PROBE_CMD_GET_INFO && out) {
            DecoderProbeInfo* info = (DecoderProbeInfo*)out;
            info->version = DECODER_PROBE_VERSION;
            info->system = "DAB/DAB+";
            info->modulations = "OFDM,pi/4-DQPSK";
            info->symbolRate = 1000.0 / 1.246; // mode I: 1.246 ms per OFDM symbol
            info->bandwidth = VFO_BANDWIDTH;
            info->bands = "174-240 MHz (Band III)";
            info->settleMs = 600; // 96 ms frames, a few PRS needed
            info->modes = "";
        }
        else if (code == DECODER_PROBE_CMD_GET_STATUS && out) {
            DecoderProbeStatus* ps = (DecoderProbeStatus*)out;
            uint32_t ok = _this->ffsync.prsOk - _this->probeOk0;
            uint32_t bad = _this->ffsync.prsBad - _this->probeBad0;
            bool sync = _this->synced();
            ps->version = DECODER_PROBE_VERSION;
            ps->synced = sync;
            ps->framesOk = ok;
            ps->framesBad = bad;
            float c = (ok + bad) ? (float)ok / (float)(ok + bad) : 0.0f;
            if (ok < 3) { c *= (float)ok / 3.0f; }
            ps->confidence = c;
            ps->mode[0] = 0;
            snprintf(ps->detail, sizeof(ps->detail), "mode I sync, offset %.0f Hz (ensemble not decoded)", (float)_this->ffsync.offsetHz);
        }
        else if (code == DECODER_PROBE_CMD_RESET_STATUS) {
            _this->probeOk0 = _this->ffsync.prsOk.load();
            _this->probeBad0 = _this->ffsync.prsBad.load();
        }
        // DECODER_PROBE_CMD_SET_MODE: no modes, ignored
    }

    std::atomic<uint32_t> probeOk0{ 0 };
    std::atomic<uint32_t> probeBad0{ 0 };
    std::mutex syncMtx;
    uint32_t lastOkSeen = 0;
    std::chrono::steady_clock::time_point lastOkTime;

    static void handler(dsp::complex_t* data, int count, void* ctx) {
        DABDecoderModule* _this = (DABDecoderModule*)ctx;
        //_this->file.write((char*)data, count * sizeof(dsp::complex_t));

        dsp::complex_t* buf = _this->constDiagram.acquireBuffer();
        memcpy(buf, data, 1024 * sizeof(dsp::complex_t));
        _this->constDiagram.releaseBuffer();
    }

    std::string name;
    bool enabled = true;

    dab::CyclicSync csync;
    dab::FrameFreqSync ffsync;
    dsp::sink::Handler<dsp::complex_t> ns;

    ImGui::ConstellationDiagram constDiagram;

    // DSP Chain
    VFOManager::VFO* vfo;
};

MOD_EXPORT void _INIT_() {
    // Create default recording directory
    json def = json({});
    config.setPath(core::args["root"].s() + "/dab_decoder_config.json");
    config.load(def);
    config.enableAutoSave();
}

MOD_EXPORT ModuleManager::Instance* _CREATE_INSTANCE_(std::string name) {
    return new DABDecoderModule(name);
}

MOD_EXPORT void _DELETE_INSTANCE_(void* instance) {
    delete (DABDecoderModule*)instance;
}

MOD_EXPORT void _END_() {
    config.disableAutoSave();
    config.save();
}
