#include <imgui.h>
#include <config.h>
#include <core.h>
#include <gui/gui.h>
#include <gui/style.h>
#include <signal_path/signal_path.h>
#include <module.h>
#include <dsp/sink/handler_sink.h>
#include <gui/widgets/line_push_image.h>
#include <utils/flog.h>
#include <atomic>
#include <mutex>
#include <decoder_probe.h>
#include "hrpt_dsp.h"

#define CONCAT(a, b) ((std::string(a) + b).c_str())

SDRPP_MOD_INFO{
    /* Name:            */ "weather_sat_decoder",
    /* Description:     */ "NOAA HRPT weather satellite decoder for SDR++",
    /* Author:          */ "Ryzerth, CR34L",
    /* Version:         */ 0, 2, 0,
    /* Max instances    */ -1
};

ConfigManager config;

#define HRPT_SAMPLERATE 3000000.0
#define HRPT_BANDWIDTH  2000000.0

class WeatherSatDecoderModule : public ModuleManager::Instance {
public:
    WeatherSatDecoderModule(std::string name) : rx(HRPT_SAMPLERATE), image(2048, 256) {
        this->name = name;

        config.acquire();
        if (!config.conf.contains(name)) { config.conf[name] = json::object(); }
        if (config.conf[name].contains("channel")) { channel = std::clamp<int>(config.conf[name]["channel"], 0, 4); }
        config.release(true);
        channelUi = channel;

        rx.onFrame = [this](const hrpt::Frame& f) { frameHandler(f); };

        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, 0, HRPT_BANDWIDTH, HRPT_SAMPLERATE, HRPT_BANDWIDTH, HRPT_BANDWIDTH, true);
        sink.init(vfo->output, sinkHandler, this);
        sink.start();

        gui::menu.registerEntry(name, menuHandler, this, this);
        core::modComManager.registerInterface("weather_sat_decoder", name, moduleInterfaceHandler, this);
    }

    ~WeatherSatDecoderModule() {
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
        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, 0, HRPT_BANDWIDTH, HRPT_SAMPLERATE, HRPT_BANDWIDTH, HRPT_BANDWIDTH, true);
        resetRequested = true;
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
    static void sinkHandler(dsp::complex_t* data, int count, void* ctx) {
        WeatherSatDecoderModule* _this = (WeatherSatDecoderModule*)ctx;
        if (_this->resetRequested.exchange(false)) { _this->rx.reset(); }
        const uint64_t bad0 = _this->rx.framesBad;
        _this->rx.process((const std::complex<float>*)data, count);
        _this->probeBad += (uint32_t)(_this->rx.framesBad - bad0);
        _this->totalFrames = _this->rx.framesOk;
        _this->carrierHz = (float)_this->rx.carrierHz();
    }

    // DSP thread
    void frameHandler(const hrpt::Frame& f) {
        probeOk++;
        lastScid = f.scid;

        // One AVHRR line per minor frame: 2048 pixels x 5 channels interleaved from word 750
        const int ch = channel;
        uint8_t* buf = image.acquireNextLine();
        for (int i = 0; i < 2048; i++) {
            const uint8_t v = (uint8_t)((f.words[750 + i * 5 + ch] & 0x3FF) >> 2);
            buf[i * 4] = v;
            buf[i * 4 + 1] = v;
            buf[i * 4 + 2] = v;
            buf[i * 4 + 3] = 255;
        }
        image.releaseNextLine();
    }

    // Decoder probe interface (decoder_probe.h), used by Signal Analysis
    static void moduleInterfaceHandler(int code, void* in, void* out, void* ctx) {
        WeatherSatDecoderModule* _this = (WeatherSatDecoderModule*)ctx;
        if (code == DECODER_PROBE_CMD_GET_INFO && out) {
            DecoderProbeInfo* info = (DecoderProbeInfo*)out;
            info->version = DECODER_PROBE_VERSION;
            info->system = "NOAA HRPT";
            info->modulations = "PM/Manchester BPSK";
            info->symbolRate = hrpt::BIT_RATE;
            info->bandwidth = HRPT_BANDWIDTH;
            info->bands = "1698-1707 MHz";
            info->settleMs = 1500; // carrier acquisition ~11 ms + 6 minor frames/s
            info->modes = "";
        }
        else if (code == DECODER_PROBE_CMD_GET_STATUS && out) {
            DecoderProbeStatus* ps = (DecoderProbeStatus*)out;
            const uint32_t ok = _this->probeOk, bad = _this->probeBad;
            const int scid = _this->lastScid;
            ps->version = DECODER_PROBE_VERSION;
            ps->synced = ok > 0;
            // 60-bit frame sync: one hit is near certain, two are certain
            ps->confidence = ok >= 2 ? 1.0f : ok == 1 ? 0.8f : 0.0f;
            ps->framesOk = ok;
            ps->framesBad = bad;
            ps->mode[0] = 0;
            if (ok > 0) {
                const char* sat = hrpt::satelliteName(scid);
                if (sat) { snprintf(ps->detail, sizeof(ps->detail), "%s frames %u", sat, ok); }
                else { snprintf(ps->detail, sizeof(ps->detail), "SCID %d frames %u", scid, ok); }
            }
            else { ps->detail[0] = 0; }
        }
        else if (code == DECODER_PROBE_CMD_RESET_STATUS) {
            _this->probeOk = 0;
            _this->probeBad = 0;
            _this->lastScid = -1;
            _this->resetRequested = true; // restart carrier acquisition, the VFO was probably moved
        }
        // DECODER_PROBE_CMD_SET_MODE: no modes, ignored
    }

    static void menuHandler(void* ctx) {
        WeatherSatDecoderModule* _this = (WeatherSatDecoderModule*)ctx;
        float menuWidth = ImGui::GetContentRegionAvail().x;

        if (!_this->enabled) { style::beginDisabled(); }

        const int scid = _this->lastScid;
        const char* sat = hrpt::satelliteName(scid);
        ImGui::Text("Minor frames: %llu", (unsigned long long)_this->totalFrames.load());
        if (scid >= 0) { ImGui::Text("Satellite: %s (SCID %d)", sat ? sat : "unknown", scid); }
        else { ImGui::TextUnformatted("Satellite: -"); }
        ImGui::Text("Carrier: %+.1f kHz", _this->carrierHz.load() / 1000.0f);

        ImGui::LeftLabel("AVHRR channel");
        ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
        if (ImGui::Combo(CONCAT("##hrpt_ch_", _this->name), &_this->channelUi, "1\0" "2\0" "3\0" "4\0" "5\0")) {
            _this->channel = _this->channelUi;
            config.acquire();
            config.conf[_this->name]["channel"] = _this->channelUi;
            config.release(true);
        }

        ImGui::Checkbox(CONCAT("Show image##hrpt_show_", _this->name), &_this->showWindow);
        ImGui::SameLine();
        if (ImGui::Button(CONCAT("Clear##hrpt_clear_", _this->name), ImVec2(ImGui::GetContentRegionAvail().x, 0))) {
            _this->image.clear();
        }

        if (!_this->enabled) { style::endDisabled(); }

        if (_this->showWindow) {
            ImGui::SetNextWindowSize(ImVec2(700, 500), ImGuiCond_FirstUseEver);
            if (ImGui::Begin(CONCAT("NOAA HRPT AVHRR##hrpt_win_", _this->name), &_this->showWindow)) {
                ImGui::BeginChild(CONCAT("##hrpt_img_", _this->name));
                ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
                _this->image.draw();
                ImGui::SetScrollHereY(1.0f);
                ImGui::EndChild();
            }
            ImGui::End();
        }
    }

    std::string name;
    bool enabled = true;

    VFOManager::VFO* vfo = NULL;
    dsp::sink::Handler<dsp::complex_t> sink;
    hrpt::Receiver rx; // DSP thread only
    std::atomic<bool> resetRequested{ false };

    ImGui::LinePushImage image;
    std::atomic<int> channel{ 1 }; // 0-based AVHRR channel shown (default channel 2)
    int channelUi = 1;
    bool showWindow = false;

    std::atomic<uint64_t> totalFrames{ 0 };
    std::atomic<float> carrierHz{ 0.0f };
    std::atomic<int> lastScid{ -1 };

    // Decoder probe counters since the last DECODER_PROBE_CMD_RESET_STATUS
    std::atomic<uint32_t> probeOk{ 0 };
    std::atomic<uint32_t> probeBad{ 0 };
};

MOD_EXPORT void _INIT_() {
    json def = json({});
    config.setPath(core::args["root"].s() + "/weather_sat_decoder_config.json");
    config.load(def);
    config.enableAutoSave();
}

MOD_EXPORT ModuleManager::Instance* _CREATE_INSTANCE_(std::string name) {
    return new WeatherSatDecoderModule(name);
}

MOD_EXPORT void _DELETE_INSTANCE_(void* instance) {
    delete (WeatherSatDecoderModule*)instance;
}

MOD_EXPORT void _END_() {
    config.disableAutoSave();
    config.save();
}
