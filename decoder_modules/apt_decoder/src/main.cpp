#include <imgui.h>
#include <module.h>
#include <gui/gui.h>
#include <gui/style.h>
#include <config.h>
#include <core.h>
#include <signal_path/signal_path.h>
#include <signal_path/vfo_manager.h>
#include <dsp/demod/fm.h>
#include <dsp/multirate/rational_resampler.h>
#include <dsp/sink/handler_sink.h>
#include <gui/widgets/line_push_image.h>
#include <utils/flog.h>
#include "apt.h"
#include <string>

// CR34L fork: NOAA APT decoder (137 MHz). Takes the VFO IQ, FM-demodulates it,
// resamples to 20800 Hz and runs the in-tree streaming APT core (apt.h), which
// recovers the 2400 Hz subcarrier, syncs on the line pulses and builds the image
// line by line. Validated offline against a real NOAA pass recording.

#define VFO_SR   48000.0
#define VFO_BW   40000.0
#define APT_SR   20800.0

SDRPP_MOD_INFO{
    /* Name:            */ "apt_decoder",
    /* Description:     */ "NOAA APT weather-image decoder (137 MHz)",
    /* Author:          */ "CR34L",
    /* Version:         */ 0, 1, 0,
    /* Max instances    */ -1
};

ConfigManager config;

class AptDecoderModule : public ModuleManager::Instance {
public:
    AptDecoderModule(std::string name) : img(apt::LINE_WIDTH, 512) {
        this->name = name;

        apt.init([this](const uint8_t* px, int idx) { onLine(px, idx); }, APT_SR);

        // DSP: VFO -> FM demod -> resample to 20800 -> handler -> APT core
        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, 0, VFO_BW, VFO_SR, VFO_BW, VFO_SR, false);
        fm.init(vfo->output, VFO_SR, 34000.0, false);
        resamp.init(&fm.out, VFO_SR, APT_SR);
        sink.init(&resamp.out, sinkHandler, this);

        fm.start();
        resamp.start();
        sink.start();

        loadConfig();
        gui::menu.registerEntry(name, menuHandler, this, NULL);
    }

    ~AptDecoderModule() {
        gui::menu.removeEntry(name);
        if (vfo) {
            sink.stop();
            resamp.stop();
            fm.stop();
            sigpath::vfoManager.deleteVFO(vfo);
            vfo = NULL;
        }
    }

    void postInit() {}

    void enable() {
        double bw = VFO_BW;
        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, 0, bw, VFO_SR, bw, VFO_SR, false);
        fm.setInput(vfo->output);
        fm.start();
        resamp.start();
        sink.start();
        enabled = true;
    }

    void disable() {
        sink.stop();
        resamp.stop();
        fm.stop();
        sigpath::vfoManager.deleteVFO(vfo);
        vfo = NULL;
        enabled = false;
    }

    bool isEnabled() { return enabled; }

private:
    void onLine(const uint8_t* px, int idx) {
        uint8_t* line = img.acquireNextLine();
        for (int k = 0; k < apt::LINE_WIDTH; k++) {
            line[k * 4 + 0] = px[k];
            line[k * 4 + 1] = px[k];
            line[k * 4 + 2] = px[k];
            line[k * 4 + 3] = 255;
        }
        img.releaseNextLine();
        lineCount = idx + 1;
    }

    static void sinkHandler(float* data, int count, void* ctx) {
        AptDecoderModule* _this = (AptDecoderModule*)ctx;
        _this->apt.process(data, count);
    }

    static void menuHandler(void* ctx) {
        AptDecoderModule* _this = (AptDecoderModule*)ctx;
        float menuWidth = ImGui::GetContentRegionAvail().x;

        if (!_this->enabled) { style::beginDisabled(); }

        ImGui::TextWrapped("Tune the '%s' VFO onto a NOAA APT signal at ~137 MHz during a pass.", _this->name.c_str());
        ImGui::Text("Lines: %d", _this->lineCount);

        if (ImGui::Button(("Show image##apt_show_" + _this->name).c_str(), ImVec2(menuWidth, 0))) {
            _this->showImage = true;
            _this->saveConfig();
        }
        if (ImGui::Button(("Clear##apt_clear_" + _this->name).c_str(), ImVec2(menuWidth * 0.5f - 4, 0))) {
            _this->img.clear();
            _this->apt.reset();
            _this->lineCount = 0;
        }
        ImGui::SameLine();
        if (ImGui::Button(("Save PNG##apt_save_" + _this->name).c_str(), ImVec2(menuWidth * 0.5f - 4, 0))) {
            std::string path = core::args["root"].s() + "/apt_" + _this->name + ".png";
            _this->img.save(path);
            _this->lastSave = path;
        }
        if (!_this->lastSave.empty()) { ImGui::TextDisabled("Saved: %s", _this->lastSave.c_str()); }

        if (!_this->enabled) { style::endDisabled(); }

        if (_this->showImage) { _this->drawImageWindow(); }
    }

    void drawImageWindow() {
        bool open = true;
        ImGui::SetNextWindowSize(ImVec2(540, 700), ImGuiCond_FirstUseEver);
        if (!ImGui::Begin(("NOAA APT image##apt_win_" + name).c_str(), &open)) {
            ImGui::End();
            if (!open) { showImage = false; saveConfig(); }
            return;
        }
        ImGui::Text("Lines: %d  (channel A | telemetry | channel B)", lineCount);
        img.draw(ImVec2(ImGui::GetContentRegionAvail().x, 0));
        ImGui::End();
        if (!open) { showImage = false; saveConfig(); }
    }

    void loadConfig() {
        config.acquire();
        if (config.conf.contains(name) && config.conf[name].contains("showImage")) {
            showImage = config.conf[name]["showImage"];
        }
        config.release();
    }

    void saveConfig() {
        config.acquire();
        config.conf[name]["showImage"] = showImage;
        config.release(true);
    }

    std::string name;
    bool enabled = true;

    VFOManager::VFO* vfo = NULL;
    dsp::demod::FM<float> fm;
    dsp::multirate::RationalResampler<float> resamp;
    dsp::sink::Handler<float> sink;
    apt::Decoder apt;

    ImGui::LinePushImage img;
    int lineCount = 0;
    bool showImage = false;
    std::string lastSave;
};

MOD_EXPORT void _INIT_() {
    json def = json({});
    config.setPath(core::args["root"].s() + "/apt_decoder_config.json");
    config.load(def);
    config.enableAutoSave();
}

MOD_EXPORT ModuleManager::Instance* _CREATE_INSTANCE_(std::string name) {
    return new AptDecoderModule(name);
}

MOD_EXPORT void _DELETE_INSTANCE_(void* instance) {
    delete (AptDecoderModule*)instance;
}

MOD_EXPORT void _END_() {
    config.disableAutoSave();
    config.save();
}
