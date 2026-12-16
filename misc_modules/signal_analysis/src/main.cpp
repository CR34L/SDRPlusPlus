#include <imgui.h>
#include <module.h>
#include <gui/gui.h>
#include <gui/style.h>
#include <gui/smgui.h>
#include <gui/main_window.h>
#include <signal_path/signal_path.h>
#include <config.h>
#include <core.h>
#include <radio_interface.h>
#include <chrono>
#include <thread>
#include <mutex>
#include <map>
#include <cmath>
#include "signal_analyzer.h"
#include "signal_analysis_interface.h"

SDRPP_MOD_INFO{
    /* Name:            */ "signal_analysis",
    /* Description:     */ "Guesses the modulation of a signal and switches the demodulator",
    /* Author:          */ "CR34L",
    /* Version:         */ 0, 1, 0,
    /* Max instances    */ 1
};

ConfigManager config;

static const char* MODE_NAMES[8] = { "NFM", "WFM", "AM", "DSB", "USB", "CW", "LSB", "RAW" };
static const double MATCH_TOL = 500.0;  // Hz: a remembered mode applies within this distance

// Looks at the signal on the selected VFO: suggests the modulation, offers quick
// select buttons for the demodulator and remembers the choice per frequency.
// Whenever the VFO lands on a remembered frequency (by hand or by the scanner) the
// demodulator switches; leaving it, the previous one comes back.
class SignalAnalysisModule : public ModuleManager::Instance {
public:
    SignalAnalysisModule(std::string name) {
        this->name = name;
        loadConfig();
        gui::menu.registerEntry(name, menuHandler, this, NULL);
        core::modComManager.registerInterface("signal_analysis", name, moduleInterfaceHandler, this);
        run = true;
        workerThread = std::thread(&SignalAnalysisModule::worker, this);
    }

    ~SignalAnalysisModule() {
        run = false;
        if (workerThread.joinable()) { workerThread.join(); }
        core::modComManager.unregisterInterface(name);
        gui::menu.removeEntry(name);
    }

    void postInit() {}
    void enable() { enabled = true; }
    void disable() { enabled = false; }
    bool isEnabled() { return enabled; }

private:
    static void menuHandler(void* ctx) {
        SignalAnalysisModule* _this = (SignalAnalysisModule*)ctx;
        float menuWidth = ImGui::GetContentRegionAvail().x;

        signal_analyzer::Result r;
        double f;
        {
            std::lock_guard<std::mutex> lck(_this->mtx);
            r = _this->sig;
            f = _this->sigFreq;
        }
        std::string vfo;
        int curMode = -1;
        if (_this->radioVfo(vfo)) { core::modComManager.callInterface(vfo, RADIO_IFACE_CMD_GET_MODE, NULL, &curMode); }
        if (f == 0 || !gui::mainWindow.isPlaying()) {
            ImGui::TextDisabled("Start the source to analyse signals");
            return;
        }

        ImGui::Text("%.4f MHz", f / 1e6);
        if (r.signal) {
            ImGui::TextColored(ImVec4(0.5f, 0.9f, 0.6f, 1), "%s", r.text.c_str());
            if (r.mode >= 0) {
                ImGui::SameLine();
                ImGui::TextDisabled("-> %s", MODE_NAMES[r.mode]);
            }
        }
        else {
            ImGui::TextDisabled("%s", r.text.empty() ? "No signal" : r.text.c_str());
        }

        // quick select: demodulator in use blue, suggestion green
        const float gap = ImGui::GetStyle().ItemSpacing.x;
        const float w = (menuWidth - 3 * gap) / 4.0f;
        const float h = ImGui::GetFrameHeight() * 1.45f;
        static const int ORDER[8] = { signal_analyzer::NFM, signal_analyzer::WFM, signal_analyzer::AM, signal_analyzer::DSB,
                                      signal_analyzer::USB, signal_analyzer::LSB, signal_analyzer::CW, signal_analyzer::RAW };
        for (int k = 0; k < 8; k++) {
            const int md = ORDER[k];
            if (k % 4) { ImGui::SameLine(0, gap); }
            int colors = 0;
            if (md == curMode) {
                ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.16f, 0.42f, 0.78f, 1.0f));
                colors = 1;
            }
            else if (r.signal && md == r.mode) {
                ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.13f, 0.52f, 0.25f, 1.0f));
                colors = 1;
            }
            char lbl[64];
            snprintf(lbl, sizeof(lbl), "%s##sigana_mode_%d_%s", MODE_NAMES[md], md, _this->name.c_str());
            if (ImGui::Button(lbl, ImVec2(w, h))) {
                std::lock_guard<std::mutex> lck(_this->mtx);
                if (!_this->overrideActive) {
                    _this->savedMode = curMode;
                    _this->overrideActive = true;
                }
                _this->setMode(md);
                _this->remember(f, md);
            }
            ImGui::PopStyleColor(colors);
        }

        int rm;
        {
            std::lock_guard<std::mutex> lck(_this->mtx);
            rm = _this->remembered(f);
        }
        if (rm >= 0) {
            ImGui::TextDisabled("Saved for this frequency: %s", MODE_NAMES[rm]);
            ImGui::SameLine();
            if (ImGui::SmallButton(("forget##sigana_forget_" + _this->name).c_str())) {
                std::lock_guard<std::mutex> lck(_this->mtx);
                _this->forget(f);
            }
        }
        ImGui::TextDisabled("%d frequencies remembered", (int)_this->modeMem.size());
        SmGui::Hint("Green = what the signal looks like, blue = demodulator in use. A click switches and remembers it for this frequency; it comes back whenever you or the scanner tune there.\n"
                    "Grün = wonach das Signal aussieht, blau = aktiver Demodulator. Ein Klick schaltet um und merkt es sich für diese Frequenz; es kommt wieder, sobald du oder der Scanner dorthin abstimmen.");
    }

    static void moduleInterfaceHandler(int code, void* in, void* out, void* ctx) {
        SignalAnalysisModule* _this = (SignalAnalysisModule*)ctx;
        if (code == SIGANA_IFACE_CMD_GET_SAVED_MODE && in && out) {
            std::lock_guard<std::mutex> lck(_this->mtx);
            *(int*)out = _this->remembered(*(double*)in);
        }
    }

    bool radioVfo(std::string& vfo) {
        vfo = gui::waterfall.selectedVFO;
        return !vfo.empty() && core::modComManager.interfaceExists(vfo) && core::modComManager.getModuleName(vfo) == "radio";
    }

    double vfoFreq() {
        std::string vfo = gui::waterfall.selectedVFO;
        double f = gui::waterfall.getCenterFrequency();
        if (!vfo.empty()) { f += sigpath::vfoManager.getOffset(vfo); }
        return f;
    }

    void setMode(int md) {
        std::string vfo;
        if (!radioVfo(vfo)) { return; }
        core::modComManager.callInterface(vfo, RADIO_IFACE_CMD_SET_MODE, &md, NULL);
    }

    // remembered demodulators, keyed by frequency in 100 Hz (caller holds mtx)
    static long long key(double f) { return std::llround(f / 100.0); }

    int remembered(double f) {
        auto it = modeMem.lower_bound(key(f - MATCH_TOL));
        if (it != modeMem.end() && fabs(it->first * 100.0 - f) <= MATCH_TOL) { return it->second; }
        return -1;
    }

    void remember(double f, int md) {
        forget(f);
        modeMem[key(f)] = md;
        saveConfig();
    }

    void forget(double f) {
        for (auto it = modeMem.begin(); it != modeMem.end();) {
            if (fabs(it->first * 100.0 - f) <= MATCH_TOL) { it = modeMem.erase(it); } else { ++it; }
        }
        saveConfig();
    }

    void worker() {
        while (run) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            std::string vfo;
            if (!enabled || !gui::mainWindow.isPlaying() || !radioVfo(vfo)) { continue; }
            const double f = vfoFreq();

            // full-resolution FFT; no other waterfall lock may be held here
            if (gui::waterfall.copyRawFFT(rawBuf)) {
                const double bw = gui::waterfall.getBandwidth();
                const double start = gui::waterfall.getCenterFrequency() - bw / 2.0;
                signal_analyzer::Result r = signal_analyzer::analyze(rawBuf, start, bw, f);
                std::lock_guard<std::mutex> lck(mtx);
                sig = r;
                sigFreq = f;
            }

            // landed somewhere else: remembered demodulator on, or the previous one back
            if (fabs(f - lastFreq) <= 1.0) { continue; }
            lastFreq = f;
            int cur = -1;
            core::modComManager.callInterface(vfo, RADIO_IFACE_CMD_GET_MODE, NULL, &cur);
            std::lock_guard<std::mutex> lck(mtx);
            int rm = remembered(f);
            if (rm >= 0) {
                if (!overrideActive) {
                    savedMode = cur;
                    overrideActive = true;
                }
                if (rm != cur) { setMode(rm); }
            }
            else if (overrideActive) {
                overrideActive = false;
                if (savedMode >= 0 && savedMode != cur) { setMode(savedMode); }
            }
        }
    }

    void loadConfig() {
        config.acquire();
        if (config.conf.contains(name) && config.conf[name].contains("modes")) {
            for (auto& e : config.conf[name]["modes"]) {
                if (e.is_array() && e.size() == 2) { modeMem[(long long)e[0]] = std::clamp<int>(e[1], 0, 7); }
            }
        }
        config.release();
    }

    void saveConfig() {
        config.acquire();
        json jm = json::array();
        for (auto& [k, md] : modeMem) { jm.push_back({ k, md }); }
        config.conf[name]["modes"] = jm;
        config.release(true);
    }

    std::string name;
    bool enabled = true;
    bool run = false;
    std::thread workerThread;
    std::mutex mtx;
    signal_analyzer::Result sig;
    double sigFreq = 0;
    std::vector<float> rawBuf;
    std::map<long long, int> modeMem;
    double lastFreq = 0;
    bool overrideActive = false;  // a remembered demodulator is switched on
    int savedMode = -1;           // the one before it
};

MOD_EXPORT void _INIT_() {
    json def = json({});
    config.setPath(core::args["root"].s() + "/signal_analysis_config.json");
    config.load(def);
    config.enableAutoSave();
}

MOD_EXPORT ModuleManager::Instance* _CREATE_INSTANCE_(std::string name) {
    return new SignalAnalysisModule(name);
}

MOD_EXPORT void _DELETE_INSTANCE_(void* instance) {
    delete (SignalAnalysisModule*)instance;
}

MOD_EXPORT void _END_() {
    config.disableAutoSave();
    config.save();
}
