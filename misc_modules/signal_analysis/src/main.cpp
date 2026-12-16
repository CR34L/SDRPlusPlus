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
#include "digital_analyzer.h"
#include <dsp/stream.h>
#include <dsp/sink/handler_sink.h>
#include <fstream>
#include <cstdlib>
#include "signal_analysis_interface.h"
#include "burst_capture.h"
#include <gui/tuner.h>
#include <filesystem>
#include <atomic>
#include <spawn.h>
#include <signal.h>
#include <sys/wait.h>
extern char** environ;

SDRPP_MOD_INFO{
    /* Name:            */ "signal_analysis",
    /* Description:     */ "Guesses the modulation of a signal and switches the demodulator",
    /* Author:          */ "CR34L",
    /* Version:         */ 0, 1, 0,
    /* Max instances    */ 1
};

ConfigManager config;

static const char* MODE_NAMES[8] = { "NFM", "WFM", "AM", "DSB", "USB", "CW", "LSB", "RAW" };
static const double MATCH_TOL = 500.0;
static const float MIN_SNR_DIGITAL = 12.0f;  // dB: below this the features are noise  // Hz: a remembered mode applies within this distance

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
        // burst recorder
        burst.dir = core::args["root"].s() + "/captures";
        std::error_code ec;
        std::filesystem::create_directories(burst.dir, ec);
        burst.rtl433 = findRtl433();
        burst.centerFreq = []() { return gui::waterfall.getCenterFrequency(); };
        burst.setIgnore(ignoreList);
        burst.start();
        wfHandler.ctx = this;
        wfHandler.handler = drawCaptures;
        gui::waterfall.onFFTRedraw.bindHandler(&wfHandler);

        // wideband IQ for the digital analysis
        iqSink.init(&iqStream, iqHandler, this);
        iqSink.start();
        sigpath::iqFrontEnd.bindIQStream(&iqStream);

        run = true;
        workerThread = std::thread(&SignalAnalysisModule::worker, this);
    }

    ~SignalAnalysisModule() {
        run = false;
        if (workerThread.joinable()) { workerThread.join(); }
        sigpath::iqFrontEnd.unbindIQStream(&iqStream);
        iqSink.stop();
        gui::waterfall.onFFTRedraw.unbindHandler(&wfHandler);
        stopPlayback();
        burst.stop();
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
            _this->drawCaptureMenu();
            return;
        }

        ImGui::Text("%.4f MHz", f / 1e6);

        digital_analyzer::Result d;
        bool pending;
        {
            std::lock_guard<std::mutex> lck(_this->mtx);
            d = _this->dig;
        }
        {
            std::lock_guard<std::mutex> lck(_this->capMtx);
            pending = _this->capArmed && !d.valid;
        }

        // the answer first: what is this signal?
        ImGui::Spacing();
        ImGui::TextDisabled("What is this signal?");
        const ImVec4 answerCol(1.0f, 0.85f, 0.3f, 1);
        std::string answer, sub;
        if (!r.signal) {
            answer = "No signal";
        }
        else if (d.valid && d.digital) {
            // first matching system, else the modulation
            std::string first = d.systems.substr(0, d.systems.find(", "));
            answer = first.empty() ? ("Digital " + d.modulation) : first;
            char b[160];
            int k = snprintf(b, sizeof(b), "Digital, %s", d.modulation.c_str());
            if (d.symbolRate > 0) { k += snprintf(b + k, sizeof(b) - k, ", %.0f Bd", d.symbolRate); }
            if (d.deviation > 0 && d.modulation.find("FSK") != std::string::npos) { k += snprintf(b + k, sizeof(b) - k, ", +-%.1f kHz", d.deviation / 1000.0); }
            k += snprintf(b + k, sizeof(b) - k, ", %.1f kHz wide", r.width / 1000.0);
            if (d.bursty) { snprintf(b + k, sizeof(b) - k, ", bursts"); }
            sub = b;
        }
        else if (d.valid) {
            answer = std::string("Analog ") + (r.mode >= 0 ? MODE_NAMES[r.mode] : "or unknown");
            sub = r.text;
        }
        else if (r.snr < MIN_SNR_DIGITAL) {
            answer = r.mode >= 0 ? MODE_NAMES[r.mode] : "Unclear";
            char b[120];
            snprintf(b, sizeof(b), "%s; too weak to check for digital (%.0f dB, needs %.0f)", r.text.c_str(), r.snr, MIN_SNR_DIGITAL);
            sub = b;
        }
        else {
            answer = pending ? "Analysing..." : "Unclear";
            sub = r.text;
        }
        // fixed height, so the menu below doesn't jump when the text changes;
        // what doesn't fit is in the tooltip
        std::string full = answer + (sub.empty() ? "" : "\n" + sub);
        std::string also;
        if (d.valid && d.digital) {
            size_t comma = d.systems.find(", ");
            if (comma != std::string::npos) { also = "Also possible: " + d.systems.substr(comma + 2); }
            else if (d.systems.empty()) { also = "No known system with this modulation and rate"; }
            full += "\n" + (SmGui::hintLanguage == 1 ? d.whyDe : d.whyEn) + "\n" + (also.empty() ? std::string() : also + "\n") + "Analog demodulators won't make it readable; use a decoder.";
        }
        if (d.valid) { full += "\n\n" + d.details; }
        const float lh = ImGui::GetTextLineHeightWithSpacing();
        const float boxH = lh * 1.5f + lh * 9.0f + ImGui::GetStyle().WindowPadding.y;
        ImGui::BeginChild(("##sigana_answer_" + _this->name).c_str(), ImVec2(0, boxH), false, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
        ImGui::SetWindowFontScale(1.5f);
        ImGui::TextColored(r.signal ? answerCol : ImVec4(0.6f, 0.6f, 0.6f, 1), "%s", answer.c_str());
        ImGui::SetWindowFontScale(1.0f);
        ImGui::PushTextWrapPos(0);
        if (!sub.empty()) { ImGui::TextColored(ImVec4(0.4f, 0.8f, 1.0f, 1), "%s", sub.c_str()); }
        if (d.valid && d.digital) {
            // why: the evidence in the hint language
            const std::string& why = SmGui::hintLanguage == 1 ? d.whyDe : d.whyEn;
            if (!why.empty()) { ImGui::TextColored(ImVec4(0.85f, 0.85f, 0.85f, 1), "%s", why.c_str()); }
            if (!also.empty()) { ImGui::TextDisabled("%s", also.c_str()); }
            ImGui::TextDisabled("Analog demodulators won't make it readable; use a decoder.");
        }
        ImGui::PopTextWrapPos();
        ImGui::EndChild();
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip("%s", full.c_str()); }
        ImGui::Spacing();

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
        else { ImGui::TextDisabled("Nothing saved for this frequency"); }  // keeps the height
        ImGui::TextDisabled("%d frequencies remembered", (int)_this->modeMem.size());
        SmGui::Hint("Green = what the signal looks like, blue = demodulator in use. A click switches and remembers it for this frequency; it comes back whenever you or the scanner tune there.\n"
                    "Grün = wonach das Signal aussieht, blau = aktiver Demodulator. Ein Klick schaltet um und merkt es sich für diese Frequenz; es kommt wieder, sobald du oder der Scanner dorthin abstimmen.");
        _this->drawCaptureMenu();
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

    // ---- burst recorder: menu part ----
    void drawCaptureMenu() {
        ImGui::Spacing();
        ImGui::Separator();
        ImGui::TextUnformatted("Burst recorder");
        bool on = burst.settings.on;
        if (ImGui::Checkbox(("Record every burst in the band##sigana_cap_on_" + name).c_str(), &on)) {
            burst.settings.on = on;
            if (on) { showCaptures = true; }
            saveConfig();
        }
        {
            // big button that opens / closes the captures window, with the count
            const int n = burst.count();
            std::string lbl = std::string(showCaptures ? "Close captures" : "Open captures") + (n ? " (" + std::to_string(n) + ")" : "") + "###sigana_cap_btn_" + name;
            ImGui::PushStyleColor(ImGuiCol_Button, showCaptures ? ImVec4(0.25f, 0.45f, 0.7f, 1) : ImVec4(0.2f, 0.55f, 0.3f, 1));
            ImGui::PushStyleColor(ImGuiCol_ButtonHovered, showCaptures ? ImVec4(0.3f, 0.52f, 0.8f, 1) : ImVec4(0.25f, 0.65f, 0.35f, 1));
            if (ImGui::Button(lbl.c_str(), ImVec2(ImGui::GetContentRegionAvail().x, ImGui::GetFrameHeight() * 1.6f))) {
                showCaptures = !showCaptures;
                saveConfig();
            }
            ImGui::PopStyleColor(2);
        }
        if (burst.settings.on) {
            ImGui::TextDisabled("%d captures, %d on air, %d in work", burst.count(), burst.active(), burst.pending());
        }
        SmGui::Hint("Keeps the last seconds of the whole band in memory. Every signal that appears anywhere is cut out with its beginning, so nothing has to be tuned first, then analysed and run through rtl_433 (250+ device protocols, pulse analysis of unknown ones). The captures window lists them for a closer look.\n"
                    "Hält die letzten Sekunden des ganzen Bandes im Speicher. Jedes Signal, das irgendwo auftaucht, wird samt Anfang herausgeschnitten, ohne vorher abstimmen zu müssen, analysiert und durch rtl_433 geschickt (über 250 Geräteprotokolle, Pulsanalyse unbekannter). Im Fenster \"Captures\" lässt es sich in Ruhe auseinandernehmen.");
    }

    // ---- burst recorder: window and marks in the spectrum ----
    static void drawCaptures(ImGui::WaterFall::FFTRedrawArgs args, void* ctx) {
        SignalAnalysisModule* _this = (SignalAnalysisModule*)ctx;
        _this->drawMarks(args);
        if (_this->showCaptures) { _this->drawCaptureWindow(); }
    }

    // a small triangle on top of the spectrum for each capture of the last 30 s
    void drawMarks(const ImGui::WaterFall::FFTRedrawArgs& args) {
        if (!burst.settings.on) { return; }
        const auto now = std::chrono::steady_clock::now();
        burst.withList([&](std::deque<burst_capture::Capture>& list) {
            for (auto& c : list) {
                const double age = std::chrono::duration<double>(now - c.seen).count();
                if (age > 30) { break; }
                if (c.freq < args.lowFreq || c.freq > args.highFreq) { continue; }
                const float x = args.min.x + (float)((c.freq - args.lowFreq) * args.freqToPixelRatio);
                const float y = args.min.y + 2;
                const int alpha = (int)(255 * std::max(0.3, 1.0 - age / 30.0));
                const ImU32 col = !c.decoded.empty() ? IM_COL32(80, 220, 100, alpha) : c.dig.digital ? IM_COL32(90, 190, 255, alpha) : IM_COL32(255, 210, 80, alpha);
                args.window->DrawList->AddTriangleFilled(ImVec2(x - 5, y), ImVec2(x + 5, y), ImVec2(x, y + 8), col);
                if (c.id == selCapture) { args.window->DrawList->AddTriangle(ImVec2(x - 7, y - 1), ImVec2(x + 7, y - 1), ImVec2(x, y + 10), IM_COL32(255, 255, 255, 255), 1.5f); }
            }
        });
    }

    void drawCaptureWindow() {
        // docked to the right edge of the main window, full height, each time it opens
        // (it can still be moved afterwards)
        {
            const ImGuiViewport* vp = ImGui::GetMainViewport();
            const float w = std::min(720.0f, vp->WorkSize.x * 0.4f);
            ImGui::SetNextWindowPos(ImVec2(vp->WorkPos.x + vp->WorkSize.x - w, vp->WorkPos.y), ImGuiCond_Appearing);
            ImGui::SetNextWindowSize(ImVec2(w, vp->WorkSize.y), ImGuiCond_Appearing);
        }
        bool open = true;
        if (!ImGui::Begin(("Captures##sigana_captures_" + name).c_str(), &open)) {
            ImGui::End();
            if (!open) { showCaptures = false; saveConfig(); }
            return;
        }
        // controls
        bool on = burst.settings.on;
        if (ImGui::Checkbox("Record##sigana_cap_rec", &on)) {
            burst.settings.on = on;
            saveConfig();
        }
        ImGui::SameLine();
        float trig = burst.settings.trigger;
        ImGui::SetNextItemWidth(140);
        if (ImGui::SliderFloat("Trigger##sigana_cap_trig", &trig, 6.0f, 40.0f, "%.0f dB")) {
            burst.settings.trigger = trig;
            saveConfig();
        }
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip("How far above the noise of its frequency a signal must rise to be recorded.\nWie weit ein Signal über das Rauschen seiner Frequenz steigen muss, um aufgenommen zu werden."); }
        ImGui::SameLine();
        float merge = burst.settings.mergeHz / 1000.0f;
        ImGui::SetNextItemWidth(120);
        if (ImGui::SliderFloat("Merge##sigana_cap_merge", &merge, 0.0f, 100.0f, "%.0f kHz")) {
            burst.settings.mergeHz = merge * 1000.0f;
            saveConfig();
        }
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Parts closer than this are one signal (FSK tones, keying splatter). Lower it for narrow channels side by side.\nTeile, die näher beieinander liegen, gelten als ein Signal (FSK-Töne, Tastspritzer). Für enge Nachbarkanäle verkleinern."); }
        ImGui::SameLine();
        if (ImGui::Button("Clear##sigana_cap_clear")) {
            burst.clear();
            selCapture = 0;
        }
        ImGui::SameLine();
        ImGui::TextDisabled("%d | on air %d | in work %d", burst.count(), burst.active(), burst.pending());
        if (burst.rtl433.empty()) {
            ImGui::TextColored(ImVec4(1, 0.6f, 0.3f, 1), "rtl_433 not found - install it for device decoding: brew install rtl_433");
        }
        else {
            bool use = burst.settings.useRtl433;
            if (ImGui::Checkbox("Decode with rtl_433##sigana_cap_rtl", &use)) {
                burst.settings.useRtl433 = use;
                saveConfig();
            }
        }
        if (!ignoreList.empty()) {
            ImGui::SameLine();
            if (ImGui::SmallButton(("Ignored: " + std::to_string(ignoreList.size()) + " (reset)##sigana_cap_ign").c_str())) {
                ignoreList.clear();
                burst.setIgnore(ignoreList);
                saveConfig();
            }
        }
        if (!gui::mainWindow.isPlaying()) { ImGui::TextDisabled("Start the source to record."); }
        {
            auto decs = burst.decoders();
            if (!decs.empty() && ImGui::CollapsingHeader(("Own decoders (" + std::to_string(decs.size()) + ")###sigana_cap_decs").c_str())) {
                std::string del;
                for (auto& [k, v] : decs) {
                    if (ImGui::SmallButton(("x##sigana_dec_del_" + k).c_str())) { del = k; }
                    ImGui::SameLine();
                    ImGui::TextColored(ImVec4(0.4f, 0.9f, 0.45f, 1), "%s", k.c_str());
                    ImGui::SameLine();
                    if (v.fields.empty()) { ImGui::TextDisabled("%s", v.spec.c_str()); }
                    else { ImGui::TextDisabled("%d fields | %s", (int)v.fields.size(), v.spec.c_str()); }
                }
                if (!del.empty()) {
                    decs.erase(del);
                    burst.setDecoders(decs);
                    saveConfig();
                }
            }
        }

        // signals on air now, with a capture button each (steady ones don't trigger)
        {
            auto air = burst.onAir();
            if (burst.settings.on && ImGui::CollapsingHeader(("On air now (" + std::to_string(air.size()) + ")###sigana_cap_air").c_str(), ImGuiTreeNodeFlags_DefaultOpen)) {
                if (air.empty()) { ImGui::TextDisabled("Nothing above the trigger right now."); }
                for (size_t i = 0; i < air.size(); i++) {
                    auto& o = air[i];
                    if (ImGui::SmallButton(("Capture##sigana_air_" + std::to_string(i)).c_str())) { burst.captureNow(o.freq, o.width, 2.0); }
                    if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Records the last 2 s of this signal and analyses it.\nNimmt die letzten 2 s dieses Signals auf und analysiert sie."); }
                    ImGui::SameLine();
                    if (ImGui::SmallButton(("Tune##sigana_air_t_" + std::to_string(i)).c_str()) && !gui::waterfall.selectedVFO.empty()) { tuner::normalTuning(gui::waterfall.selectedVFO, o.freq); }
                    ImGui::SameLine();
                    ImGui::Text("%.4f MHz   %.1f kHz   +%.0f dB", o.freq / 1e6, o.width / 1000, o.level);
                }
            }
        }

        // list
        burst_capture::Capture sel;
        bool haveSel = false;
        const float listH = std::max(120.0f, ImGui::GetContentRegionAvail().y * 0.38f);
        if (ImGui::BeginTable("##sigana_cap_table", 6, ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_Resizable, ImVec2(0, listH))) {
            ImGui::TableSetupScrollFreeze(0, 1);
            ImGui::TableSetupColumn("Time", ImGuiTableColumnFlags_WidthFixed, 90);
            ImGui::TableSetupColumn("MHz", ImGuiTableColumnFlags_WidthFixed, 80);
            ImGui::TableSetupColumn("ms", ImGuiTableColumnFlags_WidthFixed, 50);
            ImGui::TableSetupColumn("kHz", ImGuiTableColumnFlags_WidthFixed, 50);
            ImGui::TableSetupColumn("dB", ImGuiTableColumnFlags_WidthFixed, 32);
            ImGui::TableSetupColumn("What", ImGuiTableColumnFlags_WidthStretch);
            ImGui::TableHeadersRow();
            burst.withList([&](std::deque<burst_capture::Capture>& list) {
                for (auto& c : list) {
                    ImGui::TableNextRow();
                    ImGui::TableSetColumnIndex(0);
                    const bool isSel = c.id == selCapture;
                    if (ImGui::Selectable((c.time + "##cap" + std::to_string(c.id)).c_str(), isSel, ImGuiSelectableFlags_SpanAllColumns)) { selCapture = c.id; }
                    if (isSel) {
                        sel = c;
                        haveSel = true;
                    }
                    ImGui::TableSetColumnIndex(1);
                    ImGui::Text("%.4f", c.freq / 1e6);
                    ImGui::TableSetColumnIndex(2);
                    ImGui::Text("%.0f", c.duration * 1000);
                    ImGui::TableSetColumnIndex(3);
                    ImGui::Text("%.1f", c.width / 1000);
                    ImGui::TableSetColumnIndex(4);
                    ImGui::Text("%.0f", c.snr);
                    ImGui::TableSetColumnIndex(5);
                    const ImVec4 col = !c.decoded.empty() ? ImVec4(0.4f, 0.9f, 0.45f, 1) : c.dig.digital ? ImVec4(0.4f, 0.8f, 1.0f, 1) : ImVec4(0.75f, 0.75f, 0.75f, 1);
                    ImGui::TextColored(col, "%s%s", c.continuous ? "[continuous] " : "", c.summary.c_str());
                }
            });
            ImGui::EndTable();
        }

        // details of the selected capture
        if (haveSel) {
            ImGui::Separator();
            ImGui::Text("#%d  %s  %.4f MHz  %.0f ms  %.1f kHz  %.0f dB%s", sel.id, sel.time.c_str(), sel.freq / 1e6, sel.duration * 1000, sel.width / 1000, sel.snr, sel.continuous ? "  (continuous, first seconds)" : "");
            if (ImGui::Button("Tune here##sigana_cap_tune") && !gui::waterfall.selectedVFO.empty()) { tuner::normalTuning(gui::waterfall.selectedVFO, sel.freq); }
            ImGui::SameLine();
            if (ImGui::Button("Ignore this frequency##sigana_cap_ignore")) {
                ignoreList.push_back(sel.freq);
                burst.setIgnore(ignoreList);
                saveConfig();
            }
            ImGui::SameLine();
            if (ImGui::Button("Show file##sigana_cap_file")) {
#ifdef __APPLE__
                std::string cmd = "open -R \"" + sel.file + "\"";
#else
                std::string cmd = "xdg-open \"" + burst.dir + "\"";
#endif
                system(cmd.c_str());
            }
            if (ImGui::IsItemHovered()) { ImGui::SetTooltip("cf32 IQ, signal at 0 Hz, rate in the file name. Opens in Universal Radio Hacker, inspectrum, rtl_433 -r.\ncf32-IQ, Signal bei 0 Hz, Rate im Dateinamen. Lässt sich in Universal Radio Hacker, inspectrum, rtl_433 -r öffnen."); }
            if (!sel.pdv.empty()) {
                ImGui::SameLine();
                if (ImGui::Button("Pulse viewer (web)##sigana_cap_pdv")) {
#ifdef __APPLE__
                    std::string cmd = "open '" + sel.pdv + "'";
#else
                    std::string cmd = "xdg-open '" + sel.pdv + "'";
#endif
                    system(cmd.c_str());
                }
                if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Opens the pulses in the triq.org pulse viewer (sends them to that site).\nÖffnet die Pulse im Pulse-Viewer von triq.org (schickt sie an diese Seite)."); }
            }
            // listen: demodulate the capture and play it
            ImGui::SameLine();
            if (ImGui::Button(playing ? "Stop##sigana_cap_listen" : "Listen##sigana_cap_listen")) {
                if (playing) { stopPlayback(); }
                else { listen(sel); }
            }
            ImGui::SameLine();
            ImGui::SetNextItemWidth(70);
            ImGui::Combo("##sigana_cap_lmode", &listenMode, "NFM\0AM\0WFM\0");
            ImGui::SameLine();
            ImGui::SetNextItemWidth(70);
            ImGui::Combo("##sigana_cap_lspeed", &listenSpeed, "1x\0" "0.5x\0" "0.25x\0");
            if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Slower playback makes data tones and their steps easier to hear (lower pitch).\nLangsamer abgespielt sind Datentöne und ihre Wechsel besser zu hören (tiefer)."); }
            ImGui::SameLine();
            if (ImGui::Button("Delete##sigana_cap_del")) {
                burst.erase(sel.id);
                selCapture = 0;
            }

            ImGui::BeginChild("##sigana_cap_detail", ImVec2(0, 0), false);
            if (!sel.decoded.empty()) {
                ImGui::TextColored(ImVec4(0.4f, 0.9f, 0.45f, 1), "Decoded (rtl_433):");
                ImGui::PushTextWrapPos(0);
                ImGui::TextUnformatted(sel.decoded.c_str());
                ImGui::PopTextWrapPos();
            }
            if (sel.dig.valid) {
                if (sel.dig.digital) {
                    ImGui::TextColored(ImVec4(0.4f, 0.8f, 1.0f, 1), "Modulation: %s%s", sel.dig.modulation.c_str(),
                                       sel.dig.symbolRate > 0 ? (", " + std::to_string((int)sel.dig.symbolRate) + " Bd").c_str() : "");
                    if (sel.dig.deviation > 0 && sel.dig.modulation.find("FSK") != std::string::npos) {
                        ImGui::SameLine();
                        ImGui::TextColored(ImVec4(0.4f, 0.8f, 1.0f, 1), ", +-%.1f kHz", sel.dig.deviation / 1000.0);
                    }
                    if (!sel.dig.systems.empty()) {
                        ImGui::PushTextWrapPos(0);
                        ImGui::TextColored(ImVec4(1.0f, 0.85f, 0.3f, 1), "Likely: %s", sel.dig.systems.c_str());
                        ImGui::PopTextWrapPos();
                    }
                    {
                        const std::string& why = SmGui::hintLanguage == 1 ? sel.dig.whyDe : sel.dig.whyEn;
                        if (!why.empty()) {
                            ImGui::PushTextWrapPos(0);
                            ImGui::TextUnformatted(why.c_str());
                            ImGui::PopTextWrapPos();
                        }
                    }
                }
                else { ImGui::TextDisabled("Modulation: no digital pattern found"); }
                if (ImGui::IsItemHovered()) { ImGui::SetTooltip("%s", sel.dig.details.c_str()); }
            }
            if (!sel.pulses.empty()) {
                ImGui::TextColored(sel.irregular ? ImVec4(1, 0.6f, 0.3f, 1) : ImVec4(0.8f, 0.8f, 0.8f, 1), "Pulses: %s", sel.pulses.c_str());
                if (sel.irregular && ImGui::IsItemHovered()) {
                    ImGui::SetTooltip("The on/off times follow no pattern: interference (power supplies, LED drivers, motors) or broken pieces of packets. There is nothing to decode.\n"
                                      "Die Ein/Aus-Zeiten folgen keinem Muster: Störung (Netzteile, LED-Treiber, Motoren) oder Bruchstücke von Paketen. Da gibt es nichts zu dekodieren.");
                }
            }
            if (!sel.guess.empty()) { ImGui::Text("rtl_433: %s", sel.guess.c_str()); }
            if (!sel.flex.empty() && !sel.irregular) {
                ImGui::Spacing();
                ImGui::TextUnformatted("Build a decoder from this signal:");
                ImGui::SetNextItemWidth(160);
                ImGui::InputTextWithHint("##sigana_dec_name", "name, e.g. Garage", decName, sizeof(decName));
                ImGui::SameLine();
                std::string nm;
                for (char ch : std::string(decName)) { if (isalnum((unsigned char)ch) || ch == '_' || ch == '-') { nm += ch; } }
                if (nm.empty()) { ImGui::BeginDisabled(); }
                if (ImGui::Button("Create decoder##sigana_dec_make")) {
                    // rtl_433's suggestion with our name; it runs on every capture from now on
                    std::string spec = sel.flex;
                    size_t np = spec.find("n=");
                    if (np != std::string::npos) {
                        size_t ne = spec.find(',', np);
                        spec = spec.substr(0, np) + "n=" + nm + (ne == std::string::npos ? "" : spec.substr(ne));
                    }
                    auto decs = burst.decoders();
                    proto_decoder::Decoder nd;
                    nd.name = nm;
                    nd.spec = spec;
                    decs[nm] = nd;
                    burst.setDecoders(decs);
                    saveConfig();
                    decName[0] = 0;
                    const int id = sel.id;
                    std::thread([this, id]() { burst.redecode(id); }).detach();
                }
                if (nm.empty()) { ImGui::EndDisabled(); }
                if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
                    ImGui::SetTooltip("rtl_433 measured the pulse lengths and suggests a decoder (%s). Saved under your name, it decodes this signal into bits from now on, in every capture.\n"
                                      "rtl_433 hat die Pulslängen vermessen und schlägt einen Decoder vor. Unter deinem Namen gespeichert, dekodiert er dieses Signal ab jetzt in jedem Mitschnitt zu Bits.", sel.flex.c_str());
                }
                ImGui::SameLine();
                if (ImGui::Button("Decode again##sigana_dec_again")) {
                    const int id = sel.id;
                    std::thread([this, id]() { burst.redecode(id); }).detach();
                }
            }
            if (!sel.bits.empty()) {
                ImGui::TextUnformatted("Bits:");
                ImGui::SameLine();
                if (ImGui::SmallButton("Copy##sigana_cap_copybits")) { ImGui::SetClipboardText(sel.bits.c_str()); }
                ImGui::PushTextWrapPos(0);
                ImGui::TextColored(ImVec4(0.9f, 0.9f, 0.6f, 1), "%s", sel.bits.c_str());
                ImGui::PopTextWrapPos();
            }
            drawFieldEditor(sel);
            const float pw = ImGui::GetContentRegionAvail().x;
            if (!sel.envPlot.empty()) {
                ImGui::TextDisabled("Amplitude over time");
                ImGui::PlotLines("##sigana_cap_env", sel.envPlot.data(), (int)sel.envPlot.size(), 0, NULL, 0.0f, FLT_MAX, ImVec2(pw, 70));
                ImGui::TextDisabled("Frequency over time (kHz from the centre, where the signal is on)");
                float fmin = 0, fmax = 0;
                for (float v : sel.freqPlot) { fmin = std::min(fmin, v); fmax = std::max(fmax, v); }
                const float pad = std::max(1.0f, (fmax - fmin) * 0.1f);
                ImGui::PlotLines("##sigana_cap_frq", sel.freqPlot.data(), (int)sel.freqPlot.size(), 0, NULL, fmin - pad, fmax + pad, ImVec2(pw, 70));
            }
            if (!sel.analysis.empty() && ImGui::CollapsingHeader("Pulse analysis (rtl_433)##sigana_cap_ana")) {
                ImGui::InputTextMultiline("##sigana_cap_anatext", (char*)sel.analysis.c_str(), sel.analysis.size() + 1, ImVec2(pw, 260), ImGuiInputTextFlags_ReadOnly);
            }
            ImGui::EndChild();
        }
        else {
            ImGui::TextDisabled("Select a capture to take it apart.");
        }
        ImGui::End();
        if (!open) {
            showCaptures = false;
            saveConfig();
        }
    }

    // ---- field editor: give the sliced bits meaning ----
    // Lets the user describe what the bits of an own decoder mean (id, button,
    // temperature, ...). The result is shown live against the selected capture's bits.
    void drawFieldEditor(const burst_capture::Capture& sel) {
        auto decs = burst.decoders();
        if (decs.empty()) { return; }
        // pick the decoder to edit: keep the current one if it still exists, else first
        if (decs.find(editName) == decs.end()) {
            editName = decs.begin()->first;
            editDec = decs.begin()->second;
        }
        ImGui::Spacing();
        ImGui::Separator();
        ImGui::TextUnformatted("Fields (name the bits):");
        ImGui::SameLine();
        ImGui::SetNextItemWidth(160);
        if (ImGui::BeginCombo("##sigana_fe_dec", editName.c_str())) {
            for (auto& [k, v] : decs) {
                if (ImGui::Selectable(k.c_str(), k == editName)) {
                    editName = k;
                    editDec = v;
                }
            }
            ImGui::EndCombo();
        }

        static const char* TYPES[] = { "uint", "int", "bool", "hex" };
        bool changed = false;
        int del = -1;
        if (ImGui::BeginTable("##sigana_fe_tbl", 8, ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_BordersInnerV)) {
            ImGui::TableSetupColumn("name");
            ImGui::TableSetupColumn("start");
            ImGui::TableSetupColumn("len");
            ImGui::TableSetupColumn("type");
            ImGui::TableSetupColumn("scale");
            ImGui::TableSetupColumn("offset");
            ImGui::TableSetupColumn("unit");
            ImGui::TableSetupColumn("");
            ImGui::TableHeadersRow();
            for (size_t i = 0; i < editDec.fields.size(); i++) {
                auto& f = editDec.fields[i];
                ImGui::TableNextRow();
                ImGui::PushID((int)i);
                char nbuf[24], ubuf[12];
                snprintf(nbuf, sizeof(nbuf), "%s", f.name.c_str());
                snprintf(ubuf, sizeof(ubuf), "%s", f.unit.c_str());
                ImGui::TableSetColumnIndex(0);
                ImGui::SetNextItemWidth(90);
                if (ImGui::InputText("##n", nbuf, sizeof(nbuf))) { f.name = nbuf; changed = true; }
                ImGui::TableSetColumnIndex(1);
                ImGui::SetNextItemWidth(50);
                if (ImGui::InputInt("##s", &f.start, 0, 0)) { f.start = std::max(0, f.start); changed = true; }
                ImGui::TableSetColumnIndex(2);
                ImGui::SetNextItemWidth(50);
                if (ImGui::InputInt("##l", &f.len, 0, 0)) { f.len = std::clamp(f.len, 1, 64); changed = true; }
                ImGui::TableSetColumnIndex(3);
                ImGui::SetNextItemWidth(60);
                int ti = f.type == "int" ? 1 : f.type == "bool" ? 2 : f.type == "hex" ? 3 : 0;
                if (ImGui::Combo("##t", &ti, TYPES, 4)) { f.type = TYPES[ti]; changed = true; }
                ImGui::TableSetColumnIndex(4);
                ImGui::SetNextItemWidth(55);
                float sc = (float)f.scale;
                if (ImGui::InputFloat("##sc", &sc, 0, 0, "%g")) { f.scale = sc; changed = true; }
                ImGui::TableSetColumnIndex(5);
                ImGui::SetNextItemWidth(55);
                float of = (float)f.offset;
                if (ImGui::InputFloat("##of", &of, 0, 0, "%g")) { f.offset = of; changed = true; }
                ImGui::TableSetColumnIndex(6);
                ImGui::SetNextItemWidth(40);
                if (ImGui::InputText("##u", ubuf, sizeof(ubuf))) { f.unit = ubuf; changed = true; }
                ImGui::TableSetColumnIndex(7);
                if (ImGui::SmallButton("x")) { del = (int)i; }
                ImGui::PopID();
            }
            ImGui::EndTable();
        }
        if (del >= 0) {
            editDec.fields.erase(editDec.fields.begin() + del);
            changed = true;
        }
        if (ImGui::Button("Add field##sigana_fe_add")) {
            proto_decoder::Field f;
            f.name = "f" + std::to_string(editDec.fields.size() + 1);
            // start after the last field
            for (auto& e : editDec.fields) { f.start = std::max(f.start, e.start + e.len); }
            f.len = 8;
            editDec.fields.push_back(f);
            changed = true;
        }
        ImGui::SameLine();
        if (ImGui::Button("Prefix##sigana_fe_prefix")) { ImGui::OpenPopup("##sigana_fe_prefixpop"); }
        if (ImGui::BeginPopup("##sigana_fe_prefixpop")) {
            char pbuf[32];
            snprintf(pbuf, sizeof(pbuf), "%s", editDec.prefixHex.c_str());
            ImGui::TextUnformatted("Row must start with (hex, e.g. {8}aa):");
            if (ImGui::InputText("##pfx", pbuf, sizeof(pbuf))) { editDec.prefixHex = pbuf; changed = true; }
            ImGui::SetNextItemWidth(80);
            if (ImGui::InputInt("min bits", &editDec.minBits, 0, 0)) { editDec.minBits = std::max(0, editDec.minBits); changed = true; }
            ImGui::EndPopup();
        }

        // live preview against this capture's bits
        if (!sel.bits.empty() && !editDec.fields.empty()) {
            const std::string prev = proto_decoder::applyRows(editDec, sel.bits);
            ImGui::TextDisabled("Preview on this capture:");
            ImGui::PushTextWrapPos(0);
            if (prev.empty()) { ImGui::TextDisabled("(no row matches - check start/len, prefix, min bits)"); }
            else { ImGui::TextColored(ImVec4(0.4f, 0.9f, 0.45f, 1), "%s", prev.c_str()); }
            ImGui::PopTextWrapPos();
        }

        if (changed) {
            decs[editName] = editDec;
            burst.setDecoders(decs);
            saveConfig();
        }
    }

    // ---- listen ----
    void listen(const burst_capture::Capture& c) {
        stopPlayback();
        const std::string wav = burst.dir + "/listen.wav";
        const double speed = listenSpeed == 2 ? 0.25 : listenSpeed == 1 ? 0.5 : 1.0;
        if (!burst_capture::Engine::renderAudio(c.file, c.fs, c.width, listenMode, speed, wav)) { return; }
#ifdef __APPLE__
        const char* player = "/usr/bin/afplay";
        char* argv[] = { (char*)"afplay", (char*)wav.c_str(), NULL };
#else
        const char* player = "/usr/bin/aplay";
        char* argv[] = { (char*)"aplay", (char*)"-q", (char*)wav.c_str(), NULL };
#endif
        pid_t pid;
        if (posix_spawn(&pid, player, NULL, NULL, argv, environ) == 0) {
            playPid = pid;
            playing = true;
            std::thread([this, pid]() {
                int st;
                waitpid(pid, &st, 0);
                if (playPid == pid) {
                    playing = false;
                    playPid = 0;
                }
            }).detach();
        }
    }

    void stopPlayback() {
        if (playPid > 0) { kill(playPid, SIGTERM); }
        playPid = 0;
        playing = false;
    }

    void forget(double f) {
        for (auto it = modeMem.begin(); it != modeMem.end();) {
            if (fabs(it->first * 100.0 - f) <= MATCH_TOL) { it = modeMem.erase(it); } else { ++it; }
        }
        saveConfig();
    }

    // ---- digital analysis: channelizer on the wideband IQ (DSP thread) ----
    static void iqHandler(dsp::complex_t* data, int count, void* ctx) {
        SignalAnalysisModule* _this = (SignalAnalysisModule*)ctx;
        _this->burst.push((const std::complex<float>*)data, count, _this->iqFs);
        std::lock_guard<std::mutex> lck(_this->capMtx);
        if (!_this->capArmed || _this->capReady) { return; }
        Chan& c = _this->chan;
        const int nt = (int)c.taps.size();
        for (int i = 0; i < count; i++) {
            std::complex<float> v(data[i].re, data[i].im);
            v *= c.rot;
            c.rot *= c.step;
            c.hist[c.pos] = v;
            c.pos = (c.pos + 1) % nt;
            if (++c.cnt >= c.D) {
                c.cnt = 0;
                std::complex<float> acc(0, 0);
                for (int k = 0; k < nt; k++) { acc += c.hist[(c.pos + k) % nt] * c.taps[k]; }
                _this->cap.push_back(acc);
                if ((int)_this->cap.size() >= _this->capWant) {
                    _this->capReady = true;
                    break;
                }
            }
        }
        c.rot /= std::abs(c.rot);  // keep the oscillator on the unit circle
    }

    // start a capture of the signal at f with occupied bandwidth width
    void armCapture(double f, double width) {
        const double fsIn = sigpath::iqFrontEnd.getEffectiveSamplerate();
        if (fsIn <= 0) { return; }
        const double target = std::max(2.5 * width, 25000.0);
        const int D = std::max(1, (int)(fsIn / target));
        const double fsOut = fsIn / D;
        const double cut = std::min(0.45 * fsOut, width * 0.75) / fsIn;  // normalised to fsIn
        const int nt = std::min(8 * D + 1, 401) | 1;
        std::vector<float> taps(nt);
        double sum = 0;
        for (int k = 0; k < nt; k++) {
            const double m = k - (nt - 1) / 2.0;
            const double sinc = m == 0 ? 2 * cut : sin(2 * M_PI * cut * m) / (M_PI * m);
            const double win = 0.42 - 0.5 * cos(2 * M_PI * k / (nt - 1)) + 0.08 * cos(4 * M_PI * k / (nt - 1));
            taps[k] = (float)(sinc * win);
            sum += taps[k];
        }
        for (auto& t : taps) { t = (float)(t / sum); }
        const double offset = f - gui::waterfall.getCenterFrequency();

        std::lock_guard<std::mutex> lck(capMtx);
        chan.taps = taps;
        chan.hist.assign(nt, std::complex<float>(0, 0));
        chan.pos = 0;
        chan.cnt = 0;
        chan.D = D;
        chan.rot = std::complex<float>(1, 0);
        chan.step = std::polar(1.0f, (float)(-2 * M_PI * offset / fsIn));
        cap.clear();
        capWant = std::clamp<int>((int)(fsOut * 0.3), 8192, 131072);
        capFs = fsOut;
        capFreq = f;
        capWidth = width;
        capReady = false;
        capArmed = true;
    }

    // called by the worker: keep a capture going for the current signal, analyse it
    void digitalStep(const signal_analyzer::Result& r, double f) {
        auto now = std::chrono::steady_clock::now();
        if (!r.signal || r.snr < MIN_SNR_DIGITAL || r.width < 500) {
            std::lock_guard<std::mutex> lck(mtx);
            dig = digital_analyzer::Result();
            capArmed = false;
            return;
        }
        bool ready, armed;
        double cf_, cw;
        {
            std::lock_guard<std::mutex> lck(capMtx);
            ready = capReady;
            armed = capArmed;
            cf_ = capFreq;
            cw = capWidth;
        }
        const bool moved = fabs(cf_ - f) > std::max(1000.0, 0.15 * r.width) || fabs(cw - r.width) > std::max(2000.0, 0.3 * r.width);
        if (!armed || moved) {
            if (moved) {
                std::lock_guard<std::mutex> lck(mtx);
                dig = digital_analyzer::Result();
            }
            armCapture(f, r.width);
            return;
        }
        if (!ready || now - lastDigital < std::chrono::milliseconds(700)) { return; }
        std::vector<std::complex<float>> x;
        double fs;
        {
            std::lock_guard<std::mutex> lck(capMtx);
            x.swap(cap);
            fs = capFs;
        }
        digital_analyzer::Result d = digital_analyzer::analyze(x, fs, r.width, f);
        lastDigital = now;
        {
            std::lock_guard<std::mutex> lck(mtx);
            dig = d;
        }
        dumpCapture(x, fs, r, d, f);
        armCapture(f, r.width);
    }

    // with SDRPP_SIGANA_DUMP=<folder> the last capture per frequency is written there
    // (cf32 samples + a text file), to look at a signal outside the app
    void dumpCapture(const std::vector<std::complex<float>>& x, double fs, const signal_analyzer::Result& r, const digital_analyzer::Result& d, double f) {
        const char* dir = getenv("SDRPP_SIGANA_DUMP");
        if (!dir || !*dir) { return; }
        char base[512];
        snprintf(base, sizeof(base), "%s/sigana_%.0f", dir, std::round(f / 1000.0) * 1000.0);
        std::ofstream bin(std::string(base) + ".cf32", std::ios::binary);
        bin.write((const char*)x.data(), x.size() * sizeof(std::complex<float>));
        std::ofstream txt(std::string(base) + ".txt");
        txt << "freq " << (long long)f << "\nfs " << fs << "\nwidth " << r.width << "\nsnr " << r.snr << "\nfft " << r.text
            << "\nmodulation " << d.modulation << "\nrate " << d.symbolRate << "\nsystems " << d.systems << "\ndetails " << d.details << "\n";
    }

    void worker() {
        while (run) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            iqFs = sigpath::iqFrontEnd.getEffectiveSamplerate();
            std::string vfo;
            if (!enabled || !gui::mainWindow.isPlaying() || !radioVfo(vfo)) { continue; }
            const double f = vfoFreq();

            // full-resolution FFT; no other waterfall lock may be held here
            if (gui::waterfall.copyRawFFT(rawBuf)) {
                const double bw = gui::waterfall.getBandwidth();
                const double start = gui::waterfall.getCenterFrequency() - bw / 2.0;
                signal_analyzer::Result r = signal_analyzer::analyze(rawBuf, start, bw, f);
                {
                    std::lock_guard<std::mutex> lck(mtx);
                    sig = r;
                    sigFreq = f;
                }
                // the signal sits somewhere around the tuned frequency: centre the
                // capture on the middle of its occupied band
                digitalStep(r, r.signal ? r.center : f);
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

    static std::string findRtl433() {
        for (const char* p : { "/opt/homebrew/bin/rtl_433", "/usr/local/bin/rtl_433", "/usr/bin/rtl_433" }) {
            if (std::filesystem::exists(p)) { return p; }
        }
        return "";
    }

    void loadConfig() {
        config.acquire();
        if (config.conf.contains(name)) {
            auto& c = config.conf[name];
            if (c.contains("captureOn")) { burst.settings.on = (bool)c["captureOn"]; }
            if (c.contains("captureTrigger")) { burst.settings.trigger = (float)c["captureTrigger"]; }
            if (c.contains("captureMerge")) { burst.settings.mergeHz = (float)c["captureMerge"]; }
            if (c.contains("captureWindow")) { showCaptures = c["captureWindow"]; }
            if (c.contains("captureRtl433")) { burst.settings.useRtl433 = (bool)c["captureRtl433"]; }
            if (c.contains("captureDecoders") && c["captureDecoders"].is_object()) {
                std::map<std::string, proto_decoder::Decoder> d;
                for (auto& [k, v] : c["captureDecoders"].items()) { d[k] = proto_decoder::fromJson(k, v); }
                burst.setDecoders(d);
            }
            if (c.contains("captureIgnore")) {
                for (auto& f : c["captureIgnore"]) { ignoreList.push_back(f); }
            }
        }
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
        config.conf[name]["captureOn"] = (bool)burst.settings.on;
        config.conf[name]["captureTrigger"] = (float)burst.settings.trigger;
        config.conf[name]["captureMerge"] = (float)burst.settings.mergeHz;
        config.conf[name]["captureWindow"] = showCaptures;
        config.conf[name]["captureRtl433"] = (bool)burst.settings.useRtl433;
        config.conf[name]["captureIgnore"] = ignoreList;
        json jd = json::object();
        for (auto& [k, v] : burst.decoders()) { jd[k] = proto_decoder::toJson(v); }
        config.conf[name]["captureDecoders"] = jd;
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

    // digital analysis
    struct Chan {
        std::vector<float> taps;
        std::vector<std::complex<float>> hist;
        int pos = 0, cnt = 0, D = 1;
        std::complex<float> rot{ 1, 0 }, step{ 1, 0 };
    };
    dsp::stream<dsp::complex_t> iqStream;
    dsp::sink::Handler<dsp::complex_t> iqSink;
    std::mutex capMtx;
    Chan chan;
    std::vector<std::complex<float>> cap;
    int capWant = 0;
    double capFs = 0, capFreq = 0, capWidth = 0;
    bool capArmed = false, capReady = false;
    digital_analyzer::Result dig;
    std::chrono::steady_clock::time_point lastDigital;

    // burst recorder
    burst_capture::Engine burst;
    std::atomic<double> iqFs{ 0 };
    bool showCaptures = false;
    int selCapture = 0;
    char decName[32] = "";
    std::string editName;            // own decoder whose fields are being edited
    proto_decoder::Decoder editDec;  // working copy of it
    int listenMode = 0;   // NFM, AM, WFM
    int listenSpeed = 0;  // 1x, 0.5x, 0.25x
    std::atomic<bool> playing{ false };
    std::atomic<pid_t> playPid{ 0 };
    std::vector<double> ignoreList;
    EventHandler<ImGui::WaterFall::FFTRedrawArgs> wfHandler;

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
