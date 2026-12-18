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
#include <set>
#include <gui/widgets/menu_icons.h>
#include <decoder_probe.h>
#include "identify.h"
#include "offline_decoders.h"
extern char** environ;

// capture view: coloured buttons with a small vector icon, laid out left to right and
// wrapped onto the next line when the panel is too narrow (no horizontal scrolling)
namespace capui {
    enum Icon { TUNE, SEARCH, HIDE, FOLDER, WEB, PLAY, STOP, TRASH, PLUS, REFRESH, COPY, RECORD, PAUSE };

    inline void drawIcon(ImDrawList* dl, int icon, ImVec2 c, float s, ImU32 col) {
        const float t = std::max(1.0f, s * 0.11f), h = s * 0.5f;
        auto P = [&](float x, float y) { return ImVec2(c.x + x * h, c.y + y * h); };
        switch (icon) {
        case TUNE:
            dl->AddCircle(c, h * 0.62f, col, 20, t);
            dl->AddLine(P(-1, 0), P(-0.3f, 0), col, t);
            dl->AddLine(P(0.3f, 0), P(1, 0), col, t);
            dl->AddLine(P(0, -1), P(0, -0.3f), col, t);
            dl->AddLine(P(0, 0.3f), P(0, 1), col, t);
            break;
        case SEARCH:
            dl->AddCircle(P(-0.2f, -0.2f), h * 0.55f, col, 20, t);
            dl->AddLine(P(0.2f, 0.2f), P(0.9f, 0.9f), col, t * 1.4f);
            break;
        case HIDE:
            dl->PathArcTo(P(0, 0.75f), h * 1.25f, -2.25f, -0.89f);
            dl->PathStroke(col, 0, t);
            dl->PathArcTo(P(0, -0.75f), h * 1.25f, 0.89f, 2.25f);
            dl->PathStroke(col, 0, t);
            dl->AddCircleFilled(c, h * 0.25f, col);
            dl->AddLine(P(-0.85f, 0.85f), P(0.85f, -0.85f), col, t);
            break;
        case FOLDER: {
            ImVec2 pts[] = { P(-0.9f, -0.6f), P(-0.3f, -0.6f), P(-0.1f, -0.35f), P(0.9f, -0.35f), P(0.9f, 0.7f), P(-0.9f, 0.7f) };
            dl->AddPolyline(pts, 6, col, ImDrawFlags_Closed, t);
            break;
        }
        case WEB:
            dl->AddCircle(c, h * 0.85f, col, 20, t);
            dl->AddLine(P(-0.85f, 0), P(0.85f, 0), col, t);
            dl->AddBezierCubic(P(0, -0.85f), P(0.5f, -0.4f), P(0.5f, 0.4f), P(0, 0.85f), col, t);
            dl->AddBezierCubic(P(0, -0.85f), P(-0.5f, -0.4f), P(-0.5f, 0.4f), P(0, 0.85f), col, t);
            break;
        case PLAY:
            dl->AddTriangleFilled(P(-0.55f, -0.75f), P(0.75f, 0), P(-0.55f, 0.75f), col);
            break;
        case STOP:
            dl->AddRectFilled(P(-0.6f, -0.6f), P(0.6f, 0.6f), col, h * 0.1f);
            break;
        case TRASH:
            dl->AddLine(P(-0.85f, -0.55f), P(0.85f, -0.55f), col, t);
            dl->AddLine(P(-0.25f, -0.8f), P(0.25f, -0.8f), col, t);
            {
                ImVec2 pts[] = { P(-0.6f, -0.55f), P(-0.45f, 0.85f), P(0.45f, 0.85f), P(0.6f, -0.55f) };
                dl->AddPolyline(pts, 4, col, 0, t);
            }
            dl->AddLine(P(0, -0.3f), P(0, 0.6f), col, t);
            break;
        case PLUS:
            dl->AddLine(P(-0.75f, 0), P(0.75f, 0), col, t * 1.3f);
            dl->AddLine(P(0, -0.75f), P(0, 0.75f), col, t * 1.3f);
            break;
        case REFRESH:
            dl->PathArcTo(c, h * 0.7f, -1.2f, 4.0f);
            dl->PathStroke(col, 0, t);
            dl->AddTriangleFilled(P(0.05f, -1.0f), P(0.6f, -0.65f), P(0.05f, -0.3f), col);
            break;
        case COPY:
            dl->AddRect(P(-0.8f, -0.8f), P(0.3f, 0.4f), col, 0, 0, t);
            dl->AddRect(P(-0.3f, -0.3f), P(0.8f, 0.9f), col, 0, 0, t);
            break;
        case RECORD:
            dl->AddCircleFilled(c, h * 0.62f, col, 20);
            break;
        case PAUSE:
            dl->AddRectFilled(P(-0.6f, -0.7f), P(-0.15f, 0.7f), col, h * 0.08f);
            dl->AddRectFilled(P(0.15f, -0.7f), P(0.6f, 0.7f), col, h * 0.08f);
            break;
        }
    }

    // left-to-right placement that starts a new line instead of running past the edge
    struct Flow {
        float right;
        bool first = true;
        Flow() { right = ImGui::GetCursorScreenPos().x + ImGui::GetContentRegionAvail().x; }
        void place(float w) {
            if (!first) {
                ImGui::SameLine();
                if (ImGui::GetCursorScreenPos().x + w > right) { ImGui::NewLine(); }
            }
            first = false;
        }
    };

    inline ImVec4 shade(ImVec4 c, float k) { return ImVec4(c.x * k, c.y * k, c.z * k, c.w); }

    // id: ImGui id ("##..."), label: text after the icon (may be empty)
    inline bool button(Flow& f, const char* id, const char* label, int icon, ImVec4 col) {
        const ImGuiStyle& st = ImGui::GetStyle();
        const float s = ImGui::GetTextLineHeight();
        const float tw = (label && *label) ? ImGui::CalcTextSize(label).x : 0;
        const float w = st.FramePadding.x * 2 + s + (tw > 0 ? st.ItemInnerSpacing.x + tw : 0);
        const float hgt = ImGui::GetFrameHeight();
        f.place(w);
        ImGui::PushStyleColor(ImGuiCol_Button, shade(col, 0.75f));
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, col);
        ImGui::PushStyleColor(ImGuiCol_ButtonActive, shade(col, 1.2f));
        const bool r = ImGui::Button(id, ImVec2(w, hgt));
        ImGui::PopStyleColor(3);
        const ImVec2 mn = ImGui::GetItemRectMin();
        ImDrawList* dl = ImGui::GetWindowDrawList();
        const ImU32 fg = ImGui::GetColorU32(ImGuiCol_Text);  // dimmed by BeginDisabled via the style alpha
        drawIcon(dl, icon, ImVec2(mn.x + st.FramePadding.x + s * 0.5f, mn.y + hgt * 0.5f), s * 0.9f, fg);
        if (tw > 0) { dl->AddText(ImVec2(mn.x + st.FramePadding.x + s + st.ItemInnerSpacing.x, mn.y + st.FramePadding.y), fg, label); }
        return r;
    }

    const ImVec4 BLUE(0.22f, 0.45f, 0.78f, 1), PURPLE(0.50f, 0.36f, 0.80f, 1), GREY(0.38f, 0.40f, 0.44f, 1), TEAL(0.18f, 0.52f, 0.55f, 1),
        GREEN(0.20f, 0.58f, 0.32f, 1), ORANGE(0.82f, 0.48f, 0.16f, 1), RED(0.72f, 0.22f, 0.22f, 1);
}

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
        gui::menu.registerEntry(name, menuHandler, this, this); // this: enable checkbox on the header
        gui::menu.setEntryIcon(name, menuicons::CHART, ImVec4(0.93f, 0.53f, 0.13f, 1.0f));
        core::modComManager.registerInterface("signal_analysis", name, moduleInterfaceHandler, this);
        // burst recorder
        burst.dir = core::args["root"].s() + "/captures";
        std::error_code ec;
        std::filesystem::create_directories(burst.dir, ec);
        burst.rtl433 = findRtl433();
        burst.centerFreq = []() { return gui::waterfall.getCenterFrequency(); };
        burst.setIgnore(ignoreList);
        burst.offline = offline_decoders::all();
        burst.offlineAllowed = [this](const std::string& id) { return decoderAllowed("offline:" + id); };
        burst.start();
        wfHandler.ctx = this;
        wfHandler.handler = drawCaptures;
        gui::waterfall.onFFTRedraw.bindHandler(&wfHandler);
        ovHandler.ctx = this;
        ovHandler.handler = drawOverlay;
        gui::waterfall.onWaterfallOverlay.bindHandler(&ovHandler);
        inHandler.ctx = this;
        inHandler.handler = overlayInput;
        gui::waterfall.onInputProcess.bindHandler(&inHandler);

        // docked side panels: captures and identify
        const std::string sfx = name == "Signal Analysis" ? "" : " (" + name + ")";
        capPanelId = "sigana_captures_" + name;
        idPanelId = "sigana_identify_" + name;
        gui::sidePanel.registerPanel(capPanelId, "Captures" + sfx, drawCapturesPanel, this, onCapturesPanelClosed);
        gui::sidePanel.registerPanel(idPanelId, "Identify" + sfx, drawIdentifyPanel, this, onIdentifyPanelClosed);
        if (showCaptures) { gui::sidePanel.open(capPanelId); }
        backend.mod = this;

        // wideband IQ for the digital analysis
        iqSink.init(&iqStream, iqHandler, this);
        iqSink.start();
        sigpath::iqFrontEnd.bindIQStream(&iqStream);
        iqBound = true;

        run = true;
        workerThread = std::thread(&SignalAnalysisModule::worker, this);
    }

    ~SignalAnalysisModule() {
        run = false;
        if (workerThread.joinable()) { workerThread.join(); }
        if (iqBound) { sigpath::iqFrontEnd.unbindIQStream(&iqStream); }
        iqSink.stop();
        if (idEngine.busy()) { idEngine.abortAll(backend); }
        gui::waterfall.onFFTRedraw.unbindHandler(&wfHandler);
        gui::waterfall.onWaterfallOverlay.unbindHandler(&ovHandler);
        gui::waterfall.onInputProcess.unbindHandler(&inHandler);
        gui::sidePanel.removePanel(capPanelId);
        gui::sidePanel.removePanel(idPanelId);
        stopPlayback();
        burst.stop();
        core::modComManager.unregisterInterface(name);
        gui::menu.removeEntry(name);
        gui::menu.clearEntryIcon(name);
    }

    void postInit() {}
    // disabled: no wideband IQ (burst recorder, digital analysis), no analysis, no markers
    void enable() {
        if (enabled) { return; }
        if (!iqBound) { sigpath::iqFrontEnd.bindIQStream(&iqStream); iqBound = true; }
        enabled = true;
        if (showCaptures) { gui::sidePanel.open(capPanelId); }
    }
    void disable() {
        if (!enabled) { return; }
        enabled = false;
        idEngine.abortAll(backend);
        gui::sidePanel.close(capPanelId);  // showCaptures stays: reopens on enable
        gui::sidePanel.close(idPanelId);
        if (iqBound) { sigpath::iqFrontEnd.unbindIQStream(&iqStream); iqBound = false; }
        {
            std::lock_guard<std::mutex> lck(mtx);
            sig = signal_analyzer::Result();
        }
    }
    bool isEnabled() { return enabled; }

private:
    static void menuHandler(void* ctx) {
        SignalAnalysisModule* _this = (SignalAnalysisModule*)ctx;
        float menuWidth = ImGui::GetContentRegionAvail().x;
        _this->idStep();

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
            if (d.bursty) { k += snprintf(b + k, sizeof(b) - k, ", bursts"); }
            snprintf(b + k, sizeof(b) - k, ", %.0f%% sure", d.confidence * 100);
            sub = b;
        }
        else if (d.valid && !d.modulation.empty()) {
            // analog voice (FM / AM)
            answer = std::string("Analog ") + (r.mode >= 0 ? std::string(MODE_NAMES[r.mode]) : d.modulation.substr(0, 2));
            sub = r.text;
        }
        else if (d.valid) {
            // no pattern fits well enough: say so instead of guessing
            answer = "Unknown";
            sub = r.text + (r.text.empty() ? "" : "; ") + "no known digital pattern";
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

        // classifier details: constellation / FSK levels, carrier offset, SNR, EVM
        if (d.valid && ImGui::CollapsingHeader(("Signal details##sigana_det_" + _this->name).c_str())) { drawClassDetails(d, menuWidth); }
        if (ImGui::Button(("Identify this signal##sigana_idvfo_" + _this->name).c_str(), ImVec2(menuWidth, 0))) {
            _this->startIdentify("VFO", r.signal ? r.center : f, r.signal ? r.width : 12500, -1, d.valid ? &d : nullptr);
        }
        SmGui::Hint("Tries every loaded decoder that can report its sync state, best fitting first, until one of them locks on this signal.\n"
                    "Probiert alle geladenen Decoder, die ihren Sync-Zustand melden können, die passendsten zuerst, bis einer auf diesem Signal einrastet.");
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
            if (on && !showCaptures) { setCapturesOpen(true); }
            saveConfig();
        }
        {
            // big button that opens / closes the captures window, with the count
            const int n = burst.count();
            std::string lbl = std::string(showCaptures ? "Close captures" : "Open captures") + (n ? " (" + std::to_string(n) + ")" : "") + "###sigana_cap_btn_" + name;
            ImGui::PushStyleColor(ImGuiCol_Button, showCaptures ? ImVec4(0.25f, 0.45f, 0.7f, 1) : ImVec4(0.2f, 0.55f, 0.3f, 1));
            ImGui::PushStyleColor(ImGuiCol_ButtonHovered, showCaptures ? ImVec4(0.3f, 0.52f, 0.8f, 1) : ImVec4(0.25f, 0.65f, 0.35f, 1));
            if (ImGui::Button(lbl.c_str(), ImVec2(ImGui::GetContentRegionAvail().x, ImGui::GetFrameHeight() * 1.6f))) { setCapturesOpen(!showCaptures); }
            ImGui::PopStyleColor(2);
        }
        {
            const bool idOpen = gui::sidePanel.isOpen(idPanelId);
            std::string lbl = std::string(idOpen ? "Close identify" : "Open identify") + (idEngine.busy() ? " (running)" : "") + "###sigana_id_btn_" + name;
            if (ImGui::Button(lbl.c_str(), ImVec2(ImGui::GetContentRegionAvail().x, 0))) {
                if (idOpen) { gui::sidePanel.close(idPanelId); }
                else { gui::sidePanel.open(idPanelId); }
            }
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
        if (!_this->enabled) { return; }
        _this->updateVfoSnapshot();
        _this->drawMarks(args);
    }

    // GUI thread only: the selected VFO, the VFO list and the radio module are changed
    // here (scanner, auto tune, user), so the worker thread must never read them itself.
    // It gets this copy, taken once per frame.
    void updateVfoSnapshot() {
        std::string v;
        const bool radio = radioVfo(v);
        const double f = vfoFreq();
        {
            std::lock_guard<std::mutex> lck(snapMtx);
            snapVfo = v;
            snapRadio = radio;
            snapFreq = f;
            snapTime = ImGui::WaterFall::nowSec();
        }
        applyRememberedMode(v, radio, f);
    }

    // landed somewhere else: remembered demodulator on, or the previous one back (GUI thread)
    void applyRememberedMode(const std::string& vfo, bool radio, double f) {
        if (!radio || !gui::mainWindow.isPlaying()) { return; }
        if (fabs(f - lastFreq) <= 1.0) { return; }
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

    void setCapturesOpen(bool open) {
        showCaptures = open;
        if (open) { gui::sidePanel.open(capPanelId); }
        else { gui::sidePanel.close(capPanelId); }
        saveConfig();
    }

    static void drawCapturesPanel(void* ctx) {
        SignalAnalysisModule* _this = (SignalAnalysisModule*)ctx;
        if (!_this->enabled) {
            ImGui::TextDisabled("Signal analysis is disabled.");
            return;
        }
        _this->idStep();
        _this->drawCaptureWindow();
    }
    static void onCapturesPanelClosed(void* ctx) {
        SignalAnalysisModule* _this = (SignalAnalysisModule*)ctx;
        _this->showCaptures = false;
        _this->saveConfig();
    }

    // body of the docked "Captures" panel (the side panel owns the window)
    void drawCaptureWindow() {
        // status line: state dot, what it is doing, counters (wraps when narrow)
        {
            const bool rec = burst.settings.on && gui::mainWindow.isPlaying();
            const float r = ImGui::GetTextLineHeight() * 0.3f;
            const ImVec2 p = ImGui::GetCursorScreenPos();
            ImGui::GetWindowDrawList()->AddCircleFilled(ImVec2(p.x + r, p.y + ImGui::GetTextLineHeight() * 0.5f), r,
                rec ? IM_COL32(230, 60, 60, 255) : IM_COL32(120, 120, 120, 255), 16);
            ImGui::Dummy(ImVec2(r * 2, ImGui::GetTextLineHeight()));
            ImGui::SameLine();
            ImGui::TextUnformatted(!burst.settings.on ? "Stopped" : (gui::mainWindow.isPlaying() ? "Recording" : "Waiting for the source"));
            ImGui::SameLine();
            ImGui::PushTextWrapPos(0);
            ImGui::TextDisabled("%d captures, %d on air, %d in work%s", burst.count(), burst.active(), burst.pending(), pauseList ? ", list held" : "");
            ImGui::PopTextWrapPos();
        }

        // toolbar: one row of coloured icon buttons, wrapping when narrow
        {
            capui::Flow fl;
            const bool on = burst.settings.on;
            if (capui::button(fl, "##sigana_cap_rec", on ? "Stop" : "Record", on ? capui::STOP : capui::RECORD, on ? capui::GREY : capui::RED)) {
                burst.settings.on = !on;
                saveConfig();
            }
            if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Records every signal in the band.\nNimmt jedes Signal im Band auf."); }
            if (capui::button(fl, "##sigana_cap_pause", pauseList ? "Resume list" : "Hold list", pauseList ? capui::PLAY : capui::PAUSE, pauseList ? capui::ORANGE : capui::BLUE)) { pauseList = !pauseList; }
            if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Keeps the list as it is; new captures wait above it. Recording goes on.\nHält die Liste an; neue Aufnahmen warten darüber. Aufgenommen wird weiter."); }
            if (capui::button(fl, "##sigana_cap_clear", "Clear", capui::TRASH, capui::RED)) {
                burst.clear();
                selCapture = 0;
                shownIds.clear();
            }
            if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Deletes all captures and their files.\nLöscht alle Aufnahmen und ihre Dateien."); }
            if (!ignoreList.empty()) {
                const std::string lbl = std::to_string(ignoreList.size()) + " ignored";
                if (capui::button(fl, "##sigana_cap_ign", lbl.c_str(), capui::HIDE, capui::GREY)) {
                    ignoreList.clear();
                    burst.setIgnore(ignoreList);
                    saveConfig();
                }
                if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Frequencies you chose to ignore. Click to record them again.\nFrequenzen, die du ignorierst. Klick nimmt sie wieder auf."); }
            }
        }
        if (burst.rtl433.empty()) {
            ImGui::PushTextWrapPos(0);
            ImGui::TextColored(ImVec4(1, 0.6f, 0.3f, 1), "rtl_433 not found, so no device decoding. Install it: brew install rtl_433");
            ImGui::PopTextWrapPos();
        }

        // settings, folded away: full-width sliders with the name inside
        if (ImGui::CollapsingHeader("Settings##sigana_cap_settings")) {
            float trig = burst.settings.trigger;
            ImGui::SetNextItemWidth(-FLT_MIN);
            if (ImGui::SliderFloat("##sigana_cap_trig", &trig, 6.0f, 40.0f, "Trigger %.0f dB")) {
                burst.settings.trigger = trig;
                saveConfig();
            }
            if (ImGui::IsItemHovered()) { ImGui::SetTooltip("How far above the noise of its frequency a signal must rise to be recorded.\nWie weit ein Signal über das Rauschen seiner Frequenz steigen muss, um aufgenommen zu werden."); }
            float merge = burst.settings.mergeHz / 1000.0f;
            ImGui::SetNextItemWidth(-FLT_MIN);
            if (ImGui::SliderFloat("##sigana_cap_merge", &merge, 0.0f, 100.0f, "Merge %.0f kHz")) {
                burst.settings.mergeHz = merge * 1000.0f;
                saveConfig();
            }
            if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Parts closer than this are one signal (FSK tones, keying splatter). Lower it for narrow channels side by side.\nTeile, die näher beieinander liegen, gelten als ein Signal (FSK-Töne, Tastspritzer). Für enge Nachbarkanäle verkleinern."); }
            if (!burst.rtl433.empty()) {
                ImGui::PushTextWrapPos(0);
                ImGui::TextDisabled("Every capture, on every band, is decoded with rtl_433 (250+ devices, your own decoders, pulse analysis of unknown signals).");
                ImGui::PopTextWrapPos();
            }
        }
        {
            auto decs = burst.decoders();
            if (!decs.empty() && ImGui::CollapsingHeader(("Own decoders (" + std::to_string(decs.size()) + ")###sigana_cap_decs").c_str())) {
                std::string del;
                for (auto& [k, v] : decs) {
                    {
                        capui::Flow dfl;
                        if (capui::button(dfl, ("##sigana_dec_del_" + k).c_str(), "", capui::TRASH, capui::RED)) { del = k; }
                        if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Deletes this decoder.\nLöscht diesen Decoder."); }
                    }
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

        // signals on air now: sorted by frequency; the rows hold still while the
        // mouse is over the list
        if (burst.settings.on) {
            if (!airHovered) {
                airShown = burst.onAir();
                std::sort(airShown.begin(), airShown.end(), [](const burst_capture::Engine::OnAir& a, const burst_capture::Engine::OnAir& b) { return a.freq < b.freq; });
            }
            airHovered = false;
            if (ImGui::CollapsingHeader(("On air now (" + std::to_string(airShown.size()) + ")###sigana_cap_air").c_str(), ImGuiTreeNodeFlags_DefaultOpen)) {
                if (airShown.empty()) { ImGui::TextDisabled("Nothing above the trigger right now."); }
                else {
                    const float rowH = ImGui::GetTextLineHeightWithSpacing();
                    const float h = rowH * (std::min<size_t>(airShown.size(), 6) + 0.3f);
                    if (ImGui::BeginTable("##sigana_air_table", 3, ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingFixedFit, ImVec2(0, h))) {
                        ImGui::TableSetupColumn("MHz", ImGuiTableColumnFlags_WidthStretch);
                        ImGui::TableSetupColumn("kHz", ImGuiTableColumnFlags_WidthFixed, 60);
                        ImGui::TableSetupColumn("dB", ImGuiTableColumnFlags_WidthFixed, 40);
                        for (auto& o : airShown) {
                            ImGui::PushID((int)std::llround(o.freq / 100.0));
                            ImGui::TableNextRow();
                            ImGui::TableSetColumnIndex(0);
                            char lbl[48];
                            snprintf(lbl, sizeof(lbl), "%.4f", o.freq / 1e6);
                            const bool isSel = selAir > 0 && fabs(selAir - o.freq) < std::max(1000.0, o.width * 0.3);
                            if (ImGui::Selectable(lbl, isSel, ImGuiSelectableFlags_SpanAllColumns | ImGuiSelectableFlags_AllowItemOverlap | ImGuiSelectableFlags_AllowDoubleClick)) {
                                selAir = o.freq;
                                if (ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left) && !gui::waterfall.selectedVFO.empty()) { tuner::normalTuning(gui::waterfall.selectedVFO, o.freq); }
                            }
                            if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Click: select, double click: tune the VFO, right click: more"); }
                            if (ImGui::BeginPopupContextItem("##air_ctx")) {
                                if (ImGui::MenuItem("Tune VFO here") && !gui::waterfall.selectedVFO.empty()) { tuner::normalTuning(gui::waterfall.selectedVFO, o.freq); }
                                if (ImGui::MenuItem("Capture the last 2 s")) { burst.captureNow(o.freq, o.width, 2.0); }
                                if (ImGui::MenuItem("Identify")) { identifyOnAir(o.freq, o.width); }
                                if (ImGui::MenuItem("Copy frequency")) { ImGui::SetClipboardText(std::to_string((long long)std::llround(o.freq)).c_str()); }
                                ImGui::EndPopup();
                            }
                            ImGui::TableSetColumnIndex(1);
                            ImGui::Text("%.1f", o.width / 1000);
                            ImGui::TableSetColumnIndex(2);
                            ImGui::Text("+%.0f", o.level);
                            ImGui::PopID();
                        }
                        ImGui::EndTable();
                    }
                    airHovered = ImGui::IsMouseHoveringRect(ImGui::GetItemRectMin(), ImGui::GetItemRectMax(), false) || ImGui::IsPopupOpen("##air_ctx", ImGuiPopupFlags_AnyPopupId);
                }
            }
        }

        // list, newest first. Rows are keyed by the capture id; while the mouse is
        // over the list, it is scrolled away from the top or paused, the rows shown
        // stay as they are and new captures wait behind a "N new" bar.
        burst_capture::Capture sel;
        bool haveSel = false;
        int delId = 0;
        {
            std::vector<int> ids;
            burst.withList([&](std::deque<burst_capture::Capture>& list) {
                for (auto& c : list) { ids.push_back(c.id); }
            });
            const bool frozen = pauseList || listHovered || listScroll > 1.0f;
            std::set<int> have(ids.begin(), ids.end());
            if (!frozen || shownIds.empty()) { shownIds = ids; }
            else {
                // deleted ones go, new ones wait
                shownIds.erase(std::remove_if(shownIds.begin(), shownIds.end(), [&](int id) { return !have.count(id); }), shownIds.end());
            }
            std::set<int> shown(shownIds.begin(), shownIds.end());
            int newer = 0;
            for (int id : ids) { newer += !shown.count(id); }
            if (newer > 0) {
                const std::string lbl = std::to_string(newer) + " new - click to show###sigana_cap_new";
                ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.2f, 0.45f, 0.75f, 1));
                if (ImGui::Button(lbl.c_str(), ImVec2(-1, 0))) {
                    shownIds = ids;
                    pauseList = false;
                    listScrollTop = true;
                }
                ImGui::PopStyleColor();
            }
            else {
                // same height as the button, so the list doesn't move when it appears
                ImGui::AlignTextToFramePadding();
                ImGui::TextDisabled(frozen ? "List held while you work with it" : "Newest first");
            }
        }
        const float listH = std::max(140.0f, ImGui::GetContentRegionAvail().y * 0.42f);
        if (ImGui::BeginTable("##sigana_cap_table", 6, ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_Resizable, ImVec2(0, listH))) {
            ImGui::TableSetupScrollFreeze(0, 1);
            ImGui::TableSetupColumn("Time", ImGuiTableColumnFlags_WidthFixed, 84);
            ImGui::TableSetupColumn("MHz", ImGuiTableColumnFlags_WidthFixed, 66);
            ImGui::TableSetupColumn("ms", ImGuiTableColumnFlags_WidthFixed, 38);
            ImGui::TableSetupColumn("kHz", ImGuiTableColumnFlags_WidthFixed, 38);
            ImGui::TableSetupColumn("dB", ImGuiTableColumnFlags_WidthFixed, 26);
            ImGui::TableSetupColumn("What", ImGuiTableColumnFlags_WidthStretch);
            ImGui::TableHeadersRow();
            if (listScrollTop) {
                ImGui::SetScrollY(0);
                listScrollTop = false;
            }
            burst.withList([&](std::deque<burst_capture::Capture>& list) {
                std::map<int, const burst_capture::Capture*> byId;
                for (auto& c : list) { byId[c.id] = &c; }
                if (selCapture) {
                    auto it = byId.find(selCapture);
                    if (it != byId.end()) {
                        sel = *it->second;
                        haveSel = true;
                    }
                }
                ImGuiListClipper clip;
                clip.Begin((int)shownIds.size());
                while (clip.Step()) {
                    for (int row = clip.DisplayStart; row < clip.DisplayEnd; row++) {
                        auto it = byId.find(shownIds[row]);
                        ImGui::TableNextRow();
                        if (it == byId.end()) { continue; }
                        const burst_capture::Capture& c = *it->second;
                        ImGui::PushID(c.id);
                        ImGui::TableSetColumnIndex(0);
                        const bool isSel = c.id == selCapture;
                        if (ImGui::Selectable(c.time.c_str(), isSel, ImGuiSelectableFlags_SpanAllColumns | ImGuiSelectableFlags_AllowItemOverlap | ImGuiSelectableFlags_AllowDoubleClick)) {
                            selCapture = c.id;
                            if (ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left) && !gui::waterfall.selectedVFO.empty()) { tuner::normalTuning(gui::waterfall.selectedVFO, c.freq); }
                        }
                        if (ImGui::BeginPopupContextItem("##cap_ctx")) {
                            selCapture = c.id;
                            if (ImGui::MenuItem("Tune VFO here") && !gui::waterfall.selectedVFO.empty()) { tuner::normalTuning(gui::waterfall.selectedVFO, c.freq); }
                            if (ImGui::MenuItem("Identify")) { startIdentify("capture #" + std::to_string(c.id), c.freq, c.width, c.id, c.dig.valid ? &c.dig : nullptr); }
                            if (ImGui::MenuItem("Copy frequency")) { ImGui::SetClipboardText(std::to_string((long long)std::llround(c.freq)).c_str()); }
                            if (ImGui::MenuItem("Delete")) { delId = c.id; }
                            ImGui::EndPopup();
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
                        const std::string verdict = idVerdict(c.id);
                        ImGui::TextColored(col, "%s%s%s", c.continuous ? "[continuous] " : "", verdict.empty() ? "" : ("[" + verdict + "] ").c_str(), c.summary.c_str());
                        ImGui::PopID();
                    }
                }
            });
            listScroll = ImGui::GetScrollY();
            ImGui::EndTable();
        }
        listHovered = ImGui::IsMouseHoveringRect(ImGui::GetItemRectMin(), ImGui::GetItemRectMax(), false) || ImGui::IsPopupOpen("##cap_ctx", ImGuiPopupFlags_AnyPopupId);
        if (delId) {
            burst.erase(delId);
            if (selCapture == delId) {
                selCapture = 0;
                haveSel = false;
            }
        }

        // details of the selected capture
        if (haveSel) {
            ImGui::Separator();
            ImGui::PushTextWrapPos(0);
            ImGui::Text("#%d  %s  %.4f MHz  %.0f ms  %.1f kHz  %.0f dB%s", sel.id, sel.time.c_str(), sel.freq / 1e6, sel.duration * 1000, sel.width / 1000, sel.snr, sel.continuous ? "  (continuous, first seconds)" : "");
            ImGui::PopTextWrapPos();
            {
                capui::Flow fl;
                const bool noVfo = gui::waterfall.selectedVFO.empty();
                if (noVfo) { ImGui::BeginDisabled(); }
                if (capui::button(fl, "##sigana_cap_tune", "Tune here", capui::TUNE, capui::BLUE)) { tuner::normalTuning(gui::waterfall.selectedVFO, sel.freq); }
                if (noVfo) { ImGui::EndDisabled(); }
                if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) { ImGui::SetTooltip("Tunes the selected receiver to this signal.\nStellt den gewählten Empfänger auf dieses Signal."); }
                if (capui::button(fl, "##sigana_cap_ident", "Identify", capui::SEARCH, capui::PURPLE)) { startIdentify("capture #" + std::to_string(sel.id), sel.freq, sel.width, sel.id, sel.dig.valid ? &sel.dig : nullptr); }
                if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Tries every loaded decoder on this signal.\nProbiert jeden geladenen Decoder an diesem Signal."); }
                if (capui::button(fl, "##sigana_cap_ignore", "Ignore", capui::HIDE, capui::GREY)) {
                    ignoreList.push_back(sel.freq);
                    burst.setIgnore(ignoreList);
                    saveConfig();
                }
                if (ImGui::IsItemHovered()) { ImGui::SetTooltip("No more captures on this frequency.\nAuf dieser Frequenz nichts mehr aufnehmen."); }
                if (capui::button(fl, "##sigana_cap_file", "File", capui::FOLDER, capui::TEAL)) {
#ifdef __APPLE__
                    std::string cmd = "open -R \"" + sel.file + "\"";
#else
                    std::string cmd = "xdg-open \"" + burst.dir + "\"";
#endif
                    system(cmd.c_str());
                }
                if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Shows the IQ file: cf32, signal at 0 Hz, rate in the file name. Opens in Universal Radio Hacker, inspectrum, rtl_433 -r.\nZeigt die IQ-Datei: cf32, Signal bei 0 Hz, Rate im Dateinamen. Lässt sich in Universal Radio Hacker, inspectrum, rtl_433 -r öffnen."); }
                if (!sel.pdv.empty()) {
                    if (capui::button(fl, "##sigana_cap_pdv", "Pulse viewer", capui::WEB, capui::TEAL)) {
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
                if (capui::button(fl, "##sigana_cap_listen", playing ? "Stop" : "Listen", playing ? capui::STOP : capui::PLAY, playing ? capui::ORANGE : capui::GREEN)) {
                    if (playing) { stopPlayback(); }
                    else { listen(sel); }
                }
                const float cw = ImGui::CalcTextSize("0.25x").x + ImGui::GetFrameHeight() + ImGui::GetStyle().FramePadding.x * 2;
                fl.place(cw);
                ImGui::SetNextItemWidth(cw);
                ImGui::Combo("##sigana_cap_lmode", &listenMode, "NFM\0AM\0WFM\0");
                if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Demodulation for Listen.\nDemodulation zum Anhören."); }
                fl.place(cw);
                ImGui::SetNextItemWidth(cw);
                ImGui::Combo("##sigana_cap_lspeed", &listenSpeed, "1x\0" "0.5x\0" "0.25x\0");
                if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Slower playback makes data tones and their steps easier to hear (lower pitch).\nLangsamer abgespielt sind Datentöne und ihre Wechsel besser zu hören (tiefer)."); }
                if (capui::button(fl, "##sigana_cap_del", "Delete", capui::TRASH, capui::RED)) {
                    burst.erase(sel.id);
                    selCapture = 0;
                }
                if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Removes this capture and its file.\nEntfernt diesen Mitschnitt und seine Datei."); }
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
                    if (!sel.dig.verified.empty()) {
                        ImGui::PushTextWrapPos(0);
                        ImGui::TextColored(ImVec4(0.4f, 0.9f, 0.45f, 1), "Identified: %s", sel.dig.verified.c_str());
                        ImGui::PopTextWrapPos();
                    }
                    else if (!sel.dig.systems.empty()) {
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
                else if (!sel.dig.modulation.empty()) { ImGui::TextDisabled("Modulation: %s", sel.dig.modulation.c_str()); }
                else { ImGui::TextDisabled("Modulation: unknown (no pattern fits well enough)"); }
                if (ImGui::IsItemHovered()) { ImGui::SetTooltip("%s", sel.dig.details.c_str()); }
                if (!sel.offlineBy.empty()) { ImGui::TextColored(ImVec4(0.4f, 0.9f, 0.45f, 1), "Decoded by %s: %s", sel.offlineBy.c_str(), sel.offlineLabel.c_str()); }
                if (!sel.offlineTried.empty() && ImGui::CollapsingHeader("Offline decoders (all at once)##sigana_cap_off")) {
                    ImGui::PushTextWrapPos(0);
                    ImGui::TextDisabled("%s", sel.offlineTried.c_str());
                    ImGui::PopTextWrapPos();
                }
                if (ImGui::CollapsingHeader("Classifier details##sigana_cap_cls")) { drawClassDetails(sel.dig, ImGui::GetContentRegionAvail().x); }
            }
            if (!sel.pulses.empty()) {
                ImGui::PushTextWrapPos(0);
                ImGui::TextColored(sel.irregular ? ImVec4(1, 0.6f, 0.3f, 1) : ImVec4(0.8f, 0.8f, 0.8f, 1), "Pulses: %s", sel.pulses.c_str());
                ImGui::PopTextWrapPos();
                if (sel.irregular && ImGui::IsItemHovered()) {
                    ImGui::SetTooltip("The on/off times follow no pattern: interference (power supplies, LED drivers, motors) or broken pieces of packets. There is nothing to decode.\n"
                                      "Die Ein/Aus-Zeiten folgen keinem Muster: Störung (Netzteile, LED-Treiber, Motoren) oder Bruchstücke von Paketen. Da gibt es nichts zu dekodieren.");
                }
            }
            if (!sel.guess.empty()) {
                ImGui::PushTextWrapPos(0);
                ImGui::Text("rtl_433: %s", sel.guess.c_str());
                ImGui::PopTextWrapPos();
            }
            if (!sel.flex.empty() && !sel.irregular) {
                ImGui::Spacing();
                ImGui::TextUnformatted("Build a decoder from this signal:");
                capui::Flow dfl;
                const float iw = std::min(160.0f, ImGui::GetContentRegionAvail().x);
                dfl.place(iw);
                ImGui::SetNextItemWidth(iw);
                ImGui::InputTextWithHint("##sigana_dec_name", "name, e.g. Garage", decName, sizeof(decName));
                std::string nm;
                for (char ch : std::string(decName)) { if (isalnum((unsigned char)ch) || ch == '_' || ch == '-') { nm += ch; } }
                if (nm.empty()) { ImGui::BeginDisabled(); }
                if (capui::button(dfl, "##sigana_dec_make", "Create decoder", capui::PLUS, capui::GREEN)) {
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
                if (capui::button(dfl, "##sigana_dec_again", "Decode again", capui::REFRESH, capui::BLUE)) {
                    const int id = sel.id;
                    std::thread([this, id]() { burst.redecode(id); }).detach();
                }
            }
            if (!sel.bits.empty()) {
                ImGui::AlignTextToFramePadding();
                ImGui::TextUnformatted("Bits:");
                ImGui::SameLine();
                capui::Flow bfl;
                bfl.first = true;
                if (capui::button(bfl, "##sigana_cap_copybits", "Copy", capui::COPY, capui::GREY)) { ImGui::SetClipboardText(sel.bits.c_str()); }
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
                {
                    capui::Flow afl;
                    if (capui::button(afl, "##sigana_cap_anacopy", "Copy", capui::COPY, capui::GREY)) { ImGui::SetClipboardText(sel.analysis.c_str()); }
                }
                // wrapped, so long lines never need a horizontal scrollbar
                ImGui::BeginChild("##sigana_cap_anatext", ImVec2(pw, 260), true);
                ImGui::PushTextWrapPos(0);
                ImGui::TextUnformatted(sel.analysis.c_str());
                ImGui::PopTextWrapPos();
                ImGui::EndChild();
            }
            ImGui::EndChild();
        }
        else {
            ImGui::TextDisabled("Select a capture to take it apart.");
        }
    }

    // ---- classifier result: numbers and plots (ImGui draw list; core has no ImPlot) ----
    static void drawClassDetails(const digital_analyzer::Result& d, float width) {
        if (!d.modulation.empty()) {
            ImGui::Text("%s, %.0f%% sure", d.modulation.c_str(), d.confidence * 100);
        }
        else { ImGui::TextUnformatted("Modulation unknown"); }
        if (!d.runnerUp.empty()) {
            ImGui::SameLine();
            ImGui::TextDisabled("| next: %s %.0f%%", d.runnerUp.c_str(), d.runnerUpConf * 100);
        }
        if (d.symbolRate > 0) {
            ImGui::Text("Symbol rate %.0f Bd", d.symbolRate);
            if (d.rateMeasured > 0 && fabs(d.rateMeasured - d.symbolRate) > 0.5) {
                ImGui::SameLine();
                ImGui::TextDisabled("(measured %.1f)", d.rateMeasured);
            }
        }
        if (d.ofdmSpacing > 0) { ImGui::Text("OFDM: subcarriers %.0f Hz apart, guard %.0f us", d.ofdmSpacing, d.ofdmGuard * 1e6); }
        ImGui::Text("Carrier %+.0f Hz   width %.1f kHz   SNR %.0f dB", d.carrierOffset, d.bandwidth / 1000, d.snrDb);
        if (d.evmPct >= 0) {
            ImGui::SameLine();
            ImGui::Text("  EVM %.1f%%", d.evmPct);
        }
        const float h = std::min(150.0f, width * 0.45f);
        bool any = false;
        if (!d.constellation.empty()) {
            drawConstellation(d, h);
            any = true;
        }
        if (!d.fskHist.empty()) {
            if (any) { ImGui::SameLine(); }
            drawFskHist(d, std::max(80.0f, width - (any ? h + ImGui::GetStyle().ItemSpacing.x : 0)), h);
        }
    }

    // symbols after carrier removal, unit RMS; the circle marks RMS 1
    static void drawConstellation(const digital_analyzer::Result& d, float size) {
        ImDrawList* dl = ImGui::GetWindowDrawList();
        const ImVec2 p = ImGui::GetCursorScreenPos();
        ImGui::Dummy(ImVec2(size, size));
        const ImVec2 q(p.x + size, p.y + size);
        const float c = size / 2, s = size / 4.0f;  // +-2 across
        dl->AddRectFilled(p, q, IM_COL32(14, 17, 24, 255));
        dl->AddLine(ImVec2(p.x + c, p.y), ImVec2(p.x + c, q.y), IM_COL32(55, 58, 70, 255));
        dl->AddLine(ImVec2(p.x, p.y + c), ImVec2(q.x, p.y + c), IM_COL32(55, 58, 70, 255));
        dl->AddCircle(ImVec2(p.x + c, p.y + c), s, IM_COL32(55, 58, 70, 255), 48);
        for (auto& z : d.constellation) {
            const float x = p.x + c + z.real() * s, y = p.y + c - z.imag() * s;
            if (x < p.x || x > q.x || y < p.y || y > q.y) { continue; }
            dl->AddRectFilled(ImVec2(x - 1, y - 1), ImVec2(x + 1, y + 1), IM_COL32(90, 200, 255, 150));
        }
        dl->AddText(ImVec2(p.x + 3, p.y + 2), IM_COL32(140, 140, 150, 255), "constellation");
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Symbols after the carrier was removed (scaled to RMS 1, circle).\nTight dots = clean signal; their number and pattern is the modulation."); }
    }

    // where the instantaneous frequency sits: one peak per FSK level
    static void drawFskHist(const digital_analyzer::Result& d, float w, float h) {
        ImDrawList* dl = ImGui::GetWindowDrawList();
        const ImVec2 p = ImGui::GetCursorScreenPos();
        ImGui::Dummy(ImVec2(w, h));
        const float th = ImGui::GetTextLineHeight();
        const float base = p.y + h - th;
        dl->AddRectFilled(p, ImVec2(p.x + w, p.y + h), IM_COL32(14, 17, 24, 255));
        const int n = (int)d.fskHist.size();
        float mx = 1e-12f;
        for (float v : d.fskHist) { mx = std::max(mx, v); }
        const float bw = w / (float)n;
        for (int i = 0; i < n; i++) {
            const float bh = (base - p.y - 4) * d.fskHist[i] / mx;
            dl->AddRectFilled(ImVec2(p.x + i * bw, base - bh), ImVec2(p.x + (i + 1) * bw - 1, base), IM_COL32(255, 165, 60, 200));
        }
        dl->AddLine(ImVec2(p.x + w / 2, p.y), ImVec2(p.x + w / 2, base), IM_COL32(70, 72, 85, 255));
        if (d.fskSpan > 0) {
            for (double L : d.fskLevels) {
                const float x = p.x + w * (float)((L / d.fskSpan + 1.0) / 2.0);
                dl->AddLine(ImVec2(x, p.y), ImVec2(x, base), IM_COL32(110, 230, 120, 220));
            }
        }
        char b[48];
        snprintf(b, sizeof(b), "-%.1f kHz", d.fskSpan / 1000);
        dl->AddText(ImVec2(p.x + 2, base), IM_COL32(140, 140, 150, 255), b);
        snprintf(b, sizeof(b), "+%.1f kHz", d.fskSpan / 1000);
        dl->AddText(ImVec2(p.x + w - ImGui::CalcTextSize(b).x - 2, base), IM_COL32(140, 140, 150, 255), b);
        dl->AddText(ImVec2(p.x + 3, p.y + 2), IM_COL32(140, 140, 150, 255), "FM discriminator");
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip("How often the signal sits at each frequency offset.\nOne peak per FSK level; green lines = levels found."); }
    }

    // ---- identify ----
    void startIdentify(const std::string& origin, double freq, double width, int capId, const digital_analyzer::Result* cls) {
        idEngine.add(origin, freq, width, capId, cls, ImGui::WaterFall::nowSec());
        gui::sidePanel.open(idPanelId);
    }

    // on-air signals have no classification yet: record the last 2 s, the
    // capture's analysis arrives a moment later (idStep picks it up)
    void identifyOnAir(double freq, double width) {
        burst.captureNow(freq, width, 2.0);
        startIdentify("on air", freq, width, -1, nullptr);
    }

    // final verdict of the latest finished identify job for a capture
    std::string idVerdict(int capId) {
        std::string v;
        for (auto& j : idEngine.list()) {
            if (j.captureId == capId && j.state == identify::DONE) { v = j.identified ? j.verdict : "?"; }
        }
        return v;
    }

    // once per frame (UI thread): feed classifications, advance the state machine.
    // Called from the waterfall's input event, the panels and the menu, never from
    // the FFT redraw event: switching a radio to WFM binds a handler to that event,
    // which must not happen while it is being emitted.
    void idStep() {
        if (!enabled || ImGui::GetFrameCount() == idStepFrame) { return; }
        idStepFrame = ImGui::GetFrameCount();
        for (auto& j : idEngine.list()) {
            if (j.haveCls || (j.state != identify::QUEUED && j.state != identify::CLASSIFY)) { continue; }
            const double tol = std::max(2000.0, 0.3 * j.width);
            if (j.origin == "VFO") {
                std::lock_guard<std::mutex> lck(mtx);
                if (dig.valid && fabs(sigFreq - j.freq) < tol) { idEngine.setClassification(j.id, dig); }
                continue;
            }
            digital_analyzer::Result found;
            burst.withList([&](std::deque<burst_capture::Capture>& list) {
                for (auto& c : list) {
                    if (c.dig.valid && c.tEnd >= j.tCreated - 3 && fabs(c.freq - j.freq) < tol && (j.captureId < 0 || c.id == j.captureId)) {
                        found = c.dig;
                        break;
                    }
                }
            });
            if (found.valid) { idEngine.setClassification(j.id, found); }
        }
        idEngine.step(backend);
    }

    static void drawIdentifyPanel(void* ctx) {
        SignalAnalysisModule* _this = (SignalAnalysisModule*)ctx;
        if (!_this->enabled) {
            ImGui::TextDisabled("Signal analysis is disabled.");
            return;
        }
        _this->idStep();
        _this->drawIdentify();
    }
    static void onIdentifyPanelClosed(void* ctx) {}

    void drawIdentify() {
        drawDecoderSwitches();
        if (ImGui::Checkbox("Keep the identifying decoder on the signal##sigana_id_keep", &idEngine.keepDecoder)) { saveConfig(); }
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Off: every decoder goes back to where it was, also the one that locked."); }
        float to = (float)idEngine.timeoutSec;
        ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x * 0.6f);
        if (ImGui::SliderFloat("Give up after##sigana_id_to", &to, 10.0f, 600.0f, "%.0f s")) {
            idEngine.timeoutSec = to;
            saveConfig();
        }
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Bursty signals: keep waiting for them to come back this long."); }
        if (ImGui::Button("Identify the selected VFO##sigana_id_vfo", ImVec2(-1, 0))) {
            signal_analyzer::Result r;
            digital_analyzer::Result d;
            double f;
            {
                std::lock_guard<std::mutex> lck(mtx);
                r = sig;
                d = dig;
                f = sigFreq;
            }
            if (f == 0) { f = vfoFreq(); }
            startIdentify("VFO", r.signal ? r.center : f, r.signal ? r.width : 12500, -1, d.valid ? &d : nullptr);
        }
        {
            const double now = ImGui::WaterFall::nowSec();
            if (now - idDecCountT > 2) {
                idDecCount = (int)backend.decoders().size();
                idDecCountT = now;
            }
            const int nDec = idDecCount;
            ImGui::TextDisabled("%d decoder%s can report sync", nDec, nDec == 1 ? "" : "s");
        }
        ImGui::Separator();
        if (idEngine.list().empty()) {
            ImGui::TextDisabled("No jobs. Start one here, from a capture, an \"on air\" signal\nor by right-clicking a box in the waterfall.");
            return;
        }
        int stopId = 0, removeId = 0;
        bool clearDone = false;
        if (ImGui::SmallButton("Clear finished##sigana_id_clear")) { clearDone = true; }
        ImGui::BeginChild("##sigana_id_jobs", ImVec2(0, 0), false);
        const auto& jobs = idEngine.list();
        for (auto it = jobs.rbegin(); it != jobs.rend(); ++it) {
            const identify::Job& j = *it;
            ImGui::PushID(j.id);
            const bool active = j.state != identify::DONE && j.state != identify::STOPPED;
            const ImVec4 col = j.state == identify::DONE ? (j.identified ? ImVec4(0.4f, 0.9f, 0.45f, 1) : ImVec4(0.9f, 0.6f, 0.3f, 1)) : active ? ImVec4(1.0f, 0.85f, 0.3f, 1) : ImVec4(0.6f, 0.6f, 0.6f, 1);
            ImGui::TextColored(col, "#%d %s  %.4f MHz", j.id, j.origin.c_str(), j.freq / 1e6);
            ImGui::SameLine();
            if (active) {
                if (ImGui::SmallButton("Stop")) { stopId = j.id; }
            }
            else if (ImGui::SmallButton("x")) { removeId = j.id; }
            if (j.state == identify::DONE) {
                ImGui::TextColored(col, "%s  (%.0f%%)", j.verdict.c_str(), j.confidence * 100);
                ImGui::PushTextWrapPos(0);
                ImGui::TextDisabled("%s", j.evidence.c_str());
                ImGui::PopTextWrapPos();
            }
            else if (j.state == identify::STOPPED) { ImGui::TextDisabled("stopped"); }
            else {
                const double now = ImGui::WaterFall::nowSec();
                if (j.haveCls) { ImGui::TextDisabled("Classifier: %s", j.cls.modulation.empty() ? "unknown" : (j.cls.modulation + (j.cls.symbolRate > 0 ? " " + std::to_string((int)j.cls.symbolRate) + " Bd" : "")).c_str()); }
                if (j.state == identify::PROBING) {
                    ImGui::Text("%s", j.current.c_str());
                    const float frac = j.phase == 2 ? (float)std::clamp((now - j.tStepStart) / std::max(0.1, j.settle), 0.0, 1.0) : 0.0f;
                    char ov[48];
                    snprintf(ov, sizeof(ov), "%.1f / %.1f s", j.phase == 2 ? now - j.tStepStart : 0.0, j.settle);
                    ImGui::ProgressBar(frac, ImVec2(-1, 0), ov);
                }
                else { ImGui::Text("%s", j.current.c_str()); }
                ImGui::TextDisabled("elapsed %.0f s, gives up in %.0f s", now - j.tCreated, std::max(0.0, j.tDeadline - now));
            }
            if (!j.attempts.empty() && ImGui::TreeNode("##att", "%d attempt%s", (int)j.attempts.size(), j.attempts.size() == 1 ? "" : "s")) {
                for (auto& a : j.attempts) {
                    const ImVec4 ac = !a.done ? ImVec4(1.0f, 0.85f, 0.3f, 1) : a.success ? ImVec4(0.4f, 0.9f, 0.45f, 1) : ImVec4(0.7f, 0.7f, 0.7f, 1);
                    if (a.done) { ImGui::TextColored(ac, "%s", a.line.c_str()); }
                    else { ImGui::TextColored(ac, "%s%s: listening (%u ok / %u bad)", a.inst.c_str(), a.mode.empty() ? "" : (" (" + a.mode + ")").c_str(), a.st.framesOk, a.st.framesBad); }
                }
                ImGui::TreePop();
            }
            ImGui::Separator();
            ImGui::PopID();
        }
        ImGui::EndChild();
        if (stopId) { idEngine.stop(backend, stopId); }
        if (removeId) { idEngine.remove(backend, removeId); }
        if (clearDone) {
            std::vector<int> ids;
            for (auto& j : idEngine.list()) { if (j.state == identify::DONE || j.state == identify::STOPPED) { ids.push_back(j.id); } }
            for (int id : ids) { idEngine.remove(backend, id); }
        }
    }

    // ---- captures and "on air now" drawn into the waterfall ----
    static void drawOverlay(ImGui::WaterFall::WaterfallOverlayArgs args, void* ctx) {
        SignalAnalysisModule* _this = (SignalAnalysisModule*)ctx;
        if (!_this->enabled) {
            _this->wfBoxes.clear();
            return;
        }
        _this->drawWfBoxes(args);
    }

    void drawWfBoxes(const ImGui::WaterFall::WaterfallOverlayArgs& a) {
        ImDrawList* dl = a.window->DrawList;
        const ImVec2 mouse = ImGui::GetIO().MousePos;
        const bool mouseIn = mouse.x >= a.min.x && mouse.x <= a.max.x && mouse.y >= a.min.y && mouse.y <= a.max.y && ImGui::IsWindowHovered();
        ImFont* font = ImGui::GetFont();
        const float fsz = ImGui::GetFontSize() * 0.85f;
        auto fx = [&](double f) { return a.min.x + (float)((f - a.lowFreq) * a.freqToPixelRatio); };
        std::vector<WfBox> boxes;
        std::vector<ImVec4> placed;  // label rectangles, so labels don't overlap
        auto place = [&](float x, float y, const std::string& t, ImU32 col) {
            const ImVec2 ts = font->CalcTextSizeA(fsz, FLT_MAX, 0.0f, t.c_str());
            const ImVec4 r(x, y, x + ts.x + 4, y + ts.y);
            if (r.z > a.max.x || r.y < a.min.y || r.w > a.max.y) { return; }
            for (auto& o : placed) {
                if (r.x < o.z && o.x < r.z && r.y < o.w && o.y < r.w) { return; }
            }
            placed.push_back(r);
            dl->AddRectFilled(ImVec2(r.x, r.y), ImVec2(r.z, r.w), IM_COL32(0, 0, 0, 150), 2.0f);
            dl->AddText(font, fsz, ImVec2(x + 2, y), col, t.c_str());
        };
        std::map<int, std::pair<std::string, bool>> idRes;  // capture id -> verdict, identified
        for (auto& j : idEngine.list()) {
            if (j.captureId >= 0 && j.state == identify::DONE) { idRes[j.captureId] = { j.verdict, j.identified }; }
        }
        int hover = -1;
        float hoverArea = 1e30f;
        std::string tip;

        // captures: a box over the time they were on, newest drawn last (on top)
        burst.withList([&](std::deque<burst_capture::Capture>& list) {
            for (auto it = list.rbegin(); it != list.rend(); ++it) {
                const burst_capture::Capture& c = *it;
                if (c.tEnd <= 0) { continue; }
                const double lo = c.freq - c.width / 2, hi = c.freq + c.width / 2;
                if (hi < a.lowFreq || lo > a.highFreq) { continue; }
                float yTop, yBot;
                if (!gui::waterfall.waterfallTimeToY(c.tEnd, yTop)) { continue; }  // scrolled out
                if (!gui::waterfall.waterfallTimeToY(c.tStart, yBot)) { yBot = a.max.y; }
                yBot = std::max(yBot, yTop + 4);
                float x0 = fx(lo), x1 = fx(hi);
                if (x1 - x0 < 6) {
                    const float m = (x0 + x1) / 2;
                    x0 = m - 3;
                    x1 = m + 3;
                }
                auto ir = idRes.find(c.id);
                const bool decoded = !c.decoded.empty() || (ir != idRes.end() && ir->second.second);
                const bool known = !c.dig.systems.empty() || (c.dig.digital && c.dig.confidence >= 0.5f);
                // interference / random pulses: only a faint frame, no label (they would
                // cover the waterfall); the name stays in the tooltip and the list
                const bool junk = !decoded && !known && c.offlineBy.empty() && (c.irregular || c.kind.rfind("Random pulses", 0) == 0 || c.kind.rfind("Too weak", 0) == 0);
                const ImU32 line = decoded ? IM_COL32(80, 225, 100, 230) : known ? IM_COL32(90, 170, 255, 230) : junk ? IM_COL32(200, 200, 200, 70) : IM_COL32(220, 220, 220, 220);
                const ImU32 fill = decoded ? IM_COL32(80, 225, 100, 45) : known ? IM_COL32(90, 170, 255, 45) : junk ? IM_COL32(200, 200, 200, 12) : IM_COL32(220, 220, 220, 35);
                dl->AddRectFilled(ImVec2(x0, yTop), ImVec2(x1, yBot), fill);
                const bool isSel = c.id == selCapture;
                dl->AddRect(ImVec2(x0, yTop), ImVec2(x1, yBot), isSel ? IM_COL32(255, 255, 255, 255) : line, 0, 0, isSel ? 2.0f : 1.0f);
                std::string lbl = labelOf(c, ir != idRes.end() && ir->second.second ? ir->second.first : "");
                if (!junk) { lastLabel[(long long)llround(c.freq / 2500.0)] = { lbl, c.tEnd }; }
                if (!junk) {
                    const float ly = yTop - fsz - 1 >= a.min.y ? yTop - fsz - 1 : yTop + 1;
                    place(x0, ly, lbl, line);
                }
                const WfBox b{ ImVec2(x0, yTop), ImVec2(x1, yBot), c.id, c.freq, c.width };
                boxes.push_back(b);
                const float area = (x1 - x0) * (yBot - yTop);
                if (mouseIn && mouse.x >= x0 && mouse.x <= x1 && mouse.y >= yTop && mouse.y <= yBot && area < hoverArea) {
                    hoverArea = area;
                    hover = (int)boxes.size() - 1;
                    char t[256];
                    snprintf(t, sizeof(t), "%s  #%d\n%.4f MHz, %.1f kHz wide, %.0f ms, %.0f dB", c.time.c_str(), c.id, c.freq / 1e6, c.width / 1000, c.duration * 1000, c.snr);
                    tip = t;
                    if (!c.dig.modulation.empty()) {
                        tip += "\n" + c.dig.modulation + (c.dig.symbolRate > 0 ? ", " + std::to_string((int)c.dig.symbolRate) + " Bd" : "");
                    }
                    if (!c.dig.systems.empty()) { tip += "\nLikely: " + c.dig.systems; }
                    if (ir != idRes.end()) { tip += "\nIdentify: " + ir->second.first; }
                    if (!c.decoded.empty()) { tip += "\n" + c.decoded.substr(0, 400); }
                    else if (!c.summary.empty()) { tip += "\n" + c.summary; }
                    tip += "\nClick: details, right click: tune / identify";
                }
            }
        });

        // on air now: a pulsing box from when it started up to the top row, labelled
        // with what this frequency was last time (or "on air" when it is new)
        if (burst.settings.on) {
            const float pulse = 0.5f + 0.5f * sinf((float)ImGui::GetTime() * 6.0f);
            const double tn = ImGui::WaterFall::nowSec();
            std::vector<AirTrack> seen;
            for (auto& o : burst.onAir()) {
                double since = tn;
                for (auto& tr : airTracks) {
                    if (fabs(tr.freq - o.freq) < std::max(2000.0, std::max(o.width, tr.width) * 0.5)) { since = std::min(since, tr.since); }
                }
                seen.push_back({ o.freq, o.width, since, tn });
                const double lo = o.freq - o.width / 2, hi = o.freq + o.width / 2;
                if (hi < a.lowFreq || lo > a.highFreq) { continue; }
                float bx0 = fx(lo), bx1 = fx(hi);
                if (bx1 - bx0 < 6) {
                    const float m = (bx0 + bx1) / 2;
                    bx0 = m - 3;
                    bx1 = m + 3;
                }
                float yb;
                if (!gui::waterfall.waterfallTimeToY(since, yb)) { yb = a.max.y; }
                yb = std::max(yb, a.min.y + 8);
                const ImU32 ac = IM_COL32(255, 220, 80, (int)(110 + 145 * pulse));
                dl->AddRectFilled(ImVec2(bx0, a.min.y), ImVec2(bx1, yb), IM_COL32(255, 220, 80, 30));
                dl->AddRect(ImVec2(bx0, a.min.y), ImVec2(bx1, yb), ac, 0, 0, 1.5f);
                std::string what = "on air";
                auto ll = lastLabel.find((long long)llround(o.freq / 2500.0));
                if (ll != lastLabel.end() && !ll->second.first.empty()) { what = ll->second.first + " (on air)"; }
                char lt[96];
                snprintf(lt, sizeof(lt), "%s  %.0fs", what.c_str(), tn - since);
                place(bx1 + 3, a.min.y + 1, lt, IM_COL32(255, 220, 80, 255));
            }
            // forget tracks not seen for a moment
            for (auto& tr : airTracks) {
                if (tn - tr.last < 1.5) {
                    bool found = false;
                    for (auto& s2 : seen) {
                        if (fabs(s2.freq - tr.freq) < std::max(2000.0, std::max(s2.width, tr.width) * 0.5)) { found = true; }
                    }
                    if (!found) { seen.push_back(tr); }
                }
            }
            airTracks.swap(seen);
            for (auto& o : burst.onAir()) {
                const double lo = o.freq - o.width / 2, hi = o.freq + o.width / 2;
                if (hi < a.lowFreq || lo > a.highFreq) { continue; }
                float x0 = fx(lo), x1 = fx(hi);
                if (x1 - x0 < 6) {
                    const float m = (x0 + x1) / 2;
                    x0 = m - 3;
                    x1 = m + 3;
                }
                const float y0 = a.min.y + 1, y1 = a.min.y + 8;
                const bool isSel = selAir > 0 && fabs(selAir - o.freq) < std::max(1000.0, o.width * 0.3);
                dl->AddRect(ImVec2(x0, y0), ImVec2(x1, y1), IM_COL32(255, 220, 80, (int)(110 + 145 * pulse)), 0, 0, isSel ? 2.5f : 1.5f);
                boxes.push_back(WfBox{ ImVec2(x0, y0), ImVec2(x1, y1 + 4), -1, o.freq, o.width });
                if (mouseIn && mouse.x >= x0 && mouse.x <= x1 && mouse.y >= y0 && mouse.y <= y1 + 4) {
                    hover = (int)boxes.size() - 1;
                    hoverArea = 0;
                    char t[160];
                    snprintf(t, sizeof(t), "On air now\n%.4f MHz, %.1f kHz wide, +%.0f dB\nClick: select, right click: tune / identify / capture", o.freq / 1e6, o.width / 1000, o.level);
                    tip = t;
                }
            }
        }
        if (hover >= 0 && !tip.empty() && !wfGrab) { ImGui::SetTooltip("%s", tip.c_str()); }
        wfBoxes.swap(boxes);
        wfBoxesFrame = ImGui::GetFrameCount();

        // context menu of a box (opened by the input handler)
        if (wfCtxOpen) {
            ImGui::OpenPopup("##sigana_wf_ctx");
            wfCtxOpen = false;
        }
        if (ImGui::BeginPopup("##sigana_wf_ctx")) {
            ImGui::TextDisabled("%.4f MHz%s", wfCtx.freq / 1e6, wfCtx.capId >= 0 ? (", capture #" + std::to_string(wfCtx.capId)).c_str() : ", on air");
            if (ImGui::MenuItem("Tune VFO here") && !gui::waterfall.selectedVFO.empty()) { tuner::normalTuning(gui::waterfall.selectedVFO, wfCtx.freq); }
            if (ImGui::MenuItem("Identify")) {
                if (wfCtx.capId >= 0) {
                    digital_analyzer::Result d;
                    burst.withList([&](std::deque<burst_capture::Capture>& list) {
                        for (auto& c : list) {
                            if (c.id == wfCtx.capId) { d = c.dig; }
                        }
                    });
                    startIdentify("capture #" + std::to_string(wfCtx.capId), wfCtx.freq, wfCtx.width, wfCtx.capId, d.valid ? &d : nullptr);
                }
                else { identifyOnAir(wfCtx.freq, wfCtx.width); }
            }
            if (wfCtx.capId < 0 && ImGui::MenuItem("Capture the last 2 s")) { burst.captureNow(wfCtx.freq, wfCtx.width, 2.0); }
            if (ImGui::MenuItem("Show in captures")) {
                if (wfCtx.capId >= 0) { selCapture = wfCtx.capId; }
                else { selAir = wfCtx.freq; }
                if (!showCaptures) { setCapturesOpen(true); }
            }
            ImGui::EndPopup();
        }
    }

    // clicks on the boxes; runs before the waterfall uses the mouse
    static void overlayInput(ImGui::WaterFall::InputHandlerArgs args, void* ctx) {
        SignalAnalysisModule* _this = (SignalAnalysisModule*)ctx;
        if (!_this->enabled) { return; }
        _this->idStep();
        // the press that hit a box: keep the waterfall from dragging the VFO until release
        if (_this->wfGrab) {
            gui::waterfall.inputHandled = true;
            if (!ImGui::IsMouseDown(ImGuiMouseButton_Left) && !ImGui::IsMouseDown(ImGuiMouseButton_Right)) { _this->wfGrab = false; }
            return;
        }
        if (ImGui::GetFrameCount() - _this->wfBoxesFrame > 2 || _this->wfBoxes.empty()) { return; }
        const bool l = ImGui::IsMouseClicked(ImGuiMouseButton_Left), r = ImGui::IsMouseClicked(ImGuiMouseButton_Right);
        if ((!l && !r) || !ImGui::IsWindowHovered()) { return; }
        const ImVec2 m = ImGui::GetIO().MousePos;
        if (m.x < args.waterfallRectMin.x || m.x > args.waterfallRectMax.x || m.y < args.waterfallRectMin.y || m.y > args.waterfallRectMax.y) { return; }
        int best = -1;
        float bestArea = 1e30f;
        for (int i = 0; i < (int)_this->wfBoxes.size(); i++) {
            const WfBox& b = _this->wfBoxes[i];
            if (m.x < b.a.x || m.x > b.b.x || m.y < b.a.y || m.y > b.b.y) { continue; }
            const float area = b.capId < 0 ? 0 : (b.b.x - b.a.x) * (b.b.y - b.a.y);
            if (area < bestArea) {
                bestArea = area;
                best = i;
            }
        }
        if (best < 0) { return; }
        const WfBox b = _this->wfBoxes[best];
        gui::waterfall.inputHandled = true;
        _this->wfGrab = true;
        if (l) {
            if (b.capId >= 0) { _this->selCapture = b.capId; }
            else { _this->selAir = b.freq; }
            if (!_this->showCaptures) { _this->setCapturesOpen(true); }
        }
        else {
            _this->wfCtx = b;
            _this->wfCtxOpen = true;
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
            if (!enabled || !gui::mainWindow.isPlaying()) { continue; }
            double f;
            {
                // VFO state comes from the GUI thread (updateVfoSnapshot), never read it here
                std::lock_guard<std::mutex> lck(snapMtx);
                if (!snapRadio || ImGui::WaterFall::nowSec() - snapTime > 1.0) { continue; }
                f = snapFreq;
            }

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
            if (c.contains("identifyKeep")) { idEngine.keepDecoder = (bool)c["identifyKeep"]; }
            if (c.contains("decodersOff") && c["decodersOff"].is_array()) {
                std::lock_guard<std::mutex> lck(decOffMtx);
                for (auto& k : c["decodersOff"]) { if (k.is_string()) { decOff.insert((std::string)k); } }
            }
            if (c.contains("identifyTimeout")) { idEngine.timeoutSec = std::clamp<double>((double)c["identifyTimeout"], 10.0, 1800.0); }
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
        config.conf[name]["identifyKeep"] = idEngine.keepDecoder;
        {
            std::lock_guard<std::mutex> lck(decOffMtx);
            json off = json::array();
            for (auto& k : decOff) { off.push_back(k); }
            config.conf[name]["decodersOff"] = off;
        }
        config.conf[name]["identifyTimeout"] = idEngine.timeoutSec;
        config.conf[name]["captureIgnore"] = ignoreList;
        json jd = json::object();
        for (auto& [k, v] : burst.decoders()) { jd[k] = proto_decoder::toJson(v); }
        config.conf[name]["captureDecoders"] = jd;
        config.release(true);
    }

    std::string name;
    std::atomic<bool> enabled{ true };
    bool iqBound = false;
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
    std::mutex snapMtx;          // guards the VFO snapshot below
    std::string snapVfo;
    bool snapRadio = false;
    double snapFreq = 0.0;
    double snapTime = 0.0;
    EventHandler<ImGui::WaterFall::WaterfallOverlayArgs> ovHandler;
    EventHandler<ImGui::WaterFall::InputHandlerArgs> inHandler;
    std::string capPanelId, idPanelId;

    // captures list: the rows shown stay put while the user works with them
    std::vector<int> shownIds;   // ids in display order (newest first)
    bool pauseList = false;
    bool listHovered = false;    // last frame
    float listScroll = 0;        // last frame
    bool listScrollTop = false;
    std::vector<burst_capture::Engine::OnAir> airShown;  // "on air now" as shown (by frequency)
    bool airHovered = false;
    double selAir = 0;           // selected "on air" frequency, 0 = none

    // boxes drawn into the waterfall (last frame), for clicks and tooltips
    struct WfBox {
        ImVec2 a, b;
        int capId;  // -1: on air now
        double freq, width;
    };
    std::vector<WfBox> wfBoxes;
    struct AirTrack {
        double freq, width;
        double since, last;  // waterfall clock
    };
    std::vector<AirTrack> airTracks;  // signals on air now, with their start
    std::map<long long, std::pair<std::string, double>> lastLabel; // 2.5 kHz slot -> label of the last capture there

    // the same words as the "What" column: identify verdict, else the summary line
    static std::string labelOf(const burst_capture::Capture& c, const std::string& verdict) {
        std::string l = !verdict.empty() ? verdict : !c.offlineLabel.empty() ? c.offlineLabel : !c.decoded.empty() ? c.decoded.substr(0, c.decoded.find('\n')) : c.summary;
        if (l.empty()) { l = c.continuous ? "continuous signal" : "unknown"; }
        l = l.substr(0, l.find('\n'));
        if (l.size() > 32) { l = l.substr(0, 31) + "~"; }
        return l;
    }
    int wfBoxesFrame = -10;
    bool wfGrab = false;     // a press hit a box: the waterfall must not drag the VFO
    bool wfCtxOpen = false;  // open the context menu this frame
    WfBox wfCtx{};

    // identify: decoders reached through their probe interface (decoder_probe.h)
    struct ModBackend : identify::Backend {
        SignalAnalysisModule* mod = nullptr;
        ModuleManager::Instance* inst(const std::string& n) {
            auto it = core::moduleManager.instances.find(n);
            return it == core::moduleManager.instances.end() ? nullptr : it->second.instance;
        }
        std::vector<identify::DecoderDesc> decoders() override {
            std::vector<identify::DecoderDesc> out;
            for (auto& [n, i] : core::moduleManager.instances) {
                if (n == mod->name || !core::modComManager.interfaceExists(n)) { continue; }
                DecoderProbeInfo info{};
                info.version = 0;
                if (!core::modComManager.callInterface(n, DECODER_PROBE_CMD_GET_INFO, NULL, &info) || info.version != DECODER_PROBE_VERSION) { continue; }
                identify::DecoderDesc d;
                d.inst = n;
                d.vfo = n;
                d.system = info.system ? info.system : "";
                d.modulations = info.modulations ? info.modulations : "";
                d.bands = info.bands ? info.bands : "";
                d.modes = info.modes ? info.modes : "";
                d.symbolRate = info.symbolRate;
                d.bandwidth = info.bandwidth;
                d.settleMs = info.settleMs > 0 ? info.settleMs : 2000;
                out.push_back(d);
            }
            return out;
        }
        bool isEnabled(const std::string& n) override {
            auto* i = inst(n);
            return i && i->isEnabled();
        }
        void setEnabled(const std::string& n, bool on) override {
            auto* i = inst(n);
            if (!i) { return; }
            if (on) { i->enable(); }
            else { i->disable(); }
        }
        bool vfoExists(const std::string& v) override { return sigpath::vfoManager.vfoExists(v); }
        double getVfoOffset(const std::string& v) override { return sigpath::vfoManager.getOffset(v); }
        void setVfoOffset(const std::string& v, double off) override { sigpath::vfoManager.setOffset(v, off); }
        void tuneVfo(const std::string& v, double f) override { sigpath::vfoManager.setCenterOffset(v, f - gui::waterfall.getCenterFrequency()); }
        void reset(const std::string& n) override { core::modComManager.callInterface(n, DECODER_PROBE_CMD_RESET_STATUS, NULL, NULL); }
        void setMode(const std::string& n, const std::string& m) override { core::modComManager.callInterface(n, DECODER_PROBE_CMD_SET_MODE, (void*)m.c_str(), NULL); }
        bool status(const std::string& n, DecoderProbeStatus& st) override {
            st = DecoderProbeStatus{};
            st.version = 0;
            return core::modComManager.callInterface(n, DECODER_PROBE_CMD_GET_STATUS, NULL, &st) && st.version == DECODER_PROBE_VERSION;
        }
        bool onAir(double f, double w) override {
            if (mod->burst.settings.on) {
                for (auto& o : mod->burst.onAir()) {
                    if (fabs(o.freq - f) < std::max(2000.0, 0.5 * std::max(w, o.width))) { return true; }
                }
                return false;
            }
            // without the recorder only the selected VFO's signal is known
            std::lock_guard<std::mutex> lck(mod->mtx);
            if (fabs(mod->sigFreq - f) < std::max(2000.0, 0.5 * w)) { return mod->sig.signal; }
            return true;  // can't tell: assume it is there
        }
        std::string analog(int mode, double f, double w) override {
            static const int MAP[3] = { signal_analyzer::NFM, signal_analyzer::WFM, signal_analyzer::AM };
            std::string vfo;
            if (!mod->radioVfo(vfo)) {
                vfo.clear();
                for (auto& [n, i] : core::moduleManager.instances) {
                    if (i.module.info && std::string(i.module.info->name) == "radio" && i.instance->isEnabled()) {
                        vfo = n;
                        break;
                    }
                }
            }
            if (vfo.empty() || !sigpath::vfoManager.vfoExists(vfo)) { return ""; }
            int md = MAP[std::clamp(mode, 0, 2)];
            core::modComManager.callInterface(vfo, RADIO_IFACE_CMD_SET_MODE, &md, NULL);
            float bw = (float)std::clamp(w * 1.2, 3000.0, 250000.0);
            core::modComManager.callInterface(vfo, RADIO_IFACE_CMD_SET_BANDWIDTH, &bw, NULL);
            sigpath::vfoManager.setCenterOffset(vfo, f - gui::waterfall.getCenterFrequency());
            return vfo;
        }
        double now() override { return ImGui::WaterFall::nowSec(); }
        bool allowed(const std::string& n) override { return mod->decoderAllowed(n); }
    };
    ModBackend backend;

    // decoders switched off by the user for Signal Analysis (live: instance name,
    // offline: module type with "offline:" in front)
    std::mutex decOffMtx;
    std::set<std::string> decOff;
    bool decoderAllowed(const std::string& key) {
        std::lock_guard<std::mutex> lck(decOffMtx);
        return decOff.find(key) == decOff.end();
    }
    void setDecoderAllowed(const std::string& key, bool on) {
        {
            std::lock_guard<std::mutex> lck(decOffMtx);
            if (on) { decOff.erase(key); }
            else { decOff.insert(key); }
        }
        saveConfig();
    }

    // every decoder that has signed up: live ones (probe interface) and offline ones
    void drawDecoderSwitches() {
        if (!ImGui::CollapsingHeader("Decoders##sigana_decs")) { return; }
        SmGui::Hint("Every decoder that signed up. Switched off, Signal Analysis never uses it: not for Identify (live) and not on recordings (offline).\n"
                    "Alle angemeldeten Decoder. Ausgeschaltet nutzt die Signalanalyse ihn nie: weder bei Identify (live) noch auf Aufnahmen (offline).");
        ImGui::TextDisabled("Live (Identify, all at once)");
        auto decs = backend.decoders();
        if (decs.empty()) { ImGui::TextDisabled("  none loaded"); }
        for (auto& d : decs) {
            bool on = decoderAllowed(d.inst);
            if (ImGui::Checkbox((d.inst + "##sigana_dec_" + d.inst).c_str(), &on)) { setDecoderAllowed(d.inst, on); }
            ImGui::SameLine();
            ImGui::TextDisabled("%s", d.system.c_str());
        }
        ImGui::TextDisabled("Offline (on every recording, in parallel)");
        if (burst.offline.empty()) { ImGui::TextDisabled("  none built in"); }
        for (auto& d : burst.offline) {
            const std::string key = "offline:" + d.id;
            bool on = decoderAllowed(key);
            if (ImGui::Checkbox((d.system + "##sigana_off_" + d.id).c_str(), &on)) { setDecoderAllowed(key, on); }
        }
    }
    identify::Engine idEngine;
    int idDecCount = 0;
    int idStepFrame = -1;
    double idDecCountT = -10;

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
