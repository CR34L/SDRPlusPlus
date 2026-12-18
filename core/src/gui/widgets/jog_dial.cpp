#include <gui/widgets/jog_dial.h>
#include <gui/widgets/band_info.h>
#include <gui/main_window.h>
#include <gui/tuner.h>
#include <gui/auto_lock.h>
#include <gui/gui.h>
#include <gui/style.h>
#include <core.h>
#include <imgui.h>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <algorithm>

namespace jogdial {
    namespace {
        bool shown = false;

        // step choices; coarse index 0 = the band's channel raster
        const double COARSE[] = { 0, 1e3, 5e3, 6.25e3, 8.33e3, 9e3, 10e3, 12.5e3, 25e3, 100e3, 1e6 };
        const char* COARSE_TXT[] = { "Auto (band raster)", "1 kHz", "5 kHz", "6.25 kHz", "8.33 kHz", "9 kHz", "10 kHz", "12.5 kHz", "25 kHz", "100 kHz", "1 MHz" };
        const double FINE[] = { 1, 10, 100, 1e3 };
        const char* FINE_TXT[] = { "1 Hz", "10 Hz", "100 Hz", "1 kHz" };
        const int N_COARSE = sizeof(COARSE) / sizeof(COARSE[0]);
        const int N_FINE = sizeof(FINE) / sizeof(FINE[0]);
        int coarseId = 0;
        int fineId = 2;

        // detents per revolution, like a real VFO knob
        const float COARSE_DETENT = 2.0f * (float)M_PI / 24.0f;
        const float FINE_DETENT = 2.0f * (float)M_PI / 50.0f;

        float coarseAngle = 0, fineAngle = 0;  // drawn knob positions
        float coarseAcc = 0, fineAcc = 0;      // fractional detents not yet applied
        int dragRing = 0;                      // 0 none, 1 coarse, 2 fine
        float dragLastAngle = 0;
        bool hoveredLast = false;   // window hovered in the last frame
        bool pressedOnUs = false;   // mouse went down on the window, still held
        bool anyPopup = false;      // one of our popups is open this frame

        // circling with one finger on the touchpad (no click), anywhere on the screen:
        // the pointer's direction of travel keeps turning. Straight or gently curved
        // moves don't, so they never tune; it starts after ~225 degrees of circling.
        const float CIRCLE_ARM = 1.25f * (float)M_PI;
        bool circleHave = false, circleArmed = false;
        float circleHeading = 0, circleArm = 0;
        double circleMoveT = -10;
        ImVec2 circleSeg(0, 0);

        void save() {
            core::configManager.acquire();
            core::configManager.conf["jogDial"]["show"] = shown;
            core::configManager.conf["jogDial"]["coarse"] = coarseId;
            core::configManager.conf["jogDial"]["fine"] = fineId;
            core::configManager.release(true);
        }

        // first number of a band raster text such as "12.5 kHz" or "8.33 kHz (Europe), 25 kHz"
        double parseRaster(const char* s) {
            if (!s) { return 0; }
            char* end = nullptr;
            double v = strtod(s, &end);
            if (end == s || v <= 0) { return 0; }
            while (*end == ' ') { end++; }
            if (!strncmp(end, "MHz", 3)) { return v * 1e6; }
            if (!strncmp(end, "kHz", 3)) { return v * 1e3; }
            if (!strncmp(end, "Hz", 2)) { return v; }
            return 0;
        }

        double coarseStep(double f) {
            if (coarseId > 0) { return COARSE[coarseId]; }
            const bandinfo::Info* in = bandinfo::at(f);
            double r = in ? parseRaster(in->step) : 0;
            // TV channel widths etc. are no tuning raster
            if (r <= 0 || r > 1e6) { r = 5e3; }
            return r;
        }

        // while the knob is being turned, auto tune leaves the VFO alone
        const char* CLAIM = "Tuning knob";
        std::string claimedVfo;
        double lastTuneT = 0;

        // the selected VFO's real frequency (the display may lag a frame behind)
        double currentFreq() {
            const std::string& v = gui::waterfall.selectedVFO;
            auto it = gui::waterfall.vfos.find(v);
            if (v.empty() || it == gui::waterfall.vfos.end()) { return gui::waterfall.getCenterFrequency(); }
            return gui::waterfall.getCenterFrequency() + it->second->generalOffset;
        }

        // tune right away, like the scroll wheel on the waterfall does (a deferred
        // "frequency changed" flag gets dropped when something else moves the VFO
        // in the same frame)
        void tuneTo(double f) {
            if (f < 0) { f = 0; }
            f = (double)std::llround(f);
            const std::string vfo = gui::waterfall.selectedVFO;
            if (!vfo.empty() && autolock::claimedBy(vfo).empty()) {
                autolock::claim(vfo, CLAIM);
                claimedVfo = vfo;
            }
            lastTuneT = ImGui::GetTime();
            tuner::tune(gui::mainWindow.getTuningMode(), vfo, f);
            gui::freqSelect.setFrequency((int64_t)f);
            gui::freqSelect.frequencyChanged = false;
            core::configManager.acquire();
            core::configManager.conf["frequency"] = gui::waterfall.getCenterFrequency();
            auto it = gui::waterfall.vfos.find(vfo);
            if (!vfo.empty() && it != gui::waterfall.vfos.end()) { core::configManager.conf["vfoOffsets"][vfo] = it->second->generalOffset; }
            core::configManager.release(true);
        }

        // hand the VFO back to auto tune 3 s after the last turn
        void releaseClaim(bool force) {
            if (claimedVfo.empty()) { return; }
            if (!force && ImGui::GetTime() - lastTuneT < 3.0) { return; }
            if (autolock::claimedBy(claimedVfo) == CLAIM) { autolock::release(claimedVfo); }
            claimedVfo.clear();
        }

        // coarse steps land on the raster grid, fine steps move freely
        void stepCoarse(int n) {
            const double st = coarseStep(currentFreq());
            const double f = currentFreq();
            double grid = std::round(f / st) * st;
            if (n > 0 && grid > f + 0.5) { n--; }  // off-grid: the first step only snaps
            if (n < 0 && grid < f - 0.5) { n++; }
            tuneTo(grid + n * st);
        }
        void stepFine(int n) { tuneTo(currentFreq() + n * FINE[fineId]); }

        // turns the accumulated fractional detents into whole steps
        // the drawn knob follows the input continuously, the frequency moves in whole detents
        void feed(float& acc, float detents, bool coarse) {
            if (coarse) { coarseAngle += detents * COARSE_DETENT; }
            else { fineAngle += detents * FINE_DETENT; }
            acc += detents;
            const int n = (int)acc;
            if (n == 0) { return; }
            acc -= n;
            if (coarse) { stepCoarse(n); }
            else { stepFine(n); }
        }

        void fmtFreq(char* buf, size_t len, double f) {
            long long hz = std::llround(f);
            snprintf(buf, len, "%lld.%03lld.%03lld", hz / 1000000, (hz / 1000) % 1000, hz % 1000);
        }

        void fmtStep(char* buf, size_t len, double s) {
            if (s >= 1e6) { snprintf(buf, len, "%g MHz", s / 1e6); }
            else if (s >= 1e3) { snprintf(buf, len, "%g kHz", s / 1e3); }
            else { snprintf(buf, len, "%g Hz", s); }
        }

        void drawKnob(ImDrawList* dl, ImVec2 c, float R, float r, bool hotOuter, bool hotInner) {
            const ImU32 ringCol = IM_COL32(58, 62, 70, 255);
            const ImU32 ringHot = IM_COL32(72, 78, 90, 255);
            const ImU32 knobCol = IM_COL32(38, 41, 47, 255);
            const ImU32 knobHot = IM_COL32(50, 54, 62, 255);
            const ImU32 tickCol = IM_COL32(150, 158, 170, 255);
            const ImU32 accent = IM_COL32(80, 170, 255, 255);

            // outer ring with grip ridges
            dl->AddCircleFilled(c, R, hotOuter ? ringHot : ringCol, 64);
            for (int i = 0; i < 24; i++) {
                const float a = coarseAngle + i * COARSE_DETENT;
                const ImVec2 d(cosf(a), sinf(a));
                dl->AddLine(ImVec2(c.x + d.x * (r + 4), c.y + d.y * (r + 4)), ImVec2(c.x + d.x * (R - 3), c.y + d.y * (R - 3)), IM_COL32(30, 32, 37, 255), 2.0f);
            }
            {
                const ImVec2 d(cosf(coarseAngle - (float)M_PI_2), sinf(coarseAngle - (float)M_PI_2));
                dl->AddLine(ImVec2(c.x + d.x * (r + 4), c.y + d.y * (r + 4)), ImVec2(c.x + d.x * (R - 3), c.y + d.y * (R - 3)), accent, 3.0f);
            }
            // inner knob with a finger dimple
            dl->AddCircleFilled(c, r, hotInner ? knobHot : knobCol, 48);
            dl->AddCircle(c, r, IM_COL32(20, 22, 26, 255), 48, 2.0f);
            // circle gesture feedback: arc filling up while it is being recognised,
            // lit rim once it tunes
            if (circleArmed && ImGui::GetTime() - circleMoveT < 0.3) {
                dl->AddCircle(c, r - 2, accent, 48, 3.0f);
            }
            else if (circleHave && fabsf(circleArm) > 0.2f && ImGui::GetTime() - circleMoveT < 0.3) {
                const float frac = std::min(1.0f, fabsf(circleArm) / CIRCLE_ARM);
                const float a0 = -(float)M_PI_2;
                const float dir = circleArm > 0 ? 1.0f : -1.0f;
                dl->PathArcTo(c, r - 2, a0, a0 + dir * frac * 2 * (float)M_PI, 48);
                dl->PathStroke(IM_COL32(80, 170, 255, 140), 0, 3.0f);
            }
            {
                const ImVec2 d(cosf(fineAngle - (float)M_PI_2), sinf(fineAngle - (float)M_PI_2));
                dl->AddCircleFilled(ImVec2(c.x + d.x * r * 0.62f, c.y + d.y * r * 0.62f), r * 0.16f, tickCol, 20);
            }
        }
    }

    // one "Label  [<]  value  [>]" row; scrolling over it steps through the values
    static void stepRow(const char* label, const char* id, const char* value, int& idx, int n, float W) {
        const float s = style::uiScale;
        const float lw = ImGui::CalcTextSize("Coarse").x + 10 * s;
        const float ab = ImGui::GetFrameHeight();
        const float sp = ImGui::GetStyle().ItemSpacing.x;
        ImGui::PushID(id);
        const float y0 = ImGui::GetCursorPosY();
        ImGui::AlignTextToFramePadding();
        ImGui::TextDisabled("%s", label);
        ImGui::SameLine(lw);
        int d = 0;
        ImGui::BeginDisabled(idx <= 0);
        if (ImGui::ArrowButton("##dn", ImGuiDir_Left)) { d = -1; }
        ImGui::EndDisabled();
        ImGui::SameLine();
        const float vw = W - lw - 2 * ab - 2 * sp;
        const ImVec2 vp = ImGui::GetCursorScreenPos();
        ImGui::InvisibleButton("##val", ImVec2(vw, ab));
        const bool vh = ImGui::IsItemHovered();
        const ImVec2 ts = ImGui::CalcTextSize(value);
        ImGui::GetWindowDrawList()->AddRectFilled(vp, ImVec2(vp.x + vw, vp.y + ab), vh ? IM_COL32(50, 55, 64, 255) : IM_COL32(30, 33, 39, 255), 4 * s);
        ImGui::GetWindowDrawList()->AddText(ImVec2(vp.x + (vw - ts.x) / 2, vp.y + (ab - ts.y) / 2), ImGui::GetColorU32(ImGuiCol_Text), value);
        if (vh) {
            static float acc = 0;
            acc += ImGui::GetIO().MouseWheel;
            if (acc >= 1) { d = 1; acc = 0; }
            else if (acc <= -1) { d = -1; acc = 0; }
        }
        if (ImGui::BeginPopupContextItem("##list")) {
            anyPopup = true;
            for (int i = 0; i < n; i++) {
                const char* txt = (n == N_COARSE) ? COARSE_TXT[i] : FINE_TXT[i];
                if (ImGui::MenuItem(txt, nullptr, idx == i)) { d = i - idx; }
            }
            ImGui::EndPopup();
        }
        ImGui::SameLine();
        ImGui::BeginDisabled(idx >= n - 1);
        if (ImGui::ArrowButton("##up", ImGuiDir_Right)) { d = 1; }
        ImGui::EndDisabled();
        if (d != 0) {
            idx = std::clamp(idx + d, 0, n - 1);
            save();
        }
        ImGui::SetCursorPosY(y0 + ab + ImGui::GetStyle().ItemSpacing.y);
        ImGui::PopID();
    }

    static void circleReset() {
        circleHave = circleArmed = false;
        circleArm = 0;
        circleSeg = ImVec2(0, 0);
    }

    // one-finger circles anywhere -> fine steps (runs while the knob is shown)
    static void circleGesture() {
        const ImGuiIO& io = ImGui::GetIO();
        if (ImGui::IsAnyMouseDown() || !ImGui::IsMousePosValid() || io.WantTextInput) {
            circleReset();
            return;
        }
        const double now = ImGui::GetTime();
        if (now - circleMoveT > 0.3) { circleReset(); }  // the finger rested
        const ImVec2 d = io.MouseDelta;
        if (d.x == 0 && d.y == 0) { return; }
        circleMoveT = now;
        circleSeg.x += d.x;
        circleSeg.y += d.y;
        // pointer positions are whole pixels: short segments have a noisy direction
        const float minSeg = 8.0f * style::uiScale;
        if (circleSeg.x * circleSeg.x + circleSeg.y * circleSeg.y < minSeg * minSeg) { return; }
        const float h = atan2f(circleSeg.y, circleSeg.x);  // screen y is down: clockwise = increasing
        circleSeg = ImVec2(0, 0);
        if (!circleHave) {
            circleHave = true;
            circleHeading = h;
            return;
        }
        float dh = h - circleHeading;
        if (dh > (float)M_PI) { dh -= 2 * (float)M_PI; }
        if (dh < -(float)M_PI) { dh += 2 * (float)M_PI; }
        circleHeading = h;
        if (fabsf(dh) > 1.2f) {  // a sharp corner: zigzag, not a circle
            circleArmed = false;
            circleArm = 0;
            return;
        }
        if (!circleArmed) {
            circleArm += dh;  // noise and counter-curves cancel out, only real circling adds up
            if (fabsf(circleArm) >= CIRCLE_ARM) { circleArmed = true; }
            return;
        }
        feed(fineAcc, dh / FINE_DETENT, false);
    }

    void init() {
        core::configManager.acquire();
        auto& c = core::configManager.conf;
        if (c.contains("jogDial")) {
            auto& j = c["jogDial"];
            if (j.contains("show")) { shown = j["show"]; }
            if (j.contains("coarse")) { coarseId = std::clamp<int>(j["coarse"], 0, N_COARSE - 1); }
            if (j.contains("fine")) { fineId = std::clamp<int>(j["fine"], 0, N_FINE - 1); }
        }
        core::configManager.release();
    }

    bool isShown() { return shown; }
    void setShown(bool s) {
        if (s == shown) { return; }
        shown = s;
        hoveredLast = pressedOnUs = false;
        if (!s) { releaseClaim(true); }
        save();
    }
    void toggle() { setShown(!shown); }
    bool capturesMouse() { return shown && (hoveredLast || pressedOnUs); }

    void draw() {
        // no hover tooltips anywhere while the knob is shown: they pop up all the time while circling
        ImGui::SetTooltipsSuppressed(shown);
        if (!shown) { return; }
        releaseClaim(false);
        circleGesture();
        const float s = style::uiScale;
        const float R = 108.0f * s, r = 60.0f * s;
        const float W = 2 * R;  // content width
        const ImGuiViewport* vp = ImGui::GetMainViewport();

        ImGui::SetNextWindowPos(ImVec2(vp->Pos.x + vp->Size.x - 2 * R - 60 * s, vp->Pos.y + vp->Size.y - 2 * R - 160 * s), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowBgAlpha(0.82f);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 12.0f * s);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(12 * s, 10 * s));
        const ImGuiWindowFlags flags = ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_AlwaysAutoResize |
                                       ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse | ImGuiWindowFlags_NoCollapse |
                                       ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoFocusOnAppearing;
        if (!ImGui::Begin("##sdrpp_jog_dial", nullptr, flags)) {
            hoveredLast = pressedOnUs = false;
            ImGui::End();
            ImGui::PopStyleVar(2);
            return;
        }

        // display: frequency centred in a dark panel, like a receiver's readout
        const double f = currentFreq();
        {
            char buf[64];
            fmtFreq(buf, sizeof(buf), f);
            ImGui::Dummy(ImVec2(W, 14 * s));  // room for the close button
            const ImVec2 p0 = ImGui::GetCursorScreenPos();
            ImGui::PushFont(style::bigFont);
            const ImVec2 ts = ImGui::CalcTextSize(buf);
            const float ph = ts.y + 12 * s;
            ImDrawList* dl = ImGui::GetWindowDrawList();
            dl->AddRectFilled(p0, ImVec2(p0.x + W, p0.y + ph), IM_COL32(12, 14, 18, 255), 6 * s);
            dl->AddRect(p0, ImVec2(p0.x + W, p0.y + ph), IM_COL32(60, 66, 76, 255), 6 * s);
            // shrink to fit (GHz frequencies are wider)
            const float fit = std::min(1.0f, (W - 20 * s) / ts.x);
            const float fsz = ImGui::GetFontSize() * fit;
            dl->AddText(ImGui::GetFont(), fsz, ImVec2(p0.x + (W - ts.x * fit) / 2, p0.y + (ph - ts.y * fit) / 2), IM_COL32(120, 200, 255, 255), buf);
            ImGui::PopFont();
            ImGui::Dummy(ImVec2(W, ph + 8 * s));
        }

        // the knob
        const ImVec2 p = ImGui::GetCursorScreenPos();
        const ImVec2 c(p.x + R, p.y + R);
        ImGui::InvisibleButton("##jog_knob", ImVec2(2 * R, 2 * R));
        const ImVec2 m = ImGui::GetIO().MousePos;
        const float dist = sqrtf((m.x - c.x) * (m.x - c.x) + (m.y - c.y) * (m.y - c.y));
        const bool hov = ImGui::IsItemHovered() && dist <= R;
        const bool overInner = dist <= r;

        // drag around the centre: clockwise = up
        if (ImGui::IsItemActivated() && dist <= R) {
            dragRing = overInner ? 2 : 1;
            dragLastAngle = atan2f(m.y - c.y, m.x - c.x);
        }
        if (dragRing && ImGui::IsItemActive()) {
            const float a = atan2f(m.y - c.y, m.x - c.x);
            float da = a - dragLastAngle;
            if (da > (float)M_PI) { da -= 2 * (float)M_PI; }
            if (da < -(float)M_PI) { da += 2 * (float)M_PI; }
            dragLastAngle = a;
            if (dist > r * 0.3f) {  // near the centre the angle jumps around
                if (dragRing == 1) { feed(coarseAcc, da / COARSE_DETENT, true); }
                else { feed(fineAcc, da / FINE_DETENT, false); }
            }
        }
        if (!ImGui::IsItemActive()) { dragRing = 0; }

        // scroll / two-finger swipe: up or right = up in frequency
        if (hov) {
            const ImGuiIO& io = ImGui::GetIO();
            const float w = io.MouseWheel + io.MouseWheelH;
            if (w != 0) {
                // inner knob = fine; Shift swaps (outer ring is a small target on a touchpad)
                const bool fine = overInner != io.KeyShift;
                if (fine) { feed(fineAcc, w * 2.0f, false); }
                else { feed(coarseAcc, w, true); }
            }
            ImGui::SetMouseCursor(ImGuiMouseCursor_Hand);
        }

        const bool hotOuter = dragRing == 1 || (hov && !overInner && !dragRing);
        const bool hotInner = dragRing == 2 || (hov && overInner && !dragRing);
        drawKnob(ImGui::GetWindowDrawList(), c, R, r, hotOuter, hotInner);


        // step selection
        if (ImGui::BeginPopupContextItem("##jog_steps")) {
            anyPopup = true;
            ImGui::TextDisabled("Coarse step (outer ring)");
            for (int i = 0; i < N_COARSE; i++) {
                if (ImGui::MenuItem(COARSE_TXT[i], nullptr, coarseId == i)) {
                    coarseId = i;
                    save();
                }
            }
            ImGui::Separator();
            ImGui::TextDisabled("Fine step (inner knob)");
            for (int i = 0; i < N_FINE; i++) {
                if (ImGui::MenuItem(FINE_TXT[i], nullptr, fineId == i)) {
                    fineId = i;
                    save();
                }
            }
            ImGui::EndPopup();
        }

        // step selectors: < value >, scrolling over a row changes it too
        ImGui::Dummy(ImVec2(W, 6 * s));
        {
            char cs[48], fs[32], tmp[32];
            fmtStep(tmp, sizeof(tmp), coarseStep(f));
            snprintf(cs, sizeof(cs), coarseId == 0 ? "Auto %s" : "%s", tmp);
            fmtStep(fs, sizeof(fs), FINE[fineId]);
            stepRow("Coarse", "coarse", cs, coarseId, N_COARSE, W);
            stepRow("Fine", "fine", fs, fineId, N_FINE, W);
        }

        // close button in the top-right corner
        {
            const ImVec2 keep = ImGui::GetCursorPos();
            const float bw = ImGui::GetFontSize() + 4 * s;
            // inside the content width: anything past it would grow the auto-sized window every frame
            ImGui::SetCursorPos(ImVec2(ImGui::GetStyle().WindowPadding.x + W - bw, 4 * s));
            ImGui::PushStyleColor(ImGuiCol_Button, IM_COL32(0, 0, 0, 0));
            if (ImGui::Button("x##jog_close", ImVec2(bw, bw * 0.8f))) { setShown(false); }
            ImGui::PopStyleColor();
            ImGui::SetCursorPos(keep);
        }

        // the step popup is a window of its own: count it too
        hoveredLast = ImGui::IsWindowHovered(ImGuiHoveredFlags_RootAndChildWindows | ImGuiHoveredFlags_AllowWhenBlockedByPopup | ImGuiHoveredFlags_AllowWhenBlockedByActiveItem) ||
                      anyPopup;
        anyPopup = false;
        if (ImGui::IsMouseClicked(ImGuiMouseButton_Left) || ImGui::IsMouseClicked(ImGuiMouseButton_Right)) { pressedOnUs = hoveredLast; }
        if (!ImGui::IsMouseDown(ImGuiMouseButton_Left) && !ImGui::IsMouseDown(ImGuiMouseButton_Right)) { pressedOnUs = false; }

        ImGui::End();
        ImGui::PopStyleVar(2);
    }
}
