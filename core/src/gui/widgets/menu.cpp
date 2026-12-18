#include <gui/widgets/menu.h>
#include <imgui/imgui.h>
#include <imgui/imgui_internal.h>
#include <gui/style.h>
#include <core.h>
#include <gui/gui.h>
#include <set>
#include <cmath>
#include <algorithm>
#include <cstring>

const char* Menu::tabNames[Menu::_TAB_COUNT] = { "Receive", "Decode", "View", "System" };

// Green, orange, blue, purple
static const ImVec4 tabColors[Menu::_TAB_COUNT] = {
    ImVec4(0.18f, 0.68f, 0.38f, 1.0f),
    ImVec4(0.93f, 0.53f, 0.13f, 1.0f),
    ImVec4(0.22f, 0.52f, 0.93f, 1.0f),
    ImVec4(0.60f, 0.40f, 0.85f, 1.0f),
};

// Tab icons, drawn as vectors so they stay sharp at any UI scale.
// c = centre, s = edge length of the icon box
static void drawTabIcon(ImDrawList* dl, int tab, ImVec2 c, float s, ImU32 col) {
    const float PI = 3.14159265f;
    float th = std::max<float>(1.5f, s * 0.09f);
    switch (tab) {
    case Menu::TAB_RECEIVE: {
        // Antenna: mast with a dot on top and two pairs of radio waves
        ImVec2 top = ImVec2(c.x, c.y - s * 0.12f);
        dl->AddLine(ImVec2(c.x, top.y), ImVec2(c.x, c.y + s * 0.5f), col, th);
        dl->AddLine(ImVec2(c.x - s * 0.18f, c.y + s * 0.5f), ImVec2(c.x + s * 0.18f, c.y + s * 0.5f), col, th);
        dl->AddCircleFilled(top, s * 0.09f, col);
        for (int i = 1; i <= 2; i++) {
            float r = s * (0.13f + 0.17f * i);
            dl->PathArcTo(top, r, PI * 0.78f, PI * 1.22f, 10);
            dl->PathStroke(col, 0, th);
            dl->PathArcTo(top, r, -PI * 0.22f, PI * 0.22f, 10);
            dl->PathStroke(col, 0, th);
        }
        break;
    }
    case Menu::TAB_DECODE: {
        // Signal turning into bits: a sine on the left, a square wave on the right
        const int N = 14;
        float x0 = c.x - s * 0.5f;
        for (int i = 0; i <= N; i++) {
            float f = (float)i / N;
            dl->PathLineTo(ImVec2(x0 + f * s * 0.5f, c.y - sinf(f * 2.0f * PI) * s * 0.3f));
        }
        dl->PathStroke(col, 0, th);
        float x = c.x, h = s * 0.3f, w = s * 0.125f;
        ImVec2 sq[] = { ImVec2(x, c.y), ImVec2(x, c.y - h), ImVec2(x + w, c.y - h), ImVec2(x + w, c.y + h),
                        ImVec2(x + 2 * w, c.y + h), ImVec2(x + 2 * w, c.y - h), ImVec2(x + 4 * w, c.y - h) };
        dl->AddPolyline(sq, 7, col, 0, th);
        break;
    }
    case Menu::TAB_VIEW: {
        // Eye: two lid arcs, iris ring and pupil
        float R = s * 0.6f, a = 0.985f, off = R * cosf(a);
        dl->PathArcTo(ImVec2(c.x, c.y + off), R, -PI * 0.5f - a, -PI * 0.5f + a, 14);
        dl->PathStroke(col, 0, th);
        dl->PathArcTo(ImVec2(c.x, c.y - off), R, PI * 0.5f - a, PI * 0.5f + a, 14);
        dl->PathStroke(col, 0, th);
        dl->AddCircle(c, s * 0.2f, col, 16, th);
        dl->AddCircleFilled(c, s * 0.08f, col);
        break;
    }
    case Menu::TAB_SYSTEM: {
        // Gear: 8 teeth outline with a hole
        const int T = 8;
        float ro = s * 0.5f, ri = s * 0.37f;
        for (int k = 0; k < T; k++) {
            float b = k * 2.0f * PI / T;
            dl->PathLineTo(ImVec2(c.x + cosf(b - 0.30f) * ri, c.y + sinf(b - 0.30f) * ri));
            dl->PathLineTo(ImVec2(c.x + cosf(b - 0.17f) * ro, c.y + sinf(b - 0.17f) * ro));
            dl->PathLineTo(ImVec2(c.x + cosf(b + 0.17f) * ro, c.y + sinf(b + 0.17f) * ro));
            dl->PathLineTo(ImVec2(c.x + cosf(b + 0.30f) * ri, c.y + sinf(b + 0.30f) * ri));
        }
        dl->PathStroke(col, ImDrawFlags_Closed, th);
        dl->AddCircle(c, s * 0.15f, col, 16, th);
        break;
    }
    }
}


// ---------------------------------------------------------------------------
// Section headers: bigger font, a colour per kind of entry and a vector icon
// ---------------------------------------------------------------------------
struct HeaderLook {
    ImVec4 color;
    int icon;
};

static std::string moduleTypeOf(const std::string& name) {
    auto it = core::moduleManager.instances.find(name);
    if (it != core::moduleManager.instances.end() && it->second.module.info && it->second.module.info->name) {
        return it->second.module.info->name;
    }
    return "";
}

static bool endsWith(const std::string& s, const char* suf) {
    size_t n = strlen(suf);
    return s.size() >= n && s.compare(s.size() - n, n, suf) == 0;
}

static HeaderLook headerLookFor(const std::string& name) {
    const ImVec4 GREEN(0.18f, 0.68f, 0.38f, 1.0f), TEAL(0.10f, 0.66f, 0.70f, 1.0f), BLUE(0.25f, 0.55f, 0.95f, 1.0f),
        AMBER(0.95f, 0.70f, 0.15f, 1.0f), MAGENTA(0.85f, 0.32f, 0.72f, 1.0f), RED(0.90f, 0.27f, 0.27f, 1.0f),
        ORANGE(0.93f, 0.53f, 0.13f, 1.0f), SKY(0.35f, 0.75f, 0.95f, 1.0f), SLATE(0.47f, 0.60f, 0.85f, 1.0f),
        PURPLE(0.60f, 0.40f, 0.85f, 1.0f);

    // built-in menus
    if (name == "Source") { return { GREEN, menuicons::ANTENNA }; }
    if (name == "Sinks") { return { TEAL, menuicons::SPEAKER }; }
    if (name == "Band Plan") { return { SLATE, menuicons::MAP }; }
    if (name == "Display") { return { SLATE, menuicons::EYE }; }
    if (name == "Theme" || name == "VFO Color") { return { SLATE, menuicons::PALETTE }; }
    if (name == "Module Manager") { return { PURPLE, menuicons::GEAR }; }
    if (name == "Auto Tune") { return { ImVec4(0.30f, 0.85f, 0.75f, 1.0f), menuicons::SCANNER }; }

    // module instances, by module type
    std::string t = moduleTypeOf(name);
    if (t == "radio") { return { BLUE, menuicons::RADIO }; }
    if (t == "frequency_manager") { return { AMBER, menuicons::BOOKMARK }; }
    if (t == "scanner") { return { MAGENTA, menuicons::SCANNER }; }
    if (t == "recorder") { return { RED, menuicons::RECORD }; }
    if (t == "tetra_demodulator") { return { ORANGE, menuicons::TOWER }; }
    if (t == "ism_decoder") { return { AMBER, menuicons::THERMOMETER }; }
    if (t == "aprs_decoder") { return { ImVec4(0.30f, 0.80f, 0.55f, 1.0f), menuicons::MAP_PIN }; }
    if (t == "pager_decoder") { return { MAGENTA, menuicons::PAGER }; }
    if (t == "digital_voice_decoder" || t == "m17_decoder") { return { RED, menuicons::HANDHELD }; }
    if (t == "sat_predict" || t == "sat_imagery" || t == "meteor_demodulator" || t == "apt_decoder" || t == "weather_sat_decoder") { return { SKY, menuicons::SATELLITE }; }
    if (t == "signal_analysis") { return { ORANGE, menuicons::CHART }; }
    if (t == "acars_decoder" || t == "vdl2_decoder" || t == "adsb_decoder") { return { SKY, menuicons::PLANE }; }
    if (t == "ais_decoder") { return { BLUE, menuicons::SHIP }; }
    if (t == "tone_decoder") { return { AMBER, menuicons::KEYPAD }; }
    if (t == "cw_decoder") { return { AMBER, menuicons::KEYPAD }; }
    if (t == "dab_decoder") { return { TEAL, menuicons::RADIO }; }
    if (t == "kg_sstv_decoder") { return { PURPLE, menuicons::EYE }; }
    if (t == "rigctl_server" || t == "rigctl_client" || t == "discord_integration" || t == "iq_exporter") { return { PURPLE, menuicons::LINK }; }
    if (endsWith(t, "_source")) { return { GREEN, menuicons::ANTENNA }; }
    if (endsWith(t, "_sink")) { return { TEAL, menuicons::SPEAKER }; }
    if (endsWith(t, "_decoder") || endsWith(t, "_demodulator")) { return { ORANGE, menuicons::DECODE }; }
    return { PURPLE, menuicons::PUZZLE };
}

// c = centre, s = edge length of the icon box
void menuicons::drawRadar(ImDrawList* dl, ImVec2 c, float s, ImU32 col, bool searching, bool onSignal) {
    const float PI = 3.14159265f;
    const float th = std::max<float>(1.4f, s * 0.09f);
    const float h = s * 0.5f;
    if (!searching && !onSignal) {
        draw(SCANNER, dl, c, s, col);
        return;
    }
    const ImVec4 cv = ImGui::ColorConvertU32ToFloat4(col);
    auto alpha = [&](float a) { return ImGui::ColorConvertFloat4ToU32(ImVec4(cv.x, cv.y, cv.z, cv.w * a)); };
    const double t = ImGui::GetTime();
    dl->AddCircle(c, h * 0.95f, col, 20, th);
    dl->AddCircle(c, h * 0.5f, alpha(0.6f), 14, th);
    // sweep with a fading trail; slower while on a signal
    const float a = (float)fmod(t * (onSignal ? 1.5 : 4.0), 2.0 * PI);
    for (int i = 0; i < 10; i++) {
        const float aa = a - i * 0.1f;
        dl->AddLine(c, ImVec2(c.x + cosf(aa) * h * 0.95f, c.y + sinf(aa) * h * 0.95f), alpha((1.0f - i / 10.0f) * 0.85f), th);
    }
    if (onSignal) {
        const float ph = (float)fmod(t, 1.0);
        dl->AddCircle(c, h * (0.95f + ph * 0.45f), alpha(1.0f - ph), 20, th);
        dl->AddCircleFilled(c, h * 0.22f, col, 12);
    }
}

void menuicons::draw(int icon, ImDrawList* dl, ImVec2 c, float s, ImU32 col) {
    const float PI = 3.14159265f;
    float th = std::max<float>(1.4f, s * 0.09f);
    float h = s * 0.5f;
    switch (icon) {
    case menuicons::ANTENNA:
        drawTabIcon(dl, Menu::TAB_RECEIVE, c, s, col);
        break;
    case menuicons::DECODE:
        drawTabIcon(dl, Menu::TAB_DECODE, c, s, col);
        break;
    case menuicons::EYE:
        drawTabIcon(dl, Menu::TAB_VIEW, c, s, col);
        break;
    case menuicons::GEAR:
        drawTabIcon(dl, Menu::TAB_SYSTEM, c, s, col);
        break;
    case menuicons::SPEAKER: {
        // speaker body + cone, two sound waves
        float x0 = c.x - h * 0.9f;
        ImVec2 body[] = { ImVec2(x0, c.y - h * 0.3f), ImVec2(x0 + h * 0.4f, c.y - h * 0.3f), ImVec2(x0 + h * 0.95f, c.y - h * 0.8f),
                          ImVec2(x0 + h * 0.95f, c.y + h * 0.8f), ImVec2(x0 + h * 0.4f, c.y + h * 0.3f), ImVec2(x0, c.y + h * 0.3f) };
        dl->AddConvexPolyFilled(body, 6, col);
        ImVec2 o(x0 + h * 0.95f, c.y);
        for (int i = 1; i <= 2; i++) {
            dl->PathArcTo(o, h * (0.25f + 0.38f * i), -PI * 0.28f, PI * 0.28f, 10);
            dl->PathStroke(col, 0, th);
        }
        break;
    }
    case menuicons::RADIO: {
        // receiver: case, speaker grille dots, tuning dial, whip antenna
        ImVec2 p0(c.x - h, c.y - h * 0.35f), p1(c.x + h, c.y + h * 0.85f);
        dl->AddRect(p0, p1, col, s * 0.08f, 0, th);
        dl->AddLine(ImVec2(c.x - h * 0.5f, p0.y), ImVec2(c.x + h * 0.6f, c.y - h), col, th);
        dl->AddCircle(ImVec2(c.x + h * 0.45f, c.y + h * 0.25f), h * 0.3f, col, 12, th);
        for (int r = 0; r < 2; r++)
            for (int k = 0; k < 2; k++) dl->AddCircleFilled(ImVec2(c.x - h * 0.62f + k * h * 0.4f, c.y + h * 0.05f + r * h * 0.4f), s * 0.05f, col);
        break;
    }
    case menuicons::BOOKMARK: {
        // ribbon with a notch
        ImVec2 pts[] = { ImVec2(c.x - h * 0.6f, c.y - h), ImVec2(c.x + h * 0.6f, c.y - h), ImVec2(c.x + h * 0.6f, c.y + h),
                         ImVec2(c.x, c.y + h * 0.45f), ImVec2(c.x - h * 0.6f, c.y + h) };
        dl->AddPolyline(pts, 5, col, ImDrawFlags_Closed, th);
        dl->AddLine(ImVec2(c.x - h * 0.3f, c.y - h * 0.45f), ImVec2(c.x + h * 0.3f, c.y - h * 0.45f), col, th);
        break;
    }
    case menuicons::SCANNER: {
        // radar: rings + sweep
        dl->AddCircle(c, h * 0.95f, col, 20, th);
        dl->AddCircle(c, h * 0.5f, col, 14, th);
        dl->AddLine(c, ImVec2(c.x + cosf(-PI * 0.25f) * h * 0.95f, c.y + sinf(-PI * 0.25f) * h * 0.95f), col, th);
        dl->AddCircleFilled(ImVec2(c.x - h * 0.35f, c.y + h * 0.45f), s * 0.07f, col);
        break;
    }
    case menuicons::RECORD:
        dl->AddCircle(c, h * 0.95f, col, 20, th);
        dl->AddCircleFilled(c, h * 0.55f, col, 20);
        break;
    case menuicons::TOWER: {
        // radio mast (lattice) with signal arcs
        ImVec2 top(c.x, c.y - h * 0.55f);
        dl->AddLine(top, ImVec2(c.x - h * 0.55f, c.y + h), col, th);
        dl->AddLine(top, ImVec2(c.x + h * 0.55f, c.y + h), col, th);
        dl->AddLine(ImVec2(c.x - h * 0.28f, c.y + h * 0.2f), ImVec2(c.x + h * 0.28f, c.y + h * 0.2f), col, th);
        dl->AddLine(ImVec2(c.x - h * 0.28f, c.y + h * 0.2f), ImVec2(c.x + h * 0.55f, c.y + h), col, th * 0.7f);
        dl->AddLine(ImVec2(c.x + h * 0.28f, c.y + h * 0.2f), ImVec2(c.x - h * 0.55f, c.y + h), col, th * 0.7f);
        dl->AddCircleFilled(top, s * 0.08f, col);
        dl->PathArcTo(top, h * 0.45f, PI * 0.8f, PI * 1.2f, 8); dl->PathStroke(col, 0, th);
        dl->PathArcTo(top, h * 0.45f, -PI * 0.2f, PI * 0.2f, 8); dl->PathStroke(col, 0, th);
        dl->PathArcTo(top, h * 0.8f, PI * 0.82f, PI * 1.18f, 8); dl->PathStroke(col, 0, th);
        dl->PathArcTo(top, h * 0.8f, -PI * 0.18f, PI * 0.18f, 8); dl->PathStroke(col, 0, th);
        break;
    }
    case menuicons::SATELLITE: {
        // body + two solar panels, tilted
        float a = -PI * 0.25f, ca = cosf(a), sa = sinf(a);
        auto R = [&](float x, float y) { return ImVec2(c.x + x * ca - y * sa, c.y + x * sa + y * ca); };
        ImVec2 b[] = { R(-h * 0.25f, -h * 0.25f), R(h * 0.25f, -h * 0.25f), R(h * 0.25f, h * 0.25f), R(-h * 0.25f, h * 0.25f) };
        dl->AddConvexPolyFilled(b, 4, col);
        ImVec2 l[] = { R(-h, -h * 0.2f), R(-h * 0.4f, -h * 0.2f), R(-h * 0.4f, h * 0.2f), R(-h, h * 0.2f) };
        ImVec2 r[] = { R(h * 0.4f, -h * 0.2f), R(h, -h * 0.2f), R(h, h * 0.2f), R(h * 0.4f, h * 0.2f) };
        dl->AddPolyline(l, 4, col, ImDrawFlags_Closed, th);
        dl->AddPolyline(r, 4, col, ImDrawFlags_Closed, th);
        break;
    }
    case menuicons::PALETTE: {
        dl->AddCircle(c, h * 0.95f, col, 20, th);
        for (int k = 0; k < 4; k++) {
            float b = -PI * 0.9f + k * PI * 0.45f;
            dl->AddCircleFilled(ImVec2(c.x + cosf(b) * h * 0.55f, c.y + sinf(b) * h * 0.55f), s * 0.08f, col);
        }
        break;
    }
    case menuicons::MAP: {
        // folded map
        ImVec2 pts[] = { ImVec2(c.x - h, c.y - h * 0.7f), ImVec2(c.x - h * 0.33f, c.y - h), ImVec2(c.x + h * 0.33f, c.y - h * 0.7f),
                         ImVec2(c.x + h, c.y - h), ImVec2(c.x + h, c.y + h * 0.7f), ImVec2(c.x + h * 0.33f, c.y + h),
                         ImVec2(c.x - h * 0.33f, c.y + h * 0.7f), ImVec2(c.x - h, c.y + h) };
        dl->AddPolyline(pts, 8, col, ImDrawFlags_Closed, th);
        dl->AddLine(pts[1], pts[6], col, th);
        dl->AddLine(pts[2], pts[5], col, th);
        break;
    }
    case menuicons::LINK: {
        // two chain links
        float a = -PI * 0.25f, ca = cosf(a), sa = sinf(a);
        for (int k = -1; k <= 1; k += 2) {
            ImVec2 m(c.x + k * h * 0.35f * ca, c.y + k * h * 0.35f * sa);
            const int N = 16;
            for (int i = 0; i < N; i++) {
                float t = i * 2.0f * PI / N;
                float x = cosf(t) * h * 0.55f, y = sinf(t) * h * 0.28f;
                dl->PathLineTo(ImVec2(m.x + x * ca - y * sa, m.y + x * sa + y * ca));
            }
            dl->PathStroke(col, ImDrawFlags_Closed, th);
        }
        break;
    }
    case menuicons::CHART: {
        dl->AddLine(ImVec2(c.x - h, c.y - h), ImVec2(c.x - h, c.y + h), col, th);
        dl->AddLine(ImVec2(c.x - h, c.y + h), ImVec2(c.x + h, c.y + h), col, th);
        for (int k = 0; k < 3; k++) {
            float bh = h * (0.6f + 0.5f * ((k * 7) % 3)) ;
            float x = c.x - h * 0.55f + k * h * 0.55f;
            dl->AddRectFilled(ImVec2(x, c.y + h - bh), ImVec2(x + h * 0.35f, c.y + h - th), col);
        }
        break;
    }
    case menuicons::LOCK: {
        // padlock: shackle arc + body with keyhole
        dl->PathArcTo(ImVec2(c.x, c.y - h * 0.15f), h * 0.45f, PI, 2.0f * PI, 12);
        dl->PathStroke(col, 0, th);
        dl->AddLine(ImVec2(c.x - h * 0.45f, c.y - h * 0.15f), ImVec2(c.x - h * 0.45f, c.y + h * 0.05f), col, th);
        dl->AddLine(ImVec2(c.x + h * 0.45f, c.y - h * 0.15f), ImVec2(c.x + h * 0.45f, c.y + h * 0.05f), col, th);
        dl->AddRectFilled(ImVec2(c.x - h * 0.75f, c.y + h * 0.05f), ImVec2(c.x + h * 0.75f, c.y + h * 0.95f), col, s * 0.06f);
        dl->AddCircleFilled(ImVec2(c.x, c.y + h * 0.42f), s * 0.07f, IM_COL32(0, 0, 0, 200));
        break;
    }
    case menuicons::THERMOMETER: {
        // bulb + tube + scale ticks
        dl->AddCircleFilled(ImVec2(c.x, c.y + h * 0.6f), h * 0.32f, col, 14);
        dl->AddRect(ImVec2(c.x - h * 0.16f, c.y - h), ImVec2(c.x + h * 0.16f, c.y + h * 0.4f), col, h * 0.16f, 0, th);
        dl->AddLine(ImVec2(c.x, c.y - h * 0.3f), ImVec2(c.x, c.y + h * 0.5f), col, th * 1.4f);
        for (int k = 0; k < 3; k++) { dl->AddLine(ImVec2(c.x + h * 0.3f, c.y - h * 0.8f + k * h * 0.35f), ImVec2(c.x + h * 0.55f, c.y - h * 0.8f + k * h * 0.35f), col, th); }
        break;
    }
    case menuicons::PAGER: {
        // pager body with display and button
        dl->AddRect(ImVec2(c.x - h, c.y - h * 0.6f), ImVec2(c.x + h, c.y + h * 0.6f), col, s * 0.08f, 0, th);
        dl->AddRectFilled(ImVec2(c.x - h * 0.7f, c.y - h * 0.32f), ImVec2(c.x + h * 0.35f, c.y + h * 0.1f), col, s * 0.03f);
        dl->AddCircleFilled(ImVec2(c.x + h * 0.65f, c.y + h * 0.25f), s * 0.07f, col);
        break;
    }
    case menuicons::MAP_PIN: {
        // location pin
        ImVec2 tip(c.x, c.y + h);
        ImVec2 hc(c.x, c.y - h * 0.25f);
        dl->PathArcTo(hc, h * 0.6f, PI * 0.8f, PI * 2.2f, 16);
        dl->PathLineTo(tip);
        dl->PathStroke(col, ImDrawFlags_Closed, th);
        dl->AddCircleFilled(hc, h * 0.22f, col);
        break;
    }
    case menuicons::HANDHELD: {
        // handheld radio: body, antenna, speaker lines, PTT
        dl->AddRect(ImVec2(c.x - h * 0.5f, c.y - h * 0.5f), ImVec2(c.x + h * 0.5f, c.y + h), col, s * 0.08f, 0, th);
        dl->AddLine(ImVec2(c.x - h * 0.25f, c.y - h * 0.5f), ImVec2(c.x - h * 0.25f, c.y - h), col, th * 1.3f);
        for (int k = 0; k < 3; k++) { dl->AddLine(ImVec2(c.x - h * 0.28f, c.y - h * 0.15f + k * h * 0.25f), ImVec2(c.x + h * 0.28f, c.y - h * 0.15f + k * h * 0.25f), col, th * 0.8f); }
        dl->AddLine(ImVec2(c.x - h * 0.62f, c.y - h * 0.1f), ImVec2(c.x - h * 0.62f, c.y + h * 0.3f), col, th);
        break;
    }
    case menuicons::PLANE: {
        // aircraft from above: fuselage, wings, tail
        dl->AddLine(ImVec2(c.x, c.y - h * 0.95f), ImVec2(c.x, c.y + h * 0.9f), col, th * 1.4f);
        dl->AddTriangleFilled(ImVec2(c.x, c.y - h * 0.25f), ImVec2(c.x - h * 0.95f, c.y + h * 0.2f), ImVec2(c.x + h * 0.95f, c.y + h * 0.2f), col);
        dl->AddLine(ImVec2(c.x - h * 0.4f, c.y + h * 0.85f), ImVec2(c.x + h * 0.4f, c.y + h * 0.85f), col, th * 1.2f);
        break;
    }
    case menuicons::SHIP: {
        // hull, mast and flag, water line
        dl->AddQuadFilled(ImVec2(c.x - h * 0.95f, c.y + h * 0.1f), ImVec2(c.x + h * 0.95f, c.y + h * 0.1f), ImVec2(c.x + h * 0.6f, c.y + h * 0.6f), ImVec2(c.x - h * 0.6f, c.y + h * 0.6f), col);
        dl->AddLine(ImVec2(c.x, c.y + h * 0.1f), ImVec2(c.x, c.y - h * 0.9f), col, th);
        dl->AddTriangleFilled(ImVec2(c.x, c.y - h * 0.9f), ImVec2(c.x + h * 0.6f, c.y - h * 0.5f), ImVec2(c.x, c.y - h * 0.2f), col);
        dl->AddLine(ImVec2(c.x - h * 0.95f, c.y + h * 0.85f), ImVec2(c.x + h * 0.95f, c.y + h * 0.85f), col, th * 0.8f);
        break;
    }
    case menuicons::KEYPAD: {
        // 3x3 keys
        for (int r = 0; r < 3; r++) {
            for (int k = 0; k < 3; k++) { dl->AddCircleFilled(ImVec2(c.x + (k - 1) * h * 0.62f, c.y + (r - 1) * h * 0.62f), s * 0.09f, col); }
        }
        break;
    }
    case menuicons::PUZZLE:
    default:
        dl->AddRect(ImVec2(c.x - h * 0.8f, c.y - h * 0.8f), ImVec2(c.x + h * 0.8f, c.y + h * 0.8f), col, s * 0.1f, 0, th);
        dl->AddCircleFilled(c, s * 0.12f, col);
        break;
    }
}

// Coloured section header with icon; returns the open state like CollapsingHeader
static bool sectionHeader(const std::string& name, const std::string& id, float width) {
    ImVec4 c = gui::menu.lookOf(name).color;
    float sc = style::uiScale;
    ImGui::PushFont(style::headerFont ? style::headerFont : ImGui::GetFont());
    ImGuiStyle& st = ImGui::GetStyle();
    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(st.FramePadding.x + 5.0f * sc, st.FramePadding.y + 3.0f * sc));
    ImGui::PushStyleColor(ImGuiCol_Header, ImVec4(c.x, c.y, c.z, 0.24f));
    ImGui::PushStyleColor(ImGuiCol_HeaderHovered, ImVec4(c.x, c.y, c.z, 0.38f));
    ImGui::PushStyleColor(ImGuiCol_HeaderActive, ImVec4(c.x, c.y, c.z, 0.50f));

    // leave room for the icon between the arrow and the text
    float fs = ImGui::GetFontSize();
    float iconSize = fs * 0.95f;
    float spaceW = ImGui::CalcTextSize(" ").x;
    int nSpaces = (int)ceilf((iconSize + 7.0f * sc) / std::max(1.0f, spaceW));
    std::string label = std::string(nSpaces, ' ') + name + "###" + id;
    bool open = ImGui::CollapsingHeader(label.c_str());

    ImVec2 r0 = ImGui::GetItemRectMin(), r1 = ImGui::GetItemRectMax();
    ImDrawList* dl = ImGui::GetWindowDrawList();
    float pad = ImGui::GetStyle().FramePadding.x;
    // accent bar on the left edge
    dl->AddRectFilled(r0, ImVec2(r0.x + 3.5f * sc, r1.y), ImGui::ColorConvertFloat4ToU32(c));
    // icon right after the arrow (ImGui puts the label at FontSize + 3 * padding)
    float iconX = r0.x + fs + pad * 2.0f + iconSize * 0.5f;
    gui::menu.drawEntryIcon(name, dl, ImVec2(iconX, (r0.y + r1.y) * 0.5f), iconSize);

    ImGui::PopStyleColor(3);
    ImGui::PopStyleVar();
    ImGui::PopFont();
    return open;
}

// Height of a section header, for layout before it is drawn
static float sectionHeaderHeight() {
    ImFont* f = style::headerFont ? style::headerFont : ImGui::GetFont();
    return f->FontSize + 2.0f * (ImGui::GetStyle().FramePadding.y + 3.0f * style::uiScale);
}

Menu::Menu() {
}

int Menu::tabOf(const std::string& name) {
    auto ov = tabOverrides.find(name);
    if (ov != tabOverrides.end() && ov->second >= 0 && ov->second < _TAB_COUNT) { return ov->second; }

    // Built-in menus
    static const std::map<std::string, int> builtin = {
        { "Source", TAB_RECEIVE },
        { "Sinks", TAB_RECEIVE },
        { "Band Plan", TAB_VIEW },
        { "Display", TAB_VIEW },
        { "Theme", TAB_VIEW },
        { "VFO Color", TAB_VIEW },
        { "Module Manager", TAB_SYSTEM },
        { "Auto Tune", TAB_RECEIVE },
    };
    auto b = builtin.find(name);
    if (b != builtin.end()) { return b->second; }

    // Module instances: by module type, so a second instance lands in the same tab
    static const std::set<std::string> receive = { "radio", "frequency_manager", "scanner", "recorder", "scheduler" };
    static const std::set<std::string> system = { "rigctl_server", "rigctl_client", "discord_integration", "iq_exporter", "demo" };
    auto it = core::moduleManager.instances.find(name);
    if (it != core::moduleManager.instances.end() && it->second.module.info && it->second.module.info->name) {
        std::string type = it->second.module.info->name;
        if (receive.count(type)) { return TAB_RECEIVE; }
        if (system.count(type)) { return TAB_SYSTEM; }
        if (type.size() > 7 && type.compare(type.size() - 7, 7, "_source") == 0) { return TAB_RECEIVE; }
        if (type.size() > 5 && type.compare(type.size() - 5, 5, "_sink") == 0) { return TAB_RECEIVE; }
    }

    // Everything else is a decoder / signal tool
    return TAB_DECODE;
}

void Menu::registerEntry(std::string name, void (*drawHandler)(void* ctx), void* ctx, ModuleManager::Instance* inst) {
    MenuItem_t item;
    item.drawHandler = drawHandler;
    item.ctx = ctx;
    item.inst = inst;
    items[name] = item;
    if (!isInOrderList(name)) {
        MenuOption_t opt;
        opt.name = name;
        opt.open = false; // new panels start collapsed
        order.push_back(opt);
    }
}

void Menu::removeEntry(std::string name) {
    items.erase(name);
}

bool Menu::draw(bool updateStates) {
    bool changed = false;
    float menuWidth = ImGui::GetContentRegionAvail().x;
    ImGuiWindow* window = ImGui::GetCurrentWindow();
    // checkbox drawn on the right of a header, vertically centred on it (cursor is below the header then)
    float hdrH = sectionHeaderHeight();
    ImVec2 checkboxOffset = ImVec2(menuWidth - ImGui::GetTextLineHeight() - (6.0f * style::uiScale),
                                   -(hdrH + ImGui::GetStyle().ItemSpacing.y) + (hdrH - ImGui::GetFrameHeight()) * 0.5f);

    int displayedCount = 0;
    int rawId = 0;

    ImU32 textColor = ImGui::GetColorU32(ImGuiCol_Text);

    // Tab bar: one colour per tab, a vector icon above the label. Inactive tabs are a light
    // tint of their colour, the active one is filled with it.
    {
        ImGuiStyle& st = ImGui::GetStyle();
        ImDrawList* dl = ImGui::GetWindowDrawList();
        float spacing = st.ItemSpacing.x;
        float btnW = (menuWidth - (_TAB_COUNT - 1) * spacing) / _TAB_COUNT;
        float lineH = ImGui::GetTextLineHeight();
        float iconSize = lineH * 1.2f;
        float pad = 5.0f * style::uiScale;
        float btnH = pad + iconSize + pad * 0.6f + lineH + pad;
        float rounding = 5.0f * style::uiScale;
        for (int t = 0; t < _TAB_COUNT; t++) {
            if (t) { ImGui::SameLine(0, spacing); }
            bool active = (activeTab == t);
            ImVec2 p0 = ImGui::GetCursorScreenPos();
            ImVec2 p1 = ImVec2(p0.x + btnW, p0.y + btnH);
            if (ImGui::InvisibleButton((std::string("##sdrpp_menu_tab_") + tabNames[t]).c_str(), ImVec2(btnW, btnH)) && !active) {
                activeTab = t;
                changed = true;
            }
            bool hovered = ImGui::IsItemHovered();
            ImVec4 c = tabColors[t];
            ImVec4 bg = active ? ImVec4(c.x, c.y, c.z, hovered ? 0.85f : 1.0f) : ImVec4(c.x, c.y, c.z, hovered ? 0.35f : 0.18f);
            dl->AddRectFilled(p0, p1, ImGui::ColorConvertFloat4ToU32(bg), rounding);
            if (!active) { dl->AddRect(p0, p1, ImGui::ColorConvertFloat4ToU32(ImVec4(c.x, c.y, c.z, 0.55f)), rounding, 0, style::uiScale); }

            ImU32 fg = active ? IM_COL32(255, 255, 255, 255) : ImGui::ColorConvertFloat4ToU32(ImVec4(c.x, c.y, c.z, 1.0f));
            ImVec2 iconCenter = ImVec2(p0.x + btnW * 0.5f, p0.y + pad + iconSize * 0.5f);
            drawTabIcon(dl, t, iconCenter, iconSize, fg);

            ImVec2 ts = ImGui::CalcTextSize(tabNames[t]);
            ImU32 tc = active ? IM_COL32(255, 255, 255, 255) : ImGui::GetColorU32(ImGuiCol_Text);
            dl->AddText(ImVec2(p0.x + (btnW - ts.x) * 0.5f, p0.y + pad + iconSize + pad * 0.6f), tc, tabNames[t]);
        }
        ImGui::Spacing();
    }

    for (MenuOption_t& opt : order) {
        rawId++;
        if (items.find(opt.name) == items.end()) {
            continue;
        }
        if (tabOf(opt.name) != activeTab) {
            continue;
        }
        if (opt.name == draggedMenuName) {
            ImGui::BeginTooltip();
            ImGui::Text("%s", draggedMenuName.c_str());
            ImGui::EndTooltip();
            continue;
        }

        // Draw dragged menu item
        if (displayedCount == insertBefore && !draggedMenuName.empty()) {
            if (updateStates) { ImGui::SetNextItemOpen(false); }
            ImVec2 posMin = ImGui::GetCursorScreenPos();
            ImVec2 posMax = ImVec2(posMin.x + menuWidth, posMin.y + sectionHeaderHeight());
            style::beginDisabled();
            ImRect orignalRect = window->WorkRect;
            sectionHeader(draggedMenuName, "sdrpp_main_menu_dragging", menuWidth);
            if (items[draggedOpt.name].inst != NULL) {
                window->WorkRect = orignalRect;
                ImVec2 pos = ImGui::GetCursorPos();
                ImGui::SetCursorPosX(pos.x + checkboxOffset.x);
                ImGui::SetCursorPosY(pos.y + checkboxOffset.y);
                bool enabled = items[draggedOpt.name].inst->isEnabled();
                ImGui::Checkbox(("##_menu_checkbox_" + draggedOpt.name).c_str(), &enabled);
                ImGui::SetCursorPos(pos);
            }
            style::endDisabled();
            window->DrawList->AddRect(posMin, posMax, textColor, 0.0f, 0, style::uiScale);
        }
        displayedCount++;

        MenuItem_t& item = items[opt.name];

        // An entry's open state has to be pushed to ImGui the first time it is drawn, not only
        // on the very first frame: entries of other tabs are first drawn on a tab switch
        bool upd = updateStates || !initialized.count(opt.name);
        initialized.insert(opt.name);


        ImRect orginalRect = window->WorkRect;
        if (item.inst != NULL) {
            window->WorkRect = ImRect(orginalRect.Min, ImVec2(orginalRect.Max.x - ImGui::GetTextLineHeight() - (6.0f * style::uiScale), orginalRect.Max.y));
        }

        ImVec2 posMin = ImGui::GetCursorScreenPos();
        ImVec2 posMax = ImVec2(posMin.x + menuWidth, posMin.y + sectionHeaderHeight());

        headerTops[displayedCount - 1] = posMin.y;
        optionIDs[displayedCount - 1] = rawId - 1;

        if (ImGui::IsMouseClicked(ImGuiMouseButton_Left) && ImGui::IsMouseHoveringRect(posMin, posMax)) {
            menuClicked = true;
            clickedMenuName = opt.name;
        }

        bool menuDragged = (menuClicked && ImGui::IsMouseDragging(ImGuiMouseButton_Left) && draggedMenuName.empty() && clickedMenuName == opt.name);
        if (menuDragged && !locked) {
            draggedMenuName = opt.name;
            draggedId = rawId - 1;
            draggedOpt = opt;
            continue;
        }
        else if (menuDragged) {
            ImGui::SetTooltip("Menu Order Locked!");
        }

        // Draw menu header and menu content. There is a lot of boilerplate because the checkbox has to be drawn before the menu, TODO: fix
        if (upd) { ImGui::SetNextItemOpen(opt.open); }
        bool headerOpen = sectionHeader(opt.name, opt.name + "_sdrpp_main_menu", menuWidth);
        // Right click on a header: move the entry to another tab
        if (ImGui::BeginPopupContextItem(("##sdrpp_menu_ctx_" + opt.name).c_str())) {
            ImGui::TextDisabled("Move to tab");
            ImGui::Separator();
            int cur = tabOf(opt.name);
            for (int t = 0; t < _TAB_COUNT; t++) {
                if (ImGui::MenuItem(tabNames[t], NULL, cur == t) && cur != t) {
                    tabOverrides[opt.name] = t;
                    changed = true;
                }
            }
            ImGui::EndPopup();
        }
        if (headerOpen) {
            if (item.inst != NULL) {
                window->WorkRect = orginalRect;
                ImVec2 pos = ImGui::GetCursorPos();
                ImGui::SetCursorPosX(pos.x + checkboxOffset.x);
                ImGui::SetCursorPosY(pos.y + checkboxOffset.y);
                bool enabled = item.inst->isEnabled();
                if (ImGui::Checkbox(("##_menu_checkbox_" + opt.name).c_str(), &enabled)) {
                    enabled ? item.inst->enable() : item.inst->disable();
                    changed = true;
                }
                ImGui::SetCursorPos(pos);
            }

            // Check if the state changed
            if (!opt.open && !upd) {
                opt.open = true;
                changed = true;
            }

            item.drawHandler(item.ctx);
            ImGui::Spacing();
        }
        else if (item.inst != NULL) {
            window->WorkRect = orginalRect;
            ImVec2 pos = ImGui::GetCursorPos();
            ImGui::SetCursorPosX(pos.x + checkboxOffset.x);
            ImGui::SetCursorPosY(pos.y + checkboxOffset.y);
            bool enabled = item.inst->isEnabled();
            if (ImGui::Checkbox(("##_menu_checkbox_" + opt.name).c_str(), &enabled)) {
                enabled ? item.inst->enable() : item.inst->disable();
                changed = true;
            }
            ImGui::SetCursorPos(pos);

            if (opt.open && !upd) {
                opt.open = false;
                changed = true;
            }
        }
        else if (opt.open && !upd) {
            opt.open = false;
            changed = true;
        }
    }

    if (!ImGui::IsMouseDown(ImGuiMouseButton_Left) && menuClicked) {

        if (!draggedMenuName.empty()) {
            // Move menu
            order.erase(order.begin() + draggedId);

            if (insertBefore == displayedCount) {
                order.push_back(draggedOpt);
            }
            else if (insertBeforeName != "") {
                int beforeId = 0;
                for (int i = 0; i < order.size(); i++) {
                    if (order[i].name == insertBeforeName) {
                        beforeId = i;
                        break;
                    }
                }
                order.insert(order.begin() + beforeId, draggedOpt);
            }
            changed = true;
        }

        menuClicked = false;
        draggedMenuName = "";
        insertBeforeName = "";
        insertBefore = -1;
    }

    // TODO: Figure out why the hell this is needed
    if (insertBefore == displayedCount && !draggedMenuName.empty()) {
        if (updateStates) { ImGui::SetNextItemOpen(false); }
        ImVec2 posMin = ImGui::GetCursorScreenPos();
        ImVec2 posMax = ImVec2(posMin.x + menuWidth, posMin.y + sectionHeaderHeight());
        style::beginDisabled();
        ImRect orignalRect = window->WorkRect;
        sectionHeader(draggedMenuName, "sdrpp_main_menu_dragging", menuWidth);
        if (items[draggedOpt.name].inst != NULL) {
            window->WorkRect = orignalRect;
            ImVec2 pos = ImGui::GetCursorPos();
            ImGui::SetCursorPosX(pos.x + checkboxOffset.x);
            ImGui::SetCursorPosY(pos.y + checkboxOffset.y);
            bool enabled = items[draggedOpt.name].inst->isEnabled();
            ImGui::Checkbox(("##_menu_checkbox_" + draggedOpt.name).c_str(), &enabled);
            ImGui::SetCursorPos(pos);
        }
        style::endDisabled();
        window->DrawList->AddRect(posMin, posMax, textColor, 0.0f, 0, style::uiScale);
    }

    if (!draggedMenuName.empty()) {
        insertBefore = displayedCount;
        ImVec2 mPos = ImGui::GetMousePos();
        for (int i = 0; i < displayedCount; i++) {
            if (headerTops[i] > mPos.y) {
                insertBefore = i;
                insertBeforeName = order[optionIDs[i]].name;
                break;
            }
        }
    }

    return changed;
}

bool Menu::isInOrderList(std::string name) {
    for (MenuOption_t opt : order) {
        if (opt.name == name) {
            return true;
        }
    }
    return false;
}

// ---------------------------------------------------------------------------
// CR34L: per-entry icons
// ---------------------------------------------------------------------------
void Menu::setEntryIcon(const std::string& name, int icon, ImVec4 color) {
    std::lock_guard<std::mutex> lck(entryIconMtx);
    EntryIcon e;
    e.icon = icon;
    e.color = color;
    entryIcons[name] = e;
}

void Menu::setEntryIcon(const std::string& name, menuicons::CustomDraw draw, void* ctx, ImVec4 color) {
    std::lock_guard<std::mutex> lck(entryIconMtx);
    EntryIcon e;
    e.custom = draw;
    e.ctx = ctx;
    e.color = color;
    entryIcons[name] = e;
}

void Menu::clearEntryIcon(const std::string& name) {
    std::lock_guard<std::mutex> lck(entryIconMtx);
    entryIcons.erase(name);
}

bool Menu::getEntryIcon(const std::string& name, EntryIcon& out) {
    std::lock_guard<std::mutex> lck(entryIconMtx);
    auto it = entryIcons.find(name);
    if (it == entryIcons.end()) { return false; }
    out = it->second;
    return true;
}

Menu::EntryIcon Menu::lookOf(const std::string& name) {
    EntryIcon e;
    if (getEntryIcon(name, e)) { return e; }
    HeaderLook l = headerLookFor(name);
    e.icon = l.icon;
    e.color = l.color;
    return e;
}

void Menu::drawEntryIcon(const std::string& name, ImDrawList* dl, ImVec2 center, float size) {
    EntryIcon e = lookOf(name);
    ImU32 col = ImGui::ColorConvertFloat4ToU32(e.color);
    if (e.custom) { e.custom(dl, center, size, col, e.ctx); }
    else { menuicons::draw(e.icon, dl, center, size, col); }
}
