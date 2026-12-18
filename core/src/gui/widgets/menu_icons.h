#pragma once
#include <imgui.h>

// CR34L: vector icons used for sidebar headers and VFO labels. Modules can pick
// one of these for their menu entry (gui::menu.setEntryIcon) or draw their own.
namespace menuicons {
    enum Icon {
        ANTENNA, SPEAKER, RADIO, BOOKMARK, SCANNER, RECORD, DECODE, TOWER,
        SATELLITE, EYE, PALETTE, MAP, GEAR, LINK, CHART, PUZZLE, LOCK,
        THERMOMETER, PAGER, MAP_PIN, HANDHELD, PLANE, SHIP, KEYPAD,
        _ICON_COUNT
    };

    // custom icon: draw into a box of edge length `size` centred on `center`
    typedef void (*CustomDraw)(ImDrawList* dl, ImVec2 center, float size, ImU32 color, void* ctx);

    void draw(int icon, ImDrawList* dl, ImVec2 center, float size, ImU32 color);
    // radar for scanner and auto tune: still when idle; a rotating sweep while
    // searching; plus a pulse ring while on a signal
    void drawRadar(ImDrawList* dl, ImVec2 center, float size, ImU32 color, bool searching, bool onSignal);
}
