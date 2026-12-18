#pragma once

// CR34L: floating tuning knob like on a real receiver: outer ring = coarse
// (channel raster), inner knob = fine. Turned by dragging around it or by
// scrolling (two-finger swipe on a touchpad) while hovering it.
namespace jogdial {
    void init();             // load settings from the config (core config must be loaded)
    void draw();             // call once per frame after the main window
    void toggle();
    bool isShown();
    void setShown(bool show);
    // the knob window has the mouse (hovered, or a click/drag began on it):
    // the waterfall below must ignore it
    bool capturesMouse();
}
