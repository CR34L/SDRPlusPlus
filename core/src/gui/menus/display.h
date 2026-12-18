#pragma once

namespace displaymenu {
    void init();
    void checkKeybinds();
    void draw(void* ctx);

    // CR34L: upper limit for UI frames per second, 0 = display rate (vsync)
    extern int maxFps;
}