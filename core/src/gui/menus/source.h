#pragma once

namespace sourcemenu {
    void init();
    void draw(void* ctx);
    // CR34L: compact upconverter / offset choice, for the receiver block of the radio panel
    void drawUpconverter();
}