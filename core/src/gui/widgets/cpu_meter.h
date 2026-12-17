#pragma once
#include <imgui/imgui.h>

namespace ImGui {
    // S-meter style load bar, 0..100 %: segments coloured green -> yellow -> red,
    // scale ticks below like the SNR meter. Lit segments show the value.
    void CPUMeter(float percent, const ImVec2& size_arg = ImVec2(0, 0));
}
