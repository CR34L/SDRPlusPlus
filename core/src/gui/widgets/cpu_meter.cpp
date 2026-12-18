#include <gui/widgets/cpu_meter.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <gui/style.h>

#ifndef IMGUI_DEFINE_MATH_OPERATORS
#define IMGUI_DEFINE_MATH_OPERATORS
#endif
#include <imgui/imgui_internal.h>

namespace ImGui {
    // green (0 %) -> yellow (50 %) -> red (100 %)
    static ImVec4 loadColor(float f) {
        f = std::clamp(f, 0.0f, 1.0f);
        if (f < 0.5f) {
            float t = f / 0.5f;
            return ImVec4(0.15f + 0.80f * t, 0.80f, 0.25f - 0.10f * t, 1.0f);
        }
        float t = (f - 0.5f) / 0.5f;
        return ImVec4(0.95f, 0.80f - 0.58f * t, 0.15f, 1.0f);
    }

    void CPUMeter(float percent, const ImVec2& size_arg) {
        ImGuiWindow* window = GetCurrentWindow();
        ImGuiStyle& style = GImGui->Style;

        ImVec2 min = window->DC.CursorPos;
        ImVec2 size = CalcItemSize(size_arg, CalcItemWidth(), 26);
        ImRect bb(min, min + size);

        ImU32 text = ImGui::GetColorU32(ImGuiCol_Text);

        ItemSize(size, style.FramePadding.y);
        if (!ItemAdd(bb, 0)) { return; }

        float val = std::clamp<float>(percent, 0.0f, 100.0f);
        float barH = 10.0f * style::uiScale;
        ImDrawList* dl = window->DrawList;

        // segments: unlit ones dimmed, lit ones full colour
        const int SEG = 25;
        float gap = std::max(1.0f, 1.0f * style::uiScale);
        float segW = (size.x - (SEG - 1) * gap) / SEG;
        for (int i = 0; i < SEG; i++) {
            float x0 = min.x + i * (segW + gap);
            float segStart = (float)i / SEG * 100.0f;
            ImVec4 c = loadColor(((float)i + 0.5f) / SEG);
            bool lit = val > segStart + 0.01f;
            c.w = lit ? 1.0f : 0.18f;
            dl->AddRectFilled(ImVec2(roundf(x0), min.y + 1), ImVec2(roundf(x0 + segW), min.y + barH - 1), ImGui::ColorConvertFloat4ToU32(c));
        }

        // baseline, ticks every 5 % (longer every 25 %), labels 0/25/50/75/100
        dl->AddLine(min + ImVec2(0, barH - 1), min + ImVec2(size.x + 1, barH - 1), text, style::uiScale);
        char buf[16];
        for (int i = 0; i <= 20; i++) {
            float x = roundf((float)i * size.x / 20.0f);
            bool major = (i % 5 == 0);
            dl->AddLine(min + ImVec2(x, barH - 1), min + ImVec2(x, barH - 1 + (major ? 5.0f : 2.5f) * style::uiScale), text, style::uiScale);
            if (major) {
                snprintf(buf, sizeof(buf), "%d", i * 5);
                ImVec2 sz = ImGui::CalcTextSize(buf);
                float tx = std::clamp(x - sz.x * 0.5f + 1.0f, 0.0f, size.x + 1.0f - sz.x);
                dl->AddText(min + ImVec2(roundf(tx), 16.0f * style::uiScale), text, buf);
            }
        }
    }
}
