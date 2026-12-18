#pragma once
#include <imgui.h>
#include <string>
#include <module.h>

namespace style {
    SDRPP_EXPORT ImFont* baseFont;
    SDRPP_EXPORT ImFont* bigFont;
    SDRPP_EXPORT ImFont* hugeFont;
    SDRPP_EXPORT ImFont* smallFont;  // option subtitles (SmGui::Hint)
    SDRPP_EXPORT ImFont* headerFont; // sidebar section headers
    SDRPP_EXPORT float uiScale;
    SDRPP_EXPORT float fontScale;  // CR34L: text size on top of uiScale (Display > Font Size)

    bool setDefaultStyle(std::string resDir);
    bool loadFonts(std::string resDir);
    void beginDisabled();
    void endDisabled();
    void testtt();
}

namespace ImGui {
    void LeftLabel(const char* text);
    void FillWidth();
}