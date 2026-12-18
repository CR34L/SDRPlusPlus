#pragma once
#include <gui/widgets/waterfall.h>
#include <gui/widgets/frequency_select.h>
#include <gui/widgets/menu.h>
#include <gui/widgets/side_panel.h>
#include <gui/widgets/control_bar.h>
#include <gui/dialogs/loading_screen.h>
#include <module.h>
#include <gui/main_window.h>
#include <gui/theme_manager.h>

namespace gui {
    SDRPP_EXPORT ImGui::WaterFall waterfall;
    SDRPP_EXPORT FrequencySelect freqSelect;
    SDRPP_EXPORT Menu menu;
    SDRPP_EXPORT ThemeManager themeManager;
    SDRPP_EXPORT MainWindow mainWindow;
    SDRPP_EXPORT SidePanel sidePanel; // CR34L: docked panel right of the waterfall
    SDRPP_EXPORT ControlBar controlBar; // CR34L: controls of the selected VFO under the top bar

    void selectSource(std::string name);
};