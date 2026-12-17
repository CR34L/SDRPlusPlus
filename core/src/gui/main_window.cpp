#include <gui/main_window.h>
#include <gui/gui.h>
#include "imgui.h"
#include "imgui_internal.h"
#include <stdio.h>
#include <thread>
#include <complex>
#include <gui/widgets/waterfall.h>
#include <gui/widgets/frequency_select.h>
#include <signal_path/iq_frontend.h>
#include <gui/icons.h>
#include <gui/widgets/bandplan.h>
#include <gui/style.h>
#include <config.h>
#include <signal_path/signal_path.h>
#include <core.h>
#include <gui/menus/source.h>
#include <gui/menus/display.h>
#include <gui/menus/bandplan.h>
#include <gui/menus/sink.h>
#include <gui/menus/vfo_color.h>
#include <gui/menus/module_manager.h>
#include <gui/menus/theme.h>
#include <gui/dialogs/credits.h>
#include <filesystem>
#include <signal_path/source.h>
#include <gui/dialogs/loading_screen.h>
#include <gui/colormaps.h>
#include <gui/widgets/snr_meter.h>
#include <utils/cpu_usage.h>
#include <gui/widgets/cpu_meter.h>
#include <gui/auto_lock.h>
#include <module_com.h>
#include "../../../decoder_modules/radio/src/radio_interface.h"

// CR34L: coloured badges for the selected VFO (mode, bandwidth) in the top bar
static void drawBadge(const char* text, ImVec4 col, float height, const char* tooltip) {
    ImVec2 ts = ImGui::CalcTextSize(text);
    float padX = 7.0f * style::uiScale;
    ImVec2 size(ts.x + 2.0f * padX, height);
    ImVec2 p0 = ImGui::GetCursorScreenPos();
    ImGui::Dummy(size);
    if (tooltip && ImGui::IsItemHovered()) { ImGui::SetTooltip("%s", tooltip); }
    ImDrawList* dl = ImGui::GetWindowDrawList();
    ImVec2 p1(p0.x + size.x, p0.y + size.y);
    float r = 5.0f * style::uiScale;
    dl->AddRectFilled(p0, p1, ImGui::ColorConvertFloat4ToU32(ImVec4(col.x, col.y, col.z, 0.28f)), r);
    dl->AddRect(p0, p1, ImGui::ColorConvertFloat4ToU32(col), r, 0, 1.2f * style::uiScale);
    dl->AddText(ImVec2(p0.x + padX, p0.y + (size.y - ts.y) * 0.5f), ImGui::ColorConvertFloat4ToU32(ImVec4(1, 1, 1, 0.95f)), text);
}

static std::string formatBandwidth(double bw) {
    char buf[32];
    if (bw >= 1e6) { snprintf(buf, sizeof(buf), "%.3g MHz", bw / 1e6); }
    else if (bw >= 1e3) { snprintf(buf, sizeof(buf), "%.4g kHz", bw / 1e3); }
    else { snprintf(buf, sizeof(buf), "%.0f Hz", bw); }
    return buf;
}

// Mode badge text + colour for a VFO: the radio's demodulation mode, otherwise the decoder type
static bool vfoModeBadge(const std::string& vfoName, std::string& text, ImVec4& col) {
    if (vfoName.empty()) { return false; }
    std::string type = core::modComManager.interfaceExists(vfoName) ? core::modComManager.getModuleName(vfoName) : "";
    if (type.empty()) {
        auto it = core::moduleManager.instances.find(vfoName);
        if (it != core::moduleManager.instances.end() && it->second.module.info && it->second.module.info->name) { type = it->second.module.info->name; }
    }
    if (type == "radio") {
        int mode = -1;
        core::modComManager.callInterface(vfoName, RADIO_IFACE_CMD_GET_MODE, NULL, &mode);
        static const char* names[] = { "NFM", "WFM", "AM", "DSB", "USB", "CW", "LSB", "RAW" };
        static const ImVec4 cols[] = {
            ImVec4(0.25f, 0.55f, 0.95f, 1), ImVec4(0.60f, 0.40f, 0.85f, 1), ImVec4(0.93f, 0.53f, 0.13f, 1), ImVec4(0.10f, 0.66f, 0.70f, 1),
            ImVec4(0.18f, 0.68f, 0.38f, 1), ImVec4(0.95f, 0.75f, 0.15f, 1), ImVec4(0.35f, 0.75f, 0.30f, 1), ImVec4(0.55f, 0.55f, 0.55f, 1)
        };
        if (mode < 0 || mode > 7) { return false; }
        text = names[mode];
        col = cols[mode];
        return true;
    }
    static const std::map<std::string, std::pair<const char*, ImVec4>> decoders = {
        { "tetra_demodulator", { "TETRA", ImVec4(0.93f, 0.53f, 0.13f, 1) } },
        { "digital_voice_decoder", { "DMR/P25", ImVec4(0.90f, 0.35f, 0.35f, 1) } },
        { "ism_decoder", { "ISM", ImVec4(0.95f, 0.70f, 0.15f, 1) } },
        { "aprs_decoder", { "APRS", ImVec4(0.30f, 0.80f, 0.55f, 1) } },
        { "pager_decoder", { "PAGER", ImVec4(0.85f, 0.32f, 0.72f, 1) } },
        { "m17_decoder", { "M17", ImVec4(0.90f, 0.35f, 0.35f, 1) } },
        { "meteor_demodulator", { "LRPT", ImVec4(0.35f, 0.75f, 0.95f, 1) } },
    };
    auto d = decoders.find(type);
    if (d != decoders.end()) {
        text = d->second.first;
        col = d->second.second;
        return true;
    }
    if (type.empty()) { return false; }
    text = type;
    for (auto& ch : text) { ch = (ch == '_') ? ' ' : toupper(ch); }
    col = ImVec4(0.55f, 0.55f, 0.55f, 1);
    return true;
}
#include <gui/tuner.h>

void MainWindow::init() {
    LoadingScreen::show("Initializing UI");
    gui::waterfall.init();
    gui::waterfall.setRawFFTSize(fftSize);

    credits::init();

    core::configManager.acquire();
    json menuElements = core::configManager.conf["menuElements"];
    if (core::configManager.conf.contains("menuTab") && core::configManager.conf["menuTab"].is_number_integer()) {
        gui::menu.activeTab = std::clamp<int>(core::configManager.conf["menuTab"], 0, Menu::_TAB_COUNT - 1);
    }
    if (core::configManager.conf.contains("menuTabOverrides") && core::configManager.conf["menuTabOverrides"].is_object()) {
        for (auto& [k, v] : core::configManager.conf["menuTabOverrides"].items()) {
            if (v.is_number_integer()) { gui::menu.tabOverrides[k] = v; }
        }
    }
    std::string modulesDir = core::configManager.conf["modulesDirectory"];
    std::string resourcesDir = core::configManager.conf["resourcesDirectory"];
    core::configManager.release();

    // Assert that directories are absolute
    modulesDir = std::filesystem::absolute(modulesDir).string();
    resourcesDir = std::filesystem::absolute(resourcesDir).string();

    // Load menu elements
    gui::menu.order.clear();
    for (auto& elem : menuElements) {
        if (!elem.contains("name")) {
            flog::error("Menu element is missing name key");
            continue;
        }
        if (!elem["name"].is_string()) {
            flog::error("Menu element name isn't a string");
            continue;
        }
        if (!elem.contains("open")) {
            flog::error("Menu element is missing open key");
            continue;
        }
        if (!elem["open"].is_boolean()) {
            flog::error("Menu element name isn't a string");
            continue;
        }
        Menu::MenuOption_t opt;
        opt.name = elem["name"];
        if (opt.name == "Auto Lock") { opt.name = "Auto Tune"; } // CR34L: renamed, keep its place
        opt.open = elem["open"];
        gui::menu.order.push_back(opt);
    }

    // CR34L: radio controls moved to the control bar; collapse the radio entries in
    // the sidebar once (the user can open them again, that is remembered)
    core::configManager.acquire();
    bool cbChanged = false;
    if (!core::configManager.conf.contains("controlBarIntroduced")) {
        cbChanged = true;
        json& insts = core::configManager.conf["moduleInstances"];
        for (auto& opt : gui::menu.order) {
            if (insts.contains(opt.name) && insts[opt.name].contains("module") && insts[opt.name]["module"] == "radio") { opt.open = false; }
        }
        // the stored order too, it is only rewritten when the menu changes
        for (auto& elem : core::configManager.conf["menuElements"]) {
            if (elem.contains("name") && elem["name"].is_string()) {
                std::string n = elem["name"];
                if (insts.contains(n) && insts[n].contains("module") && insts[n]["module"] == "radio") { elem["open"] = false; }
            }
        }
        core::configManager.conf["controlBarIntroduced"] = true;
    }
    core::configManager.release(cbChanged);

    gui::menu.registerEntry("Source", sourcemenu::draw, NULL);
    gui::menu.registerEntry("Sinks", sinkmenu::draw, NULL);
    gui::menu.registerEntry("Band Plan", bandplanmenu::draw, NULL);
    gui::menu.registerEntry("Display", displaymenu::draw, NULL);
    gui::menu.registerEntry("Theme", thememenu::draw, NULL);
    gui::menu.registerEntry("VFO Color", vfo_color_menu::draw, NULL);
    gui::menu.registerEntry("Module Manager", module_manager_menu::draw, NULL);
    autolock::init();
    if (core::configManager.conf.contains("sidePanelWidth")) {
        gui::sidePanel.setWidth((float)core::configManager.conf["sidePanelWidth"] * style::uiScale);
    }
    gui::menu.registerEntry("Auto Tune", autolock::drawMenu, NULL);
    gui::menu.setEntryIcon("Auto Tune", autolock::drawHeaderIcon, NULL, ImVec4(0.30f, 0.85f, 0.75f, 1.0f));

    gui::freqSelect.init();

    // Set default values for waterfall in case no source init's it
    gui::waterfall.setBandwidth(8000000);
    gui::waterfall.setViewBandwidth(8000000);

    fft_in = (fftwf_complex*)fftwf_malloc(sizeof(fftwf_complex) * fftSize);
    fft_out = (fftwf_complex*)fftwf_malloc(sizeof(fftwf_complex) * fftSize);
    fftwPlan = fftwf_plan_dft_1d(fftSize, fft_in, fft_out, FFTW_FORWARD, FFTW_ESTIMATE);

    sigpath::iqFrontEnd.init(&dummyStream, 8000000, true, 1, false, 1024, 20.0, IQFrontEnd::FFTWindow::NUTTALL, acquireFFTBuffer, releaseFFTBuffer, this);
    sigpath::iqFrontEnd.start();

    vfoCreatedHandler.handler = vfoAddedHandler;
    vfoCreatedHandler.ctx = this;
    sigpath::vfoManager.onVfoCreated.bindHandler(&vfoCreatedHandler);

    flog::info("Loading modules");

    // Load modules from /module directory
    if (std::filesystem::is_directory(modulesDir)) {
        for (const auto& file : std::filesystem::directory_iterator(modulesDir)) {
            std::string path = file.path().generic_string();
            if (file.path().extension().generic_string() != SDRPP_MOD_EXTENTSION) {
                continue;
            }
            if (!file.is_regular_file()) { continue; }
            flog::info("Loading {0}", path);
            LoadingScreen::show("Loading " + file.path().filename().string());
            core::moduleManager.loadModule(path);
        }
    }
    else {
        flog::warn("Module directory {0} does not exist, not loading modules from directory", modulesDir);
    }

    // Read module config
    core::configManager.acquire();
    std::vector<std::string> modules = core::configManager.conf["modules"];
    auto modList = core::configManager.conf["moduleInstances"].items();
    core::configManager.release();

    // Load additional modules specified through config
    for (auto const& path : modules) {
#ifndef __ANDROID__
        std::string apath = std::filesystem::absolute(path).string();
        flog::info("Loading {0}", apath);
        LoadingScreen::show("Loading " + std::filesystem::path(path).filename().string());
        core::moduleManager.loadModule(apath);
#else
        core::moduleManager.loadModule(path);
#endif
    }

    // Create module instances
    for (auto const& [name, _module] : modList) {
        std::string mod = _module["module"];
        bool enabled = _module["enabled"];
        flog::info("Initializing {0} ({1})", name, mod);
        LoadingScreen::show("Initializing " + name + " (" + mod + ")");
        core::moduleManager.createInstance(name, mod);
        if (!enabled) { core::moduleManager.disableInstance(name); }
    }

    // Load color maps
    LoadingScreen::show("Loading color maps");
    flog::info("Loading color maps");
    if (std::filesystem::is_directory(resourcesDir + "/colormaps")) {
        for (const auto& file : std::filesystem::directory_iterator(resourcesDir + "/colormaps")) {
            std::string path = file.path().generic_string();
            LoadingScreen::show("Loading " + file.path().filename().string());
            flog::info("Loading {0}", path);
            if (file.path().extension().generic_string() != ".json") {
                continue;
            }
            if (!file.is_regular_file()) { continue; }
            colormaps::loadMap(path);
        }
    }
    else {
        flog::warn("Color map directory {0} does not exist, not loading modules from directory", modulesDir);
    }

    gui::waterfall.updatePalletteFromArray(colormaps::maps["Turbo"].map, colormaps::maps["Turbo"].entryCount);

    sourcemenu::init();
    sinkmenu::init();
    bandplanmenu::init();
    displaymenu::init();
    vfo_color_menu::init();
    module_manager_menu::init();

    // TODO for 0.2.5
    // Fix gain not updated on startup, soapysdr

    // Update UI settings
    LoadingScreen::show("Loading configuration");
    core::configManager.acquire();
    fftMin = core::configManager.conf["min"];
    fftMax = core::configManager.conf["max"];
    gui::waterfall.setFFTMin(fftMin);
    gui::waterfall.setWaterfallMin(fftMin);
    gui::waterfall.setFFTMax(fftMax);
    gui::waterfall.setWaterfallMax(fftMax);

    double frequency = core::configManager.conf["frequency"];

    showMenu = core::configManager.conf["showMenu"];
    startedWithMenuClosed = !showMenu;

    gui::freqSelect.setFrequency(frequency);
    gui::freqSelect.frequencyChanged = false;
    sigpath::sourceManager.tune(frequency);
    gui::waterfall.setCenterFrequency(frequency);
    bw = 1.0;
    gui::waterfall.vfoFreqChanged = false;
    gui::waterfall.centerFreqMoved = false;
    gui::waterfall.selectFirstVFO();

    menuWidth = core::configManager.conf["menuWidth"];
    newWidth = menuWidth;

    fftHeight = core::configManager.conf["fftHeight"];
    gui::waterfall.setFFTHeight(fftHeight);

    tuningMode = core::configManager.conf["centerTuning"] ? tuner::TUNER_MODE_CENTER : tuner::TUNER_MODE_NORMAL;
    gui::waterfall.VFOMoveSingleClick = (tuningMode == tuner::TUNER_MODE_CENTER);

    core::configManager.release();

    // Correct the offset of all VFOs so that they fit on the screen
    float finalBwHalf = gui::waterfall.getBandwidth() / 2.0;
    for (auto& [_name, _vfo] : gui::waterfall.vfos) {
        if (_vfo->lowerOffset < -finalBwHalf) {
            sigpath::vfoManager.setCenterOffset(_name, (_vfo->bandwidth / 2) - finalBwHalf);
            continue;
        }
        if (_vfo->upperOffset > finalBwHalf) {
            sigpath::vfoManager.setCenterOffset(_name, finalBwHalf - (_vfo->bandwidth / 2));
            continue;
        }
    }

    autostart = core::args["autostart"].b();
    initComplete = true;

    core::moduleManager.doPostInitAll();
}

float* MainWindow::acquireFFTBuffer(void* ctx) {
    return gui::waterfall.getFFTBuffer();
}

void MainWindow::releaseFFTBuffer(void* ctx) {
    gui::waterfall.pushFFT();
}

void MainWindow::vfoAddedHandler(VFOManager::VFO* vfo, void* ctx) {
    MainWindow* _this = (MainWindow*)ctx;
    std::string name = vfo->getName();
    core::configManager.acquire();
    if (!core::configManager.conf["vfoOffsets"].contains(name)) {
        core::configManager.release();
        return;
    }
    double offset = core::configManager.conf["vfoOffsets"][name];
    core::configManager.release();

    double viewBW = gui::waterfall.getViewBandwidth();
    double viewOffset = gui::waterfall.getViewOffset();

    double viewLower = viewOffset - (viewBW / 2.0);
    double viewUpper = viewOffset + (viewBW / 2.0);

    double newOffset = std::clamp<double>(offset, viewLower, viewUpper);

    sigpath::vfoManager.setCenterOffset(name, _this->initComplete ? newOffset : offset);
}

// CR34L: status bar at the bottom: source, sample rate, what tunes the VFO, CPU load
void MainWindow::drawStatusBar(float h) {
    ImGuiWindow* win = ImGui::GetCurrentWindow();
    const ImVec2 wp = win->Pos, ws = win->Size;
    const ImVec2 p0(wp.x, wp.y + ws.y - h), p1(wp.x + ws.x, wp.y + ws.y);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->AddRectFilled(p0, p1, ImGui::GetColorU32(ImGuiCol_MenuBarBg));
    dl->AddLine(p0, ImVec2(p1.x, p0.y), ImGui::GetColorU32(ImGuiCol_Separator));
    const float pad = ImGui::GetStyle().WindowPadding.x;
    const float ty = p0.y + (h - ImGui::GetTextLineHeight()) * 0.5f;
    const ImU32 dim = ImGui::GetColorU32(ImGuiCol_TextDisabled), txt = ImGui::GetColorU32(ImGuiCol_Text);

    // left: source and sample rate, then auto tune
    float x = p0.x + pad;
    auto item = [&](const char* label, const std::string& value, ImU32 vcol) {
        dl->AddText(ImVec2(x, ty), dim, label);
        x += ImGui::CalcTextSize(label).x + 4.0f * style::uiScale;
        dl->AddText(ImVec2(x, ty), vcol, value.c_str());
        x += ImGui::CalcTextSize(value.c_str()).x + 18.0f * style::uiScale;
    };
    std::string src = sigpath::sourceManager.getSelectedName();
    item("Source", src.empty() ? "none" : src, txt);
    char sr[32];
    const double rate = sigpath::iqFrontEnd.getEffectiveSamplerate();
    if (rate >= 1e6) { snprintf(sr, sizeof(sr), "%.3f MS/s", rate / 1e6); }
    else { snprintf(sr, sizeof(sr), "%.0f kS/s", rate / 1e3); }
    item("Rate", sr, txt);
    item("", playing ? "running" : "stopped", playing ? IM_COL32(90, 220, 120, 255) : dim);
    if (!gui::waterfall.selectedVFO.empty()) {
        const autolock::State st = autolock::getState(gui::waterfall.selectedVFO);
        if (st != autolock::STATE_OFF) {
            const char* t = st == autolock::STATE_LOCKED ? "on a signal" : st == autolock::STATE_PAUSED ? "paused (scanner)" : "searching";
            item("Auto tune", t, IM_COL32(77, 217, 191, 255));
        }
    }

    // right: CPU load as a meter
    const float cpuAll = std::clamp(cpu_usage::percent() / cpu_usage::coreCount(), 0.0f, 100.0f);
    const float meterW = 160.0f * style::uiScale;
    char cl[32];
    snprintf(cl, sizeof(cl), "CPU %3.0f%%", cpuAll);
    const float labelW = ImGui::CalcTextSize("CPU 100%").x + 6.0f * style::uiScale;
    const float mx = p1.x - pad - meterW;
    dl->AddText(ImVec2(mx - labelW, ty), txt, cl);
    const float my0 = p0.y + h * 0.3f, my1 = p1.y - h * 0.3f;
    dl->AddRectFilled(ImVec2(mx, my0), ImVec2(mx + meterW, my1), ImGui::GetColorU32(ImGuiCol_FrameBg), 2.0f);
    const ImU32 cc = cpuAll < 50 ? IM_COL32(90, 220, 120, 255) : cpuAll < 80 ? IM_COL32(240, 190, 60, 255) : IM_COL32(235, 80, 70, 255);
    dl->AddRectFilled(ImVec2(mx, my0), ImVec2(mx + meterW * cpuAll / 100.0f, my1), cc, 2.0f);
    if (ImGui::IsMouseHoveringRect(ImVec2(mx - labelW, p0.y), p1)) {
        ImGui::SetTooltip("SDR++ CPU load (incl. child processes): %.0f %% of all %d cores\n= %.0f %% of one core",
                          cpuAll, cpu_usage::coreCount(), cpu_usage::percent());
    }
}

void MainWindow::draw() {
    ImGui::Begin("Main", NULL, WINDOW_FLAGS);
    ImVec4 textCol = ImGui::GetStyleColorVec4(ImGuiCol_Text);

    ImGui::WaterfallVFO* vfo = NULL;
    if (gui::waterfall.selectedVFO != "") {
        vfo = gui::waterfall.vfos[gui::waterfall.selectedVFO];
    }

    // Handle VFO movement
    if (vfo != NULL) {
        if (vfo->centerOffsetChanged) {
            if (tuningMode == tuner::TUNER_MODE_CENTER) {
                tuner::tune(tuner::TUNER_MODE_CENTER, gui::waterfall.selectedVFO, gui::waterfall.getCenterFrequency() + vfo->generalOffset);
            }
            gui::freqSelect.setFrequency(gui::waterfall.getCenterFrequency() + vfo->generalOffset);
            gui::freqSelect.frequencyChanged = false;
            core::configManager.acquire();
            core::configManager.conf["vfoOffsets"][gui::waterfall.selectedVFO] = vfo->generalOffset;
            core::configManager.release(true);
        }
    }

    sigpath::vfoManager.updateFromWaterfall(&gui::waterfall);

    // CR34L: keep the last state for the next start, whoever changed it (menu,
    // scanner, plugins), and bring it back a few frames after start
    restoreSession(vfo);
    saveSession(vfo);

    // Handle selection of another VFO
    if (gui::waterfall.selectedVFOChanged) {
        gui::freqSelect.setFrequency((vfo != NULL) ? (vfo->generalOffset + gui::waterfall.getCenterFrequency()) : gui::waterfall.getCenterFrequency());
        gui::waterfall.selectedVFOChanged = false;
        gui::freqSelect.frequencyChanged = false;
    }

    // Handle change in selected frequency
    if (gui::freqSelect.frequencyChanged) {
        gui::freqSelect.frequencyChanged = false;
        tuner::tune(tuningMode, gui::waterfall.selectedVFO, gui::freqSelect.frequency);
        if (vfo != NULL) {
            vfo->centerOffsetChanged = false;
            vfo->lowerOffsetChanged = false;
            vfo->upperOffsetChanged = false;
        }
        core::configManager.acquire();
        core::configManager.conf["frequency"] = gui::waterfall.getCenterFrequency();
        if (vfo != NULL) {
            core::configManager.conf["vfoOffsets"][gui::waterfall.selectedVFO] = vfo->generalOffset;
        }
        core::configManager.release(true);
    }

    // Handle dragging the frequency scale
    if (gui::waterfall.centerFreqMoved) {
        gui::waterfall.centerFreqMoved = false;
        sigpath::sourceManager.tune(gui::waterfall.getCenterFrequency());
        if (vfo != NULL) {
            gui::freqSelect.setFrequency(gui::waterfall.getCenterFrequency() + vfo->generalOffset);
        }
        else {
            gui::freqSelect.setFrequency(gui::waterfall.getCenterFrequency());
        }
        core::configManager.acquire();
        core::configManager.conf["frequency"] = gui::waterfall.getCenterFrequency();
        core::configManager.release(true);
    }

    int _fftHeight = gui::waterfall.getFFTHeight();
    if (fftHeight != _fftHeight) {
        fftHeight = _fftHeight;
        core::configManager.acquire();
        core::configManager.conf["fftHeight"] = fftHeight;
        core::configManager.release(true);
    }

    // To Bar
    // ImGui::BeginChild("TopBarChild", ImVec2(0, 49.0f * style::uiScale), false, ImGuiWindowFlags_HorizontalScrollbar);
    ImVec2 btnSize(30 * style::uiScale, 30 * style::uiScale);
    ImGui::PushID(ImGui::GetID("sdrpp_menu_btn"));
    if (ImGui::ImageButton(icons::MENU, btnSize, ImVec2(0, 0), ImVec2(1, 1), 5, ImVec4(0, 0, 0, 0), textCol) || ImGui::IsKeyPressed(ImGuiKey_Menu, false)) {
        showMenu = !showMenu;
        core::configManager.acquire();
        core::configManager.conf["showMenu"] = showMenu;
        core::configManager.release(true);
    }
    ImGui::PopID();

    ImGui::SameLine();

    bool tmpPlaySate = playing;
    if (playButtonLocked && !tmpPlaySate) { style::beginDisabled(); }
    if (playing) {
        ImGui::PushID(ImGui::GetID("sdrpp_stop_btn"));
        if (ImGui::ImageButton(icons::STOP, btnSize, ImVec2(0, 0), ImVec2(1, 1), 5, ImVec4(0, 0, 0, 0), textCol) || ImGui::IsKeyPressed(ImGuiKey_End, false)) {
            setPlayState(false);
        }
        ImGui::PopID();
    }
    else { // TODO: Might need to check if there even is a device
        ImGui::PushID(ImGui::GetID("sdrpp_play_btn"));
        if (ImGui::ImageButton(icons::PLAY, btnSize, ImVec2(0, 0), ImVec2(1, 1), 5, ImVec4(0, 0, 0, 0), textCol) || ImGui::IsKeyPressed(ImGuiKey_End, false)) {
            setPlayState(true);
        }
        ImGui::PopID();
    }
    if (playButtonLocked && !tmpPlaySate) { style::endDisabled(); }

    // Handle auto-start
    if (autostart) {
        autostart = false;
        setPlayState(true);
    }

    ImGui::SameLine();
    float origY = ImGui::GetCursorPosY();

    sigpath::sinkManager.showVolumeSlider(gui::waterfall.selectedVFO, "##_sdrpp_main_volume_", 248 * style::uiScale, btnSize.x, 5, true);

    ImGui::SameLine();

    ImGui::SetCursorPosY(origY);
    gui::freqSelect.draw();

    ImGui::SameLine();

    // mode + bandwidth of the selected VFO as badges
    {
        std::string vfoName = gui::waterfall.selectedVFO;
        auto vit = gui::waterfall.vfos.find(vfoName);
        if (vit != gui::waterfall.vfos.end()) {
            float bh = ImGui::GetTextLineHeight() + 8.0f * style::uiScale;
            float y = origY + (btnSize.y + 10.0f * style::uiScale - bh) * 0.5f;
            std::string modeText;
            ImVec4 modeCol;
            if (vfoModeBadge(vfoName, modeText, modeCol)) {
                ImGui::SetCursorPosY(y);
                std::string tip = "VFO: " + vfoName;
                drawBadge(modeText.c_str(), modeCol, bh, tip.c_str());
                ImGui::SameLine(0, 5.0f * style::uiScale);
            }
            ImGui::SetCursorPosY(y);
            std::string bwText = formatBandwidth(vit->second->bandwidth);
            drawBadge(bwText.c_str(), ImVec4(0.45f, 0.60f, 0.80f, 1), bh, "VFO bandwidth");
            ImGui::SameLine(0, 10.0f * style::uiScale);
        }
    }

    // "Add to bookmarks" button: a ribbon with a plus, turns into a green check for a
    // moment after a click so it's clear the frequency was stored
    {
        static double bookmarkedAt = -10.0;
        bool canBm = gui::freqSelect.canBookmark();
        ImVec2 bmSize = ImVec2(btnSize.x + 10.0f * style::uiScale, btnSize.y + 10.0f * style::uiScale);
        ImGui::SetCursorPosY(origY);
        ImVec2 p0 = ImGui::GetCursorScreenPos();
        if (!canBm) { style::beginDisabled(); }
        if (ImGui::InvisibleButton("##sdrpp_add_bookmark", bmSize) && canBm) {
            gui::freqSelect.addBookmark();
            bookmarkedAt = ImGui::GetTime();
        }
        bool hovered = ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled);
        if (!canBm) { style::endDisabled(); }
        if (hovered) {
            ImGui::SetTooltip(canBm ? "Add current frequency to bookmarks" : "Frequency Manager module is not loaded");
        }

        ImDrawList* dl = ImGui::GetWindowDrawList();
        bool justAdded = (ImGui::GetTime() - bookmarkedAt) < 1.5;
        ImVec4 base = justAdded ? ImVec4(0.18f, 0.68f, 0.38f, 1.0f) : textCol;
        if (!canBm) { base.w *= 0.4f; }
        ImU32 col = ImGui::ColorConvertFloat4ToU32(base);
        if (hovered && canBm) {
            dl->AddRectFilled(p0, ImVec2(p0.x + bmSize.x, p0.y + bmSize.y), ImGui::GetColorU32(ImGuiCol_ButtonHovered), 4.0f * style::uiScale);
        }
        float th = 2.0f * style::uiScale;
        float s = btnSize.x;
        ImVec2 o = ImVec2(p0.x + 5.0f * style::uiScale, p0.y + 5.0f * style::uiScale);
        // Ribbon outline
        ImVec2 rib[] = { ImVec2(o.x + s * 0.22f, o.y + s * 0.08f), ImVec2(o.x + s * 0.78f, o.y + s * 0.08f),
                         ImVec2(o.x + s * 0.78f, o.y + s * 0.92f), ImVec2(o.x + s * 0.50f, o.y + s * 0.70f),
                         ImVec2(o.x + s * 0.22f, o.y + s * 0.92f) };
        dl->AddPolyline(rib, 5, col, ImDrawFlags_Closed, th);
        ImVec2 c = ImVec2(o.x + s * 0.5f, o.y + s * 0.38f);
        if (justAdded) {
            dl->AddLine(ImVec2(c.x - s * 0.14f, c.y), ImVec2(c.x - s * 0.03f, c.y + s * 0.11f), col, th);
            dl->AddLine(ImVec2(c.x - s * 0.03f, c.y + s * 0.11f), ImVec2(c.x + s * 0.15f, c.y - s * 0.10f), col, th);
        }
        else {
            dl->AddLine(ImVec2(c.x - s * 0.13f, c.y), ImVec2(c.x + s * 0.13f, c.y), col, th);
            dl->AddLine(ImVec2(c.x, c.y - s * 0.13f), ImVec2(c.x, c.y + s * 0.13f), col, th);
        }
    }

    ImGui::SameLine();

    ImGui::SetCursorPosY(origY);
    if (tuningMode == tuner::TUNER_MODE_CENTER) {
        ImGui::PushID(ImGui::GetID("sdrpp_ena_st_btn"));
        if (ImGui::ImageButton(icons::CENTER_TUNING, btnSize, ImVec2(0, 0), ImVec2(1, 1), 5, ImVec4(0, 0, 0, 0), textCol)) {
            tuningMode = tuner::TUNER_MODE_NORMAL;
            gui::waterfall.VFOMoveSingleClick = false;
            core::configManager.acquire();
            core::configManager.conf["centerTuning"] = false;
            core::configManager.release(true);
        }
        ImGui::PopID();
    }
    else { // TODO: Might need to check if there even is a device
        ImGui::PushID(ImGui::GetID("sdrpp_dis_st_btn"));
        if (ImGui::ImageButton(icons::NORMAL_TUNING, btnSize, ImVec2(0, 0), ImVec2(1, 1), 5, ImVec4(0, 0, 0, 0), textCol)) {
            tuningMode = tuner::TUNER_MODE_CENTER;
            gui::waterfall.VFOMoveSingleClick = true;
            tuner::tune(tuner::TUNER_MODE_CENTER, gui::waterfall.selectedVFO, gui::freqSelect.frequency);
            core::configManager.acquire();
            core::configManager.conf["centerTuning"] = true;
            core::configManager.release(true);
        }
        ImGui::PopID();
    }

    ImGui::SameLine();

    int snrOffset = 87.0f * style::uiScale;
    int snrWidth = std::clamp<int>(ImGui::GetWindowSize().x - ImGui::GetCursorPosX() - snrOffset, 100.0f * style::uiScale, 300.0f * style::uiScale);
    int snrPos = std::max<int>(ImGui::GetWindowSize().x - (snrWidth + snrOffset), ImGui::GetCursorPosX());

    ImGui::SetCursorPosX(snrPos);
    ImGui::SetCursorPosY(origY + (5.0f * style::uiScale));
    ImGui::SetNextItemWidth(snrWidth);
    ImGui::SNRMeter((vfo != NULL) ? gui::waterfall.selectedVFOSNR : 0);

    // Note: this is what makes the vertical size correct, needs to be fixed
    ImGui::SameLine();

    // ImGui::EndChild();

    // Logo button
    ImGui::SetCursorPosX(ImGui::GetWindowSize().x - (48 * style::uiScale));
    ImGui::SetCursorPosY(10.0f * style::uiScale);
    if (ImGui::ImageButton(icons::LOGO, ImVec2(32 * style::uiScale, 32 * style::uiScale), ImVec2(0, 0), ImVec2(1, 1), 0)) {
        showCredits = true;
    }
    if (ImGui::IsMouseDown(ImGuiMouseButton_Left)) {
        showCredits = false;
    }
    if (ImGui::IsKeyPressed(ImGuiKey_Escape)) {
        showCredits = false;
    }

    // Reset waterfall lock
    lockWaterfallControls = showCredits;

    // CR34L: second bar with the selected VFO's controls
    ImGui::SetCursorPosX(ImGui::GetStyle().WindowPadding.x);
    gui::controlBar.draw(ImGui::GetWindowSize().x - 2.0f * ImGui::GetStyle().WindowPadding.x);

    // Handle menu resize
    ImVec2 winSize = ImGui::GetWindowSize();
    ImVec2 mousePos = ImGui::GetMousePos();
    if (!lockWaterfallControls && showMenu) {
        float curY = ImGui::GetCursorPosY();
        bool click = ImGui::IsMouseClicked(ImGuiMouseButton_Left);
        bool down = ImGui::IsMouseDown(ImGuiMouseButton_Left);
        if (grabbingMenu) {
            newWidth = mousePos.x;
            newWidth = std::clamp<float>(newWidth, 250, winSize.x - 250);
            ImGui::GetForegroundDrawList()->AddLine(ImVec2(newWidth, curY), ImVec2(newWidth, winSize.y - 10), ImGui::GetColorU32(ImGuiCol_SeparatorActive));
        }
        if (mousePos.x >= newWidth - (2.0f * style::uiScale) && mousePos.x <= newWidth + (2.0f * style::uiScale) && mousePos.y > curY) {
            ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
            if (click) {
                grabbingMenu = true;
            }
        }
        else {
            ImGui::SetMouseCursor(ImGuiMouseCursor_Arrow);
        }
        if (!down && grabbingMenu) {
            grabbingMenu = false;
            menuWidth = newWidth;
            core::configManager.acquire();
            core::configManager.conf["menuWidth"] = menuWidth;
            core::configManager.release(true);
        }
    }

    // Process menu keybinds
    displaymenu::checkKeybinds();

    // CR34L: room for the status bar at the bottom
    const float statusH = ImGui::GetFrameHeight() + 4.0f * style::uiScale;

    // Left Column
    if (showMenu) {
        ImGui::Columns(3, "WindowColumns", false);
        ImGui::SetColumnWidth(0, menuWidth);
        ImGui::SetColumnWidth(1, std::max<int>(winSize.x - menuWidth - (60.0f * style::uiScale), 100.0f * style::uiScale));
        ImGui::SetColumnWidth(2, 60.0f * style::uiScale);
        ImGui::BeginChild("Left Column", ImVec2(0, -statusH));

        if (gui::menu.draw(firstMenuRender)) {
            core::configManager.acquire();
            json arr = json::array();
            for (int i = 0; i < gui::menu.order.size(); i++) {
                arr[i]["name"] = gui::menu.order[i].name;
                arr[i]["open"] = gui::menu.order[i].open;
            }
            core::configManager.conf["menuElements"] = arr;
            core::configManager.conf["menuTab"] = gui::menu.activeTab;
            json ov = json::object();
            for (auto& [k, v] : gui::menu.tabOverrides) { ov[k] = v; }
            core::configManager.conf["menuTabOverrides"] = ov;

            // Update enabled and disabled modules
            for (auto [_name, inst] : core::moduleManager.instances) {
                if (!core::configManager.conf["moduleInstances"].contains(_name)) { continue; }
                core::configManager.conf["moduleInstances"][_name]["enabled"] = inst.instance->isEnabled();
            }

            core::configManager.release(true);
        }
        if (startedWithMenuClosed) {
            startedWithMenuClosed = false;
        }
        else {
            firstMenuRender = false;
        }

        if (gui::menu.activeTab == Menu::TAB_SYSTEM && ImGui::CollapsingHeader("Debug")) {
            ImGui::Text("Frame time: %.3f ms/frame", ImGui::GetIO().DeltaTime * 1000.0f);
            ImGui::Text("Framerate: %.1f FPS", ImGui::GetIO().Framerate);
            ImGui::Text("CPU: %.0f %% (%.0f %% of %d cores)", cpu_usage::percent(), cpu_usage::percent() / cpu_usage::coreCount(), cpu_usage::coreCount());
            ImGui::Text("Center Frequency: %.0f Hz", gui::waterfall.getCenterFrequency());
            ImGui::Text("ImGui version: %s", ImGui::GetVersion());
            // Hidden in this fork: source name, demo window, Test Bug, Testing something,
            // WF Single Click and Lock Menu Order (the last one stays in the Display menu).

            ImGui::Spacing();
        }

        ImGui::EndChild();
    }
    else {
        // When hiding the menu bar
        ImGui::Columns(3, "WindowColumns", false);
        ImGui::SetColumnWidth(0, 8 * style::uiScale);
        ImGui::SetColumnWidth(1, winSize.x - ((8 + 60) * style::uiScale));
        ImGui::SetColumnWidth(2, 60.0f * style::uiScale);
    }

    // Right Column
    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(0, 0));
    ImGui::NextColumn();
    ImGui::PopStyleVar();

    ImGui::BeginChild("Waterfall", ImVec2(0, -statusH));

    // CR34L: auto-lock VFOs onto transmissions (before drawing, so the VFOs are current)
    autolock::process();

    // CR34L: docked side panel on the right; the waterfall shrinks to make room
    if (gui::sidePanel.anyOpen()) {
        ImVec2 avail = ImGui::GetContentRegionAvail();
        float splitW = 6.0f * style::uiScale;
        float minWf = 300.0f * style::uiScale;
        float pw = std::clamp(gui::sidePanel.getWidth(), 200.0f * style::uiScale, std::max(200.0f * style::uiScale, avail.x - minWf));

        ImGui::BeginChild("##sdrpp_wf_area", ImVec2(avail.x - pw - splitW, avail.y), false);
        gui::waterfall.draw();
        ImGui::EndChild();

        // splitter: drag to resize the panel
        ImGui::SameLine(0, 0);
        ImVec2 sp = ImGui::GetCursorScreenPos();
        ImGui::InvisibleButton("##sdrpp_side_split", ImVec2(splitW, avail.y));
        bool act = ImGui::IsItemActive(), hov = ImGui::IsItemHovered();
        if (act || hov) { ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW); }
        ImGui::GetWindowDrawList()->AddRectFilled(ImVec2(sp.x + splitW * 0.35f, sp.y), ImVec2(sp.x + splitW * 0.65f, sp.y + avail.y),
                                                 ImGui::GetColorU32(act ? ImGuiCol_SeparatorActive : (hov ? ImGuiCol_SeparatorHovered : ImGuiCol_Separator)));
        if (act && ImGui::GetIO().MouseDelta.x != 0.0f) {
            gui::sidePanel.setWidth(std::clamp(pw - ImGui::GetIO().MouseDelta.x, 200.0f * style::uiScale, std::max(200.0f * style::uiScale, avail.x - minWf)));
        }
        if (ImGui::IsItemDeactivated()) {
            core::configManager.acquire();
            core::configManager.conf["sidePanelWidth"] = gui::sidePanel.getWidth() / style::uiScale;
            core::configManager.release(true);
        }

        ImGui::SameLine(0, 0);
        gui::sidePanel.draw(avail.y);
    }
    else {
        gui::waterfall.draw();
    }

    ImGui::EndChild();

    if (!lockWaterfallControls) {
        // Handle arrow keys
        if (vfo != NULL && (gui::waterfall.mouseInFFT || gui::waterfall.mouseInWaterfall)) {
            bool freqChanged = false;
            if (ImGui::IsKeyPressed(ImGuiKey_LeftArrow) && !gui::freqSelect.digitHovered) {
                double nfreq = gui::waterfall.getCenterFrequency() + vfo->generalOffset - vfo->snapInterval;
                nfreq = roundl(nfreq / vfo->snapInterval) * vfo->snapInterval;
                tuner::tune(tuningMode, gui::waterfall.selectedVFO, nfreq);
                freqChanged = true;
            }
            if (ImGui::IsKeyPressed(ImGuiKey_RightArrow) && !gui::freqSelect.digitHovered) {
                double nfreq = gui::waterfall.getCenterFrequency() + vfo->generalOffset + vfo->snapInterval;
                nfreq = roundl(nfreq / vfo->snapInterval) * vfo->snapInterval;
                tuner::tune(tuningMode, gui::waterfall.selectedVFO, nfreq);
                freqChanged = true;
            }
            if (freqChanged) {
                core::configManager.acquire();
                core::configManager.conf["frequency"] = gui::waterfall.getCenterFrequency();
                if (vfo != NULL) {
                    core::configManager.conf["vfoOffsets"][gui::waterfall.selectedVFO] = vfo->generalOffset;
                }
                core::configManager.release(true);
            }
        }

        // Handle scrollwheel
        int wheel = ImGui::GetIO().MouseWheel;
        if (wheel != 0 && (gui::waterfall.mouseInFFT || gui::waterfall.mouseInWaterfall)) {
            double nfreq;
            if (vfo != NULL) {
                // Select factor depending on modifier keys
                double interval;
                if (ImGui::IsKeyDown(ImGuiKey_LeftShift)) {
                    interval = vfo->snapInterval * 10.0;
                }
                else if (ImGui::IsKeyDown(ImGuiKey_LeftAlt)) {
                    interval = vfo->snapInterval * 0.1;
                }
                else {
                    interval = vfo->snapInterval;
                }

                nfreq = gui::waterfall.getCenterFrequency() + vfo->generalOffset + (interval * wheel);
                nfreq = roundl(nfreq / interval) * interval;
            }
            else {
                nfreq = gui::waterfall.getCenterFrequency() - (gui::waterfall.getViewBandwidth() * wheel / 20.0);
            }
            tuner::tune(tuningMode, gui::waterfall.selectedVFO, nfreq);
            gui::freqSelect.setFrequency(nfreq);
            core::configManager.acquire();
            core::configManager.conf["frequency"] = gui::waterfall.getCenterFrequency();
            if (vfo != NULL) {
                core::configManager.conf["vfoOffsets"][gui::waterfall.selectedVFO] = vfo->generalOffset;
            }
            core::configManager.release(true);
        }
    }

    ImGui::NextColumn();
    ImGui::BeginChild("WaterfallControls", ImVec2(0, -statusH));

    ImGui::SetCursorPosX((ImGui::GetWindowSize().x / 2.0) - (ImGui::CalcTextSize("Zoom").x / 2.0));
    ImGui::TextUnformatted("Zoom");
    ImGui::SetCursorPosX((ImGui::GetWindowSize().x / 2.0) - 10 * style::uiScale);
    ImVec2 wfSliderSize(20.0 * style::uiScale, 150.0 * style::uiScale);
    if (ImGui::VSliderFloat("##_7_", wfSliderSize, &bw, 1.0, 0.0, "")) {
        double factor = (double)bw * (double)bw;

        // Map 0.0 -> 1.0 to 1000.0 -> bandwidth
        double wfBw = gui::waterfall.getBandwidth();
        double delta = wfBw - 1000.0;
        double finalBw = std::min<double>(1000.0 + (factor * delta), wfBw);

        gui::waterfall.setViewBandwidth(finalBw);
        if (vfo != NULL) {
            gui::waterfall.setViewOffset(vfo->centerOffset); // center vfo on screen
        }
    }

    ImGui::NewLine();

    ImGui::SetCursorPosX((ImGui::GetWindowSize().x / 2.0) - (ImGui::CalcTextSize("Max").x / 2.0));
    ImGui::TextUnformatted("Max");
    ImGui::SetCursorPosX((ImGui::GetWindowSize().x / 2.0) - 10 * style::uiScale);
    if (ImGui::VSliderFloat("##_8_", wfSliderSize, &fftMax, 0.0, -160.0f, "")) {
        fftMax = std::max<float>(fftMax, fftMin + 10);
        core::configManager.acquire();
        core::configManager.conf["max"] = fftMax;
        core::configManager.release(true);
    }

    ImGui::NewLine();

    ImGui::SetCursorPosX((ImGui::GetWindowSize().x / 2.0) - (ImGui::CalcTextSize("Min").x / 2.0));
    ImGui::TextUnformatted("Min");
    ImGui::SetCursorPosX((ImGui::GetWindowSize().x / 2.0) - 10 * style::uiScale);
    ImGui::SetItemUsingMouseWheel();
    if (ImGui::VSliderFloat("##_9_", wfSliderSize, &fftMin, 0.0, -160.0f, "")) {
        fftMin = std::min<float>(fftMax - 10, fftMin);
        core::configManager.acquire();
        core::configManager.conf["min"] = fftMin;
        core::configManager.release(true);
    }

    ImGui::EndChild();

    gui::waterfall.setFFTMin(fftMin);
    gui::waterfall.setFFTMax(fftMax);
    gui::waterfall.setWaterfallMin(fftMin);
    gui::waterfall.setWaterfallMax(fftMax);

    ImGui::Columns(1);
    drawStatusBar(statusH);

    ImGui::End();

    if (showCredits) {
        credits::show();
    }

    if (demoWindow) {
        ImGui::ShowDemoWindow();
    }
}

void MainWindow::restoreSession(ImGui::WaterfallVFO* vfo) {
    if (sessionRestored || ++sessionFrames < 10) { return; }
    sessionRestored = true;
    core::configManager.acquire();
    float zoom = core::configManager.conf["zoom"];
    double viewOff = core::configManager.conf["viewOffset"];
    bool wasPlaying = core::configManager.conf["playing"];
    core::configManager.release();

    // zoom as the slider maps it: 0..1 squared onto 1 kHz..bandwidth
    double wfBw = gui::waterfall.getBandwidth();
    if (zoom < 1.0f && wfBw > 1000.0) {
        bw = std::clamp<float>(zoom, 0.0f, 1.0f);
        double factor = (double)bw * (double)bw;
        gui::waterfall.setViewBandwidth(std::min<double>(1000.0 + factor * (wfBw - 1000.0), wfBw));
        gui::waterfall.setViewOffset(viewOff);
    }
    if (wasPlaying && !playing) { setPlayState(true); }
}

void MainWindow::saveSession(ImGui::WaterfallVFO* vfo) {
    if (!sessionRestored) { return; }
    auto now = std::chrono::steady_clock::now();
    if (now - lastSessionSave < std::chrono::seconds(1)) { return; }
    lastSessionSave = now;
    const double center = gui::waterfall.getCenterFrequency();
    const double off = vfo ? vfo->generalOffset : 0.0;
    const double viewOff = gui::waterfall.getViewOffset();
    if (center == savedCenter && off == savedOffset && bw == savedZoom && viewOff == savedViewOffset) { return; }
    savedCenter = center;
    savedOffset = off;
    savedZoom = bw;
    savedViewOffset = viewOff;
    core::configManager.acquire();
    core::configManager.conf["frequency"] = center;
    if (vfo) { core::configManager.conf["vfoOffsets"][gui::waterfall.selectedVFO] = off; }
    core::configManager.conf["zoom"] = bw;
    core::configManager.conf["viewOffset"] = viewOff;
    core::configManager.release(true);
}

void MainWindow::setPlayState(bool _playing) {
    if (_playing == playing) { return; }
    if (sessionRestored) {
        core::configManager.acquire();
        core::configManager.conf["playing"] = _playing;
        core::configManager.release(true);
    }
    if (_playing) {
        sigpath::iqFrontEnd.flushInputBuffer();
        sigpath::sourceManager.start();
        sigpath::sourceManager.tune(gui::waterfall.getCenterFrequency());
        playing = true;
        onPlayStateChange.emit(true);
    }
    else {
        playing = false;
        onPlayStateChange.emit(false);
        sigpath::sourceManager.stop();
        sigpath::iqFrontEnd.flushInputBuffer();
    }
}

void MainWindow::setViewBandwidthSlider(float bandwidth) {
    bw = bandwidth;
}

bool MainWindow::sdrIsRunning() {
    return playing;
}

bool MainWindow::isPlaying() {
    return playing;
}

void MainWindow::setFirstMenuRender() {
    firstMenuRender = true;
}