#include <gui/main_window.h>
#include <gui/gui.h>
#include "imgui.h"
#include "imgui_internal.h"
#include <stdio.h>
#include <thread>
#include <complex>
#include <gui/widgets/waterfall.h>
#include <gui/widgets/frequency_select.h>
#include <gui/widgets/jog_dial.h>
#include <signal_path/iq_frontend.h>
#include <gui/icons.h>
#include <gui/widgets/bandplan.h>
#include <gui/style.h>
#include <version.h>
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
        { "tone_decoder", { "TONES", ImVec4(0.95f, 0.70f, 0.15f, 1) } },
        { "cw_decoder", { "CW", ImVec4(0.95f, 0.70f, 0.15f, 1) } },
        { "acars_decoder", { "ACARS", ImVec4(0.35f, 0.75f, 0.95f, 1) } },
        { "vdl2_decoder", { "VDL2", ImVec4(0.35f, 0.75f, 0.95f, 1) } },
        { "adsb_decoder", { "ADS-B", ImVec4(0.35f, 0.75f, 0.95f, 1) } },
        { "ais_decoder", { "AIS", ImVec4(0.30f, 0.55f, 0.95f, 1) } },
        { "dab_decoder", { "DAB", ImVec4(0.30f, 0.80f, 0.75f, 1) } },
        { "kg_sstv_decoder", { "SSTV", ImVec4(0.60f, 0.40f, 0.85f, 1) } },
        { "weather_sat_decoder", { "HRPT", ImVec4(0.35f, 0.75f, 0.95f, 1) } },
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

    jogdial::init();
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

// CR34L: quick band jump (top bar). A band: range, where the VFO goes, mode, bandwidth.
namespace bandjump {
    struct Band {
        const char* group;
        const char* name;
        double lo, hi, def;
        int mode;      // RADIO_IFACE_MODE_*
        float bw;
    };
    enum { NFM = RADIO_IFACE_MODE_NFM, WFM = RADIO_IFACE_MODE_WFM, AM = RADIO_IFACE_MODE_AM, USB = RADIO_IFACE_MODE_USB, LSB = RADIO_IFACE_MODE_LSB, RAW = RADIO_IFACE_MODE_RAW };
    static const Band BANDS[] = {
        // amateur radio
        { "Ham", "160m", 1.810e6, 2.000e6, 1.840e6, LSB, 2800 },
        { "Ham", "80m", 3.500e6, 3.800e6, 3.650e6, LSB, 2800 },
        { "Ham", "60m", 5.3515e6, 5.3665e6, 5.357e6, USB, 2800 },
        { "Ham", "40m", 7.000e6, 7.200e6, 7.100e6, LSB, 2800 },
        { "Ham", "30m", 10.100e6, 10.150e6, 10.120e6, USB, 2800 },
        { "Ham", "20m", 14.000e6, 14.350e6, 14.200e6, USB, 2800 },
        { "Ham", "17m", 18.068e6, 18.168e6, 18.130e6, USB, 2800 },
        { "Ham", "15m", 21.000e6, 21.450e6, 21.250e6, USB, 2800 },
        { "Ham", "12m", 24.890e6, 24.990e6, 24.940e6, USB, 2800 },
        { "Ham", "10m", 28.000e6, 29.700e6, 29.600e6, NFM, 12500 },
        { "Ham", "6m", 50.000e6, 52.000e6, 50.150e6, USB, 2800 },
        { "Ham", "4m", 70.000e6, 70.500e6, 70.450e6, NFM, 12500 },
        { "Ham", "2m", 144.000e6, 146.000e6, 145.500e6, NFM, 12500 },
        { "Ham", "70cm", 430.000e6, 440.000e6, 433.500e6, NFM, 12500 },
        { "Ham", "23cm", 1240.000e6, 1300.000e6, 1297.500e6, NFM, 12500 },
        // license free
        { "CB / PMR", "CB 11m", 26.565e6, 27.405e6, 27.185e6, NFM, 10000 },
        { "CB / PMR", "Freenet", 149.025e6, 149.1125e6, 149.0375e6, NFM, 12500 },
        { "CB / PMR", "PMR446", 446.000e6, 446.200e6, 446.00625e6, NFM, 12500 },
        { "CB / PMR", "ISM 433", 433.050e6, 434.790e6, 433.920e6, NFM, 25000 },
        { "CB / PMR", "SRD 868", 863.000e6, 870.000e6, 868.300e6, NFM, 25000 },
        // aviation
        { "Air", "Airband", 118.000e6, 137.000e6, 121.500e6, AM, 8000 },
        { "Air", "NAV (VOR/ILS)", 108.000e6, 118.000e6, 113.000e6, AM, 10000 },
        { "Air", "ACARS", 131.400e6, 132.000e6, 131.725e6, AM, 8000 },
        { "Air", "VDL2", 136.700e6, 137.000e6, 136.975e6, RAW, 25000 },
        { "Air", "MIL air", 225.000e6, 400.000e6, 243.000e6, AM, 8000 },
        { "Air", "ADS-B 1090", 1089.000e6, 1091.000e6, 1090.000e6, RAW, 2000000 },
        // maritime
        { "Marine", "Marine VHF", 156.000e6, 162.050e6, 156.800e6, NFM, 12500 },
        { "Marine", "AIS", 161.950e6, 162.050e6, 162.000e6, RAW, 62500 },
        // satellites
        { "Sat", "Weather sat (APT/LRPT)", 137.000e6, 138.000e6, 137.100e6, NFM, 38000 },
        { "Sat", "ISS / 2m sats", 145.800e6, 146.000e6, 145.800e6, NFM, 12500 },
        { "Sat", "70cm sats", 435.000e6, 438.000e6, 436.795e6, NFM, 12500 },
        { "Sat", "NOAA HRPT (L band)", 1698.000e6, 1708.000e6, 1702.500e6, RAW, 2000000 },
        // broadcast
        { "Broadcast", "Longwave", 0.148e6, 0.283e6, 0.153e6, AM, 8000 },
        { "Broadcast", "Mediumwave", 0.526e6, 1.606e6, 1.008e6, AM, 8000 },
        { "Broadcast", "SW 49m", 5.900e6, 6.200e6, 6.070e6, AM, 8000 },
        { "Broadcast", "SW 41m", 7.200e6, 7.450e6, 7.300e6, AM, 8000 },
        { "Broadcast", "SW 31m", 9.400e6, 9.900e6, 9.600e6, AM, 8000 },
        { "Broadcast", "SW 25m", 11.600e6, 12.100e6, 11.800e6, AM, 8000 },
        { "Broadcast", "SW 19m", 15.100e6, 15.800e6, 15.400e6, AM, 8000 },
        { "Broadcast", "SW 16m", 17.480e6, 17.900e6, 17.700e6, AM, 8000 },
        { "Broadcast", "SW 13m", 21.450e6, 21.850e6, 21.600e6, AM, 8000 },
        { "Broadcast", "FM radio", 87.500e6, 108.000e6, 100.000e6, WFM, 150000 },
        { "Broadcast", "DAB", 174.000e6, 240.000e6, 178.352e6, RAW, 1536000 },
    };
    static const int COUNT = sizeof(BANDS) / sizeof(BANDS[0]);
    static const char* GROUPS[] = { "Ham", "CB / PMR", "Air", "Marine", "Sat", "Broadcast" };

    static const Band* find(const char* name) {
        for (int i = 0; i < COUNT; i++) { if (!strcmp(BANDS[i].name, name)) { return &BANDS[i]; } }
        return nullptr;
    }

    static double vfoFreq() {
        double f = gui::waterfall.getCenterFrequency();
        if (!gui::waterfall.selectedVFO.empty()) { f += sigpath::vfoManager.getOffset(gui::waterfall.selectedVFO); }
        return f;
    }

    static bool inside(const Band& b) {
        const double f = vfoFreq();
        return f >= b.lo && f <= b.hi;
    }

    static void jump(const Band& b) {
        const std::string vfo = gui::waterfall.selectedVFO;
        if (vfo.empty()) { return; }
        // mode and bandwidth when the VFO is a radio
        if (core::modComManager.interfaceExists(vfo) && core::modComManager.getModuleName(vfo) == "radio") {
            int mode = b.mode;
            float bw = b.bw;
            core::modComManager.callInterface(vfo, RADIO_IFACE_CMD_SET_MODE, &mode, NULL);
            if (b.mode != RADIO_IFACE_MODE_RAW) { core::modComManager.callInterface(vfo, RADIO_IFACE_CMD_SET_BANDWIDTH, &bw, NULL); }
        }
        // a band that fits the receiver is shown whole, centred; wider ones from the VFO
        const double span = b.hi - b.lo, rxBw = gui::waterfall.getBandwidth();
        if (span > 0 && rxBw > 0 && span * 1.1 < rxBw) {
            const double center = (b.lo + b.hi) / 2.0;
            const double viewBw = std::max(span * 1.1, 20000.0);
            gui::waterfall.setCenterFrequency(center);
            sigpath::sourceManager.tune(center);
            gui::waterfall.setViewBandwidth(viewBw);
            gui::waterfall.setViewOffset(0);
            gui::mainWindow.setViewBandwidthSlider((float)sqrt(std::max(0.0, (viewBw - 1000.0) / (rxBw - 1000.0))));
            tuner::normalTuning(vfo, b.def);
        }
        else {
            tuner::tune(tuner::TUNER_MODE_CENTER, vfo, b.def);
            gui::waterfall.setViewBandwidth(rxBw);
            gui::waterfall.setViewOffset(0);
            gui::mainWindow.setViewBandwidthSlider(1.0f);
        }
        gui::freqSelect.setFrequency(b.def);
        core::configManager.acquire();
        core::configManager.conf["frequency"] = gui::waterfall.getCenterFrequency();
        core::configManager.conf["vfoOffsets"][vfo] = sigpath::vfoManager.getOffset(vfo);
        core::configManager.release(true);
    }

    static std::string tip(const Band& b) {
        char t[320];
        snprintf(t, sizeof(t), "%s: %.4f - %.4f MHz, VFO to %.4f MHz", b.name, b.lo / 1e6, b.hi / 1e6, b.def / 1e6);
        std::string s = t;
        if (b.hi < 24e6 && sigpath::sourceManager.getTuningOffset() == 0 && sigpath::sourceManager.getSelectedName() == "RTL-SDR") {
            s += "\nBelow 24 MHz an RTL-SDR needs an upconverter (Radio panel: Upconverter) or direct sampling.\n"
                 "Unter 24 MHz braucht ein RTL-SDR einen Upconverter (Radio-Panel: Upconverter) oder Direct Sampling.";
        }
        return s;
    }

    // the bands of one group as menu items
    static void groupItems(const char* group) {
        for (int i = 0; i < COUNT; i++) {
            const Band& b = BANDS[i];
            if (strcmp(b.group, group)) { continue; }
            if (ImGui::MenuItem(b.name, NULL, inside(b))) { jump(b); }
            if (ImGui::IsItemHovered()) { ImGui::SetTooltip("%s", tip(b).c_str()); }
        }
    }

    // a quick button; highlighted while the VFO is inside the band
    static void button(const char* label, const Band& b, float h) {
        const bool on = inside(b);
        if (on) { ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.20f, 0.45f, 0.75f, 1.0f)); }
        if (ImGui::Button((std::string(label) + "##bj_" + b.name).c_str(), ImVec2(0, h))) { jump(b); }
        if (on) { ImGui::PopStyleColor(); }
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip("%s", tip(b).c_str()); }
    }

    // small down triangle at the right end of the last button (the font has no arrow glyph)
    static void arrow() {
        const ImVec2 mn = ImGui::GetItemRectMin(), mx = ImGui::GetItemRectMax();
        const float r = 3.5f * style::uiScale, cx = mx.x - ImGui::GetStyle().FramePadding.x - r, cy = (mn.y + mx.y) * 0.5f;
        ImGui::GetWindowDrawList()->AddTriangleFilled(ImVec2(cx - r, cy - r * 0.6f), ImVec2(cx + r, cy - r * 0.6f), ImVec2(cx, cy + r * 0.7f), ImGui::GetColorU32(ImGuiCol_Text));
    }

    static void groupButton(const char* label, const char* group, float h) {
        bool on = false;
        for (int i = 0; i < COUNT; i++) { if (!strcmp(BANDS[i].group, group) && inside(BANDS[i])) { on = true; } }
        if (on) { ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.20f, 0.45f, 0.75f, 1.0f)); }
        const std::string id = std::string("##bj_pop_") + group;
        if (ImGui::Button((std::string(label) + "    " + id).c_str(), ImVec2(0, h))) { ImGui::OpenPopup(id.c_str()); }
        arrow();
        if (on) { ImGui::PopStyleColor(); }
        if (ImGui::BeginPopup(id.c_str())) {
            groupItems(group);
            ImGui::EndPopup();
        }
    }

    // the row in the top bar; stops before `maxX` (window coordinates)
    static void draw(float h, float maxX) {
        if (gui::waterfall.selectedVFO.empty()) { return; }
        const float gap = 4.0f * style::uiScale;
        struct Q { const char* label; const char* band; const char* group; };
        static const Q quick[] = { { "2m", "2m", nullptr }, { "70cm", "70cm", nullptr }, { "CB 11m", "CB 11m", nullptr },
                                   { "Air", "Airband", nullptr }, { "Marine", "Marine VHF", nullptr },
                                   { "Ham", nullptr, "Ham" }, { "Sat", nullptr, "Sat" }, { "Bands", nullptr, "" } };
        const ImGuiStyle& st = ImGui::GetStyle();
        // the "Bands" menu (last entry) reaches every band, so it always keeps its place
        const float allW = ImGui::CalcTextSize("Bands    ").x + st.FramePadding.x * 2;
        for (const Q& q : quick) {
            const bool last = !q.band && !q.group[0];
            const float w = ImGui::CalcTextSize(q.label).x + st.FramePadding.x * 2 + (q.band ? 0 : ImGui::CalcTextSize("    ").x);
            if (!last && ImGui::GetCursorPosX() + w + gap + allW > maxX) { continue; }
            if (q.band) {
                const Band* b = find(q.band);
                if (b) { button(q.label, *b, h); }
            }
            else if (q.group[0]) { groupButton(q.label, q.group, h); }
            else {
                // every band, by group
                if (ImGui::Button("Bands    ##bj_all", ImVec2(0, h))) { ImGui::OpenPopup("##bj_all_pop"); }
                arrow();
                if (ImGui::IsItemHovered()) { ImGui::SetTooltip("All bands / Alle Bänder"); }
                if (ImGui::BeginPopup("##bj_all_pop")) {
                    for (const char* g : GROUPS) {
                        if (ImGui::BeginMenu(g)) {
                            groupItems(g);
                            ImGui::EndMenu();
                        }
                    }
                    ImGui::EndPopup();
                }
            }
            ImGui::SameLine(0, gap);
        }
    }
}

// CR34L: status bar at the bottom, as tall as the top bar: sections with a small caption
// over the value (source, rate, state, VFO, auto tune), the S-meter (SNR of the selected
// VFO with scale and peak hold) and the CPU load on the right.
void MainWindow::drawStatusBar(float h) {
    ImGuiWindow* win = ImGui::GetCurrentWindow();
    const ImVec2 wp = win->Pos, ws = win->Size;
    const ImVec2 p0(wp.x, wp.y + ws.y - h), p1(wp.x + ws.x, wp.y + ws.y);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->AddRectFilled(p0, p1, ImGui::GetColorU32(ImGuiCol_MenuBarBg));
    dl->AddLine(p0, ImVec2(p1.x, p0.y), ImGui::GetColorU32(ImGuiCol_Separator));

    const float sc = style::uiScale;
    const float pad = ImGui::GetStyle().WindowPadding.x;
    const ImU32 dim = ImGui::GetColorU32(ImGuiCol_TextDisabled), txt = ImGui::GetColorU32(ImGuiCol_Text);
    const ImU32 sepCol = ImGui::GetColorU32(ImGuiCol_Separator);
    ImFont* small = style::smallFont ? style::smallFont : ImGui::GetFont();
    ImFont* base = ImGui::GetFont();
    const float capH = small->FontSize, valH = base->FontSize;
    const float capY = p0.y + (h - capH - valH - 2.0f * sc) * 0.5f;  // caption + value, centred
    const float valY = capY + capH + 2.0f * sc;

    // ---- right side first, so the left sections know where to stop ----
    // CPU: number like Activity Monitor (100 % = one core), bar = share of all cores
    const float cpuOne = cpu_usage::percent();
    const float cpuAll = std::clamp(cpuOne / cpu_usage::coreCount(), 0.0f, 100.0f);
    const float cpuW = 110.0f * sc;
    const float cpuX = p1.x - pad - cpuW;
    {
        char v[32];
        snprintf(v, sizeof(v), "%.0f %%", cpuOne);
        dl->AddText(small, capH, ImVec2(cpuX, capY), dim, "CPU");
        dl->AddText(base, valH, ImVec2(cpuX, valY), txt, v);
        const float bx = cpuX + 46.0f * sc, by0 = valY + valH * 0.2f, by1 = valY + valH * 0.85f;
        dl->AddRectFilled(ImVec2(bx, by0), ImVec2(cpuX + cpuW, by1), ImGui::GetColorU32(ImGuiCol_FrameBg), 2.0f * sc);
        const ImU32 cc = cpuAll < 50 ? IM_COL32(90, 220, 120, 255) : cpuAll < 80 ? IM_COL32(240, 190, 60, 255) : IM_COL32(235, 80, 70, 255);
        dl->AddRectFilled(ImVec2(bx, by0), ImVec2(bx + (cpuX + cpuW - bx) * cpuAll / 100.0f, by1), cc, 2.0f * sc);
        if (ImGui::IsMouseHoveringRect(ImVec2(cpuX - 6.0f * sc, p0.y), p1)) {
            ImGui::SetTooltip("SDR++ CPU load (incl. child processes): %.0f %%, counted like Activity Monitor (100 %% = one core).\n"
                              "The bar shows the share of all %d cores: %.0f %%.",
                              cpuOne, cpu_usage::coreCount(), cpuAll);
        }
    }
    const float cpuSepX = cpuX - 14.0f * sc;
    dl->AddLine(ImVec2(cpuSepX, p0.y + h * 0.2f), ImVec2(cpuSepX, p1.y - h * 0.2f), sepCol);

    // S-meter: SNR of the selected VFO, 0..90 dB, scale every 10 dB, peak hold
    const bool hasVfo = !gui::waterfall.selectedVFO.empty();
    const float snr = hasVfo ? std::clamp(gui::waterfall.selectedVFOSNR, 0.0f, 90.0f) : 0.0f;
    static float peak = 0.0f;
    static double peakT = 0.0;
    const double now = ImGui::GetTime();
    if (snr >= peak) { peak = snr; peakT = now; }
    else if (now - peakT > 1.5) { peak = std::max(snr, peak - 20.0f * ImGui::GetIO().DeltaTime); }
    const float meterW = std::clamp((p1.x - p0.x) * 0.22f, 180.0f * sc, 380.0f * sc);
    const float valueW = ImGui::CalcTextSize("00 dB").x + 22.0f * sc;
    const float meterX1 = cpuSepX - 14.0f * sc - valueW;
    const float meterX0 = meterX1 - meterW;
    float leftLimit = p1.x;  // where the left sections must end
    if (meterX0 > p0.x + 300.0f * sc) {
        leftLimit = meterX0 - 40.0f * sc;
        dl->AddText(small, capH, ImVec2(meterX0 - 34.0f * sc, capY), dim, "SNR");
        // bar
        const float by0 = capY + 1.0f * sc, by1 = by0 + 9.0f * sc;
        dl->AddRectFilled(ImVec2(meterX0, by0), ImVec2(meterX1, by1), ImGui::GetColorU32(ImGuiCol_FrameBg), 2.0f * sc);
        if (hasVfo) {
            dl->AddRectFilled(ImVec2(meterX0, by0), ImVec2(meterX0 + meterW * snr / 90.0f, by1), IM_COL32(0, 136, 255, 255), 2.0f * sc);
            const float px = roundf(meterX0 + meterW * peak / 90.0f);
            dl->AddLine(ImVec2(px, by0 - 1.0f * sc), ImVec2(px, by1 + 1.0f * sc), IM_COL32(255, 210, 80, 255), 2.0f * sc);
        }
        // scale
        for (int i = 0; i <= 9; i++) {
            const float tx = roundf(meterX0 + meterW * i / 9.0f);
            dl->AddLine(ImVec2(tx, by1), ImVec2(tx, by1 + 4.0f * sc), dim, sc);
            char t[8];
            snprintf(t, sizeof(t), "%d", i * 10);
            const float tw = small->CalcTextSizeA(capH, FLT_MAX, 0.0f, t).x;
            dl->AddText(small, capH, ImVec2(tx - tw * 0.5f, by1 + 5.0f * sc), dim, t);
        }
        // value
        char v[16];
        if (hasVfo) { snprintf(v, sizeof(v), "%.0f dB", snr); }
        else { snprintf(v, sizeof(v), "-- dB"); }
        dl->AddText(base, valH, ImVec2(meterX1 + 18.0f * sc, p0.y + (h - valH) * 0.5f), hasVfo ? txt : dim, v);
        if (ImGui::IsMouseHoveringRect(ImVec2(meterX0 - 36.0f * sc, p0.y), ImVec2(cpuSepX, p1.y))) {
            if (hasVfo) { ImGui::SetTooltip("Signal-to-noise ratio of the selected VFO '%s': %.1f dB (peak %.0f dB), scale 0-90 dB", gui::waterfall.selectedVFO.c_str(), gui::waterfall.selectedVFOSNR, peak); }
            else { ImGui::SetTooltip("Signal-to-noise ratio: no VFO selected"); }
        }
        dl->AddLine(ImVec2(meterX0 - 44.0f * sc, p0.y + h * 0.2f), ImVec2(meterX0 - 44.0f * sc, p1.y - h * 0.2f), sepCol);
    }

    // ---- left: sections with caption over value, dropped when there is no room ----
    float x = p0.x + pad + 4.0f * sc;
    auto section = [&](const char* caption, const std::string& value, ImU32 vcol) {
        const float w = std::max(small->CalcTextSizeA(capH, FLT_MAX, 0.0f, caption).x, ImGui::CalcTextSize(value.c_str()).x);
        if (x + w > leftLimit) { return; }
        dl->AddText(small, capH, ImVec2(x, capY), dim, caption);
        dl->AddText(base, valH, ImVec2(x, valY), vcol, value.c_str());
        x += w + 14.0f * sc;
        dl->AddLine(ImVec2(x, p0.y + h * 0.2f), ImVec2(x, p1.y - h * 0.2f), sepCol);
        x += 14.0f * sc;
    };
    std::string src = sigpath::sourceManager.getSelectedName();
    section("Source", src.empty() ? "none" : src, txt);
    {
        // e.g. "v1.3.2 Intel  Dec 18 2026"; the platform part is the last word of BUILD_PLATFORM_STR
        std::string plat = BUILD_PLATFORM_STR;
        const size_t sp = plat.rfind(' ');
        if (sp != std::string::npos) { plat = plat.substr(sp + 1); }
        section("Version", std::string("v" VERSION_STR " ") + plat + "  " + __DATE__, txt);
    }
    section("State", playing ? "running" : "stopped", playing ? IM_COL32(90, 220, 120, 255) : dim);
    char sr[32];
    const double rate = sigpath::iqFrontEnd.getEffectiveSamplerate();
    if (rate >= 1e6) { snprintf(sr, sizeof(sr), "%.3f MS/s", rate / 1e6); }
    else { snprintf(sr, sizeof(sr), "%.0f kS/s", rate / 1e3); }
    section("Sample rate", sr, txt);
    if (hasVfo) {
        std::string v = gui::waterfall.selectedVFO;
        auto it = gui::waterfall.vfos.find(gui::waterfall.selectedVFO);
        if (it != gui::waterfall.vfos.end()) {
            char bw[32];
            const double b = it->second->bandwidth;
            if (b >= 1e3) { snprintf(bw, sizeof(bw), "  %.1f kHz", b / 1e3); }
            else { snprintf(bw, sizeof(bw), "  %.0f Hz", b); }
            v += bw;
        }
        section("VFO", v, txt);
        const autolock::State st = autolock::getState(gui::waterfall.selectedVFO);
        if (st != autolock::STATE_OFF) {
            const char* t = st == autolock::STATE_LOCKED ? "on a signal" : st == autolock::STATE_PAUSED ? "paused (scanner)" : "searching";
            section("Auto tune", t, IM_COL32(77, 217, 191, 255));
        }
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
            // CR34L: a frequency converter (upconverter, LNB) in use
            const double conv = sigpath::sourceManager.getTuningOffset();
            if (conv != 0.0) {
                ImGui::SameLine(0, 5.0f * style::uiScale);
                ImGui::SetCursorPosY(y);
                char ct[32];
                snprintf(ct, sizeof(ct), "CONV %+.0f MHz", conv / 1e6);
                if (fabs(conv) < 1e6) { snprintf(ct, sizeof(ct), "CONV %+.0f kHz", conv / 1e3); }
                char tip[256];
                snprintf(tip, sizeof(tip), "Frequency converter active: the receiver is tuned %+.3f MHz from the shown frequency.\nFrequenzumsetzer aktiv: der Empfänger wird um %+.3f MHz versetzt abgestimmt.", conv / 1e6, conv / 1e6);
                drawBadge(ct, ImVec4(0.95f, 0.65f, 0.15f, 1), bh, tip);
            }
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

    // CR34L: quick band buttons, as far as there is room left of the logo
    // (the SNR meter lives in the status bar, so small screens fit all of them)
    {
        ImGui::SameLine(0, 14.0f * style::uiScale);
        const float bh = ImGui::GetFrameHeight();
        ImGui::SetCursorPosY(origY + (btnSize.y + 10.0f * style::uiScale - bh) * 0.5f);
        bandjump::draw(bh, ImGui::GetWindowSize().x - 60.0f * style::uiScale);
        ImGui::SetCursorPosY(origY);
    }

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
    lockWaterfallControls = showCredits || jogdial::capturesMouse();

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
    const float statusH = 48.0f * style::uiScale;  // as tall as the top bar

    // Left Column
    if (showMenu) {
        ImGui::Columns(3, "WindowColumns", false);
        ImGui::SetColumnWidth(0, menuWidth);
        ImGui::SetColumnWidth(1, std::max<int>(winSize.x - menuWidth - (60.0f * style::uiScale), 100.0f * style::uiScale));
        ImGui::SetColumnWidth(2, 60.0f * style::uiScale);
        ImGui::BeginChild("Left Column", ImVec2(0, -statusH));
        // The sidebar never scrolls sideways: all text wraps at its right edge, and any
        // horizontal scroll (trackpad swipe, too-wide widget) is reset every frame.
        ImGui::PushTextWrapPos(0.0f);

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

        ImGui::PopTextWrapPos();
        if (ImGui::GetScrollX() != 0.0f) { ImGui::SetScrollX(0.0f); }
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

    // CR34L: tuning knob overlay, J toggles it
    if (ImGui::IsKeyPressed(ImGuiKey_J, false) && !ImGui::GetIO().WantTextInput && !ImGui::GetIO().KeyCtrl && !ImGui::GetIO().KeySuper) {
        jogdial::toggle();
    }
    jogdial::draw();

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