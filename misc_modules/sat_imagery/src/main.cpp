#include <imgui.h>
#include <module.h>
#include <gui/gui.h>
#include <gui/style.h>
#include <config.h>
#include <core.h>
#include <gui/widgets/image.h>
#include <utils/flog.h>
#include <thread>
#include <mutex>
#include <atomic>
#include <vector>
#include <string>
#include <ctime>
#include <cstdlib>
#include <cstring>

#define STB_IMAGE_IMPLEMENTATION
#include <imgui/stb_image.h>

// CR34L fork: a small viewer for ready-made public satellite imagery (whole-earth
// views and cloud cover). No SDR, no reception - it just downloads the latest
// public JPEG/PNG from NOAA / JMA / NASA and shows it. Good for "is there a storm
// over me right now" and as a companion to the APT/LRPT reception work.

SDRPP_MOD_INFO{
    /* Name:            */ "sat_imagery",
    /* Description:     */ "Public weather-satellite imagery viewer (GOES, Himawari, NASA)",
    /* Author:          */ "CR34L",
    /* Version:         */ 0, 1, 0,
    /* Max instances    */ 1
};

ConfigManager config;

// A public image source. If urlTemplate contains a '%', it is run through strftime
// in UTC on (now - latencySec) rounded down to stepSec, so time-stamped endpoints
// (Himawari, NASA) resolve to the latest available frame.
struct ImgSource {
    const char* name;
    const char* urlTemplate;
    int latencySec;
    int stepSec;
    const char* noteEn;
    const char* noteDe;
};

static const ImgSource SOURCES[] = {
    { "GOES-East - Full disk (GeoColor)",
      "https://cdn.star.nesdis.noaa.gov/GOES19/ABI/FD/GEOCOLOR/1808x1808.jpg", 0, 0,
      "NOAA GOES-19, Americas + Atlantic. Day/night true-ish colour.",
      "NOAA GOES-19, Amerika + Atlantik. Tag/Nacht in Echtfarbe-ähnlich." },
    { "GOES-East - Full disk (Clean IR)",
      "https://cdn.star.nesdis.noaa.gov/GOES19/ABI/FD/13/1808x1808.jpg", 0, 0,
      "Infrared band 13: cloud tops, works at night.",
      "Infrarot-Band 13: Wolkenobergrenzen, auch nachts." },
    { "GOES-East - USA (CONUS, GeoColor)",
      "https://cdn.star.nesdis.noaa.gov/GOES19/ABI/CONUS/GEOCOLOR/1250x750.jpg", 0, 0,
      "Continental USA, higher detail.",
      "USA-Festland, mehr Detail." },
    { "GOES-West - Full disk (GeoColor)",
      "https://cdn.star.nesdis.noaa.gov/GOES18/ABI/FD/GEOCOLOR/1808x1808.jpg", 0, 0,
      "NOAA GOES-18, Pacific + western Americas.",
      "NOAA GOES-18, Pazifik + westliches Amerika." },
    { "Himawari - Full disk (Asia/Pacific)",
      "https://himawari8.nict.go.jp/img/D531106/1d/550/%Y/%m/%d/%H%M00_0_0.png", 1200, 600,
      "JMA/NICT Himawari-9, Asia, Australia, west Pacific. ~20 min old.",
      "JMA/NICT Himawari-9, Asien, Australien, Westpazifik. ~20 min alt." },
    { "Whole Earth - true colour (NASA)",
      "https://wvs.earthdata.nasa.gov/api/v1/snapshot?REQUEST=GetSnapshot&LAYERS=MODIS_Terra_CorrectedReflectance_TrueColor&CRS=EPSG:4326&TIME=%Y-%m-%d&WRAP=day&BBOX=-90,-180,90,180&FORMAT=image/jpeg&WIDTH=2048&HEIGHT=1024", 86400, 86400,
      "NASA Worldview MODIS/Terra true colour, whole globe, yesterday.",
      "NASA Worldview MODIS/Terra Echtfarbe, ganze Erde, gestern." },
};
static const int NUM_SOURCES = sizeof(SOURCES) / sizeof(SOURCES[0]);

class SatImageryModule : public ModuleManager::Instance {
public:
    SatImageryModule(std::string name) {
        this->name = name;
        tmpPath = core::args["root"].s() + "/sat_imagery_" + name + ".tmp";

        // build the combo string
        for (int i = 0; i < NUM_SOURCES; i++) {
            sourcesTxt += SOURCES[i].name;
            sourcesTxt += '\0';
        }

        loadConfig();
        gui::menu.registerEntry(name, menuHandler, this, this);
    }

    ~SatImageryModule() {
        gui::menu.removeEntry(name);
        if (worker.joinable()) { worker.join(); }
        std::lock_guard<std::mutex> lck(imgMtx);
        if (pendingData) { stbi_image_free(pendingData); pendingData = NULL; }
        if (disp) { delete disp; disp = NULL; }
    }

    void postInit() {}
    void enable() { enabled = true; }
    void disable() { enabled = false; }
    bool isEnabled() { return enabled; }

private:
    // resolve the url for a source, filling in the time if it is templated
    std::string buildUrl(const ImgSource& s) {
        std::string tmpl = s.urlTemplate;
        if (tmpl.find('%') == std::string::npos) { return tmpl; }
        time_t t = time(NULL) - s.latencySec;
        if (s.stepSec > 0) { t -= (t % s.stepSec); }
        struct tm g;
#ifdef _WIN32
        gmtime_s(&g, &t);
#else
        gmtime_r(&t, &g);
#endif
        char buf[1024];
        strftime(buf, sizeof(buf), tmpl.c_str(), &g);
        return std::string(buf);
    }

    void startFetch() {
        if (loading.load()) { return; }
        if (worker.joinable()) { worker.join(); }
        loading.store(true);
        {
            std::lock_guard<std::mutex> lck(imgMtx);
            status = "Loading...";
            statusErr = false;
        }
        int idx = sourceId;
        worker = std::thread(&SatImageryModule::fetchWorker, this, idx);
    }

    void fetchWorker(int idx) {
        if (idx < 0 || idx >= NUM_SOURCES) { loading.store(false); return; }
        std::string url = buildUrl(SOURCES[idx]);

        // download with curl (present on macOS/Linux and Windows 10+); generic UA,
        // no personal data in the request
        std::string cmd = "curl -sL --max-time 60 -A \"SDRPlusPlus\" -o \"" + tmpPath + "\" \"" + url + "\"";
        int rc = system(cmd.c_str());

        int w = 0, h = 0, n = 0;
        stbi_uc* data = NULL;
        if (rc == 0) { data = stbi_load(tmpPath.c_str(), &w, &h, &n, 4); }

        std::lock_guard<std::mutex> lck(imgMtx);
        if (data) {
            if (pendingData) { stbi_image_free(pendingData); }
            pendingData = data;
            pendingW = w;
            pendingH = h;
            hasPending = true;
            time_t now = time(NULL);
            struct tm lt;
#ifdef _WIN32
            localtime_s(&lt, &now);
#else
            localtime_r(&now, &lt);
#endif
            char ts[64];
            strftime(ts, sizeof(ts), "%Y-%m-%d %H:%M", &lt);
            status = std::string("Updated ") + ts;
            statusErr = false;
        }
        else {
            status = (rc != 0) ? "Download failed (no connection?)" : "Could not decode the image";
            statusErr = true;
        }
        loading.store(false);
    }

    static void menuHandler(void* ctx) {
        SatImageryModule* _this = (SatImageryModule*)ctx;
        // Turned off with the menu checkbox: no fetching, no window, nothing to draw
        if (!_this->enabled) {
            ImGui::TextDisabled("Off - tick the box in the header to turn it on.");
            return;
        }
        drawMenu(_this);
    }

    static void drawMenu(SatImageryModule* _this) {
        float menuWidth = ImGui::GetContentRegionAvail().x;

        ImGui::LeftLabel("Source");
        ImGui::SetNextItemWidth(menuWidth - ImGui::GetCursorPosX());
        if (ImGui::Combo(("##satimg_src_" + _this->name).c_str(), &_this->sourceId, _this->sourcesTxt.c_str())) {
            _this->saveConfig();
            _this->startFetch();
        }

        // bilingual note for the chosen source
        if (_this->sourceId >= 0 && _this->sourceId < NUM_SOURCES) {
            ImGui::PushTextWrapPos(menuWidth);
            ImGui::TextDisabled("%s", SOURCES[_this->sourceId].noteEn);
            ImGui::TextDisabled("%s", SOURCES[_this->sourceId].noteDe);
            ImGui::PopTextWrapPos();
        }

        bool busy = _this->loading.load();
        if (busy) { style::beginDisabled(); }
        if (ImGui::Button(("Load / Refresh##satimg_load_" + _this->name).c_str(), ImVec2(menuWidth, 0))) {
            _this->startFetch();
        }
        if (busy) { style::endDisabled(); }

        if (ImGui::Checkbox(("Auto refresh##satimg_auto_" + _this->name).c_str(), &_this->autoRefresh)) {
            _this->saveConfig();
            _this->lastFetch = time(NULL);
        }
        if (_this->autoRefresh) {
            ImGui::SameLine();
            ImGui::SetNextItemWidth(menuWidth - ImGui::GetCursorPosX());
            if (ImGui::InputInt(("min##satimg_int_" + _this->name).c_str(), &_this->intervalMin)) {
                if (_this->intervalMin < 1) { _this->intervalMin = 1; }
                if (_this->intervalMin > 180) { _this->intervalMin = 180; }
                _this->saveConfig();
            }
        }

        if (ImGui::Checkbox(("Show image window##satimg_show_" + _this->name).c_str(), &_this->showWindow)) {
            _this->saveConfig();
        }

        // status
        {
            std::lock_guard<std::mutex> lck(_this->imgMtx);
            if (!_this->status.empty()) {
                if (_this->statusErr) { ImGui::TextColored(ImVec4(0.95f, 0.4f, 0.4f, 1.0f), "%s", _this->status.c_str()); }
                else { ImGui::TextColored(ImVec4(0.4f, 0.9f, 0.4f, 1.0f), "%s", _this->status.c_str()); }
            }
        }

        _this->maybeAutoRefresh();
        if (_this->showWindow) { _this->drawWindow(); }
    }

    void maybeAutoRefresh() {
        if (!autoRefresh || loading.load()) { return; }
        time_t now = time(NULL);
        if (lastFetch == 0 || (now - lastFetch) >= (time_t)intervalMin * 60) {
            lastFetch = now;
            startFetch();
        }
    }

    void drawWindow() {
        // upload a freshly decoded image to the GL texture (must happen on the
        // render thread, which is where this draw runs)
        {
            std::lock_guard<std::mutex> lck(imgMtx);
            if (hasPending && pendingData) {
                if (!disp || dispW != pendingW || dispH != pendingH) {
                    if (disp) { delete disp; }
                    disp = new ImGui::ImageDisplay(pendingW, pendingH);
                    dispW = pendingW;
                    dispH = pendingH;
                }
                memcpy(disp->buffer, pendingData, (size_t)pendingW * pendingH * 4);
                disp->swap();
                stbi_image_free(pendingData);
                pendingData = NULL;
                hasPending = false;
            }
        }

        bool open = true;
        ImGui::SetNextWindowSize(ImVec2(600, 600), ImGuiCond_FirstUseEver);
        if (!ImGui::Begin(("Satellite Imagery##satimg_win_" + name).c_str(), &open)) {
            ImGui::End();
            if (!open) { showWindow = false; saveConfig(); }
            return;
        }
        if (sourceId >= 0 && sourceId < NUM_SOURCES) {
            ImGui::TextUnformatted(SOURCES[sourceId].name);
        }
        {
            std::lock_guard<std::mutex> lck(imgMtx);
            if (!status.empty()) { ImGui::SameLine(); ImGui::TextDisabled(" - %s", status.c_str()); }
        }
        if (disp && dispW > 0) {
            ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
            disp->draw();
        }
        else {
            ImGui::TextDisabled("No image yet. Pick a source and press Load / Refresh.");
        }
        ImGui::End();
        if (!open) { showWindow = false; saveConfig(); }
    }

    void loadConfig() {
        config.acquire();
        if (config.conf.contains(name)) {
            auto& c = config.conf[name];
            if (c.contains("source")) {
                std::string s = c["source"];
                for (int i = 0; i < NUM_SOURCES; i++) {
                    if (s == SOURCES[i].name) { sourceId = i; break; }
                }
            }
            if (c.contains("autoRefresh")) { autoRefresh = c["autoRefresh"]; }
            if (c.contains("intervalMin")) { intervalMin = c["intervalMin"]; }
            if (c.contains("showWindow")) { showWindow = c["showWindow"]; }
        }
        config.release();
        if (intervalMin < 1) { intervalMin = 1; }
    }

    void saveConfig() {
        config.acquire();
        config.conf[name]["source"] = (sourceId >= 0 && sourceId < NUM_SOURCES) ? SOURCES[sourceId].name : "";
        config.conf[name]["autoRefresh"] = autoRefresh;
        config.conf[name]["intervalMin"] = intervalMin;
        config.conf[name]["showWindow"] = showWindow;
        config.release(true);
    }

    std::string name;
    bool enabled = true;

    std::string tmpPath;
    std::string sourcesTxt;
    int sourceId = 0;
    bool autoRefresh = false;
    int intervalMin = 15;
    bool showWindow = false;

    std::thread worker;
    std::atomic<bool> loading{ false };
    std::mutex imgMtx;
    stbi_uc* pendingData = NULL;
    int pendingW = 0, pendingH = 0;
    bool hasPending = false;
    std::string status;
    bool statusErr = false;
    time_t lastFetch = 0;

    ImGui::ImageDisplay* disp = NULL;
    int dispW = 0, dispH = 0;
};

MOD_EXPORT void _INIT_() {
    json def = json({});
    config.setPath(core::args["root"].s() + "/sat_imagery_config.json");
    config.load(def);
    config.enableAutoSave();
}

MOD_EXPORT ModuleManager::Instance* _CREATE_INSTANCE_(std::string name) {
    return new SatImageryModule(name);
}

MOD_EXPORT void _DELETE_INSTANCE_(void* instance) {
    delete (SatImageryModule*)instance;
}

MOD_EXPORT void _END_() {
    config.disableAutoSave();
    config.save();
}
