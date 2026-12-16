#include <imgui.h>
#include <module.h>
#include <gui/gui.h>
#include <gui/style.h>
#include <gui/tuner.h>
#include <config.h>
#include <core.h>
#include <signal_path/signal_path.h>
#include <utils/flog.h>
#include "sgp4.h"
#include <thread>
#include <mutex>
#include <atomic>
#include <vector>
#include <string>
#include <ctime>
#include <cmath>
#include <cstdio>
#include <cstdlib>

// CR34L fork: satellite pass predictor for the weather/APT/LRPT birds. Loads TLEs
// from Celestrak, propagates with the in-tree SGP4 (verified against python-sgp4
// and skyfield), and shows, per satellite, whether it is up now and when the next
// pass is (AOS time, max elevation, direction), plus the Doppler-shifted downlink.
// One click tunes the radio to the downlink frequency.

SDRPP_MOD_INFO{
    /* Name:            */ "sat_predict",
    /* Description:     */ "Weather-satellite pass predictor (NOAA/Meteor APT/LRPT, SGP4)",
    /* Author:          */ "CR34L",
    /* Version:         */ 0, 1, 0,
    /* Max instances    */ 1
};

ConfigManager config;

static const double C_KMS = 299792.458;

struct SatDef {
    const char* name;
    long catnr;
    double freqHz;
    const char* mode;
};

// The classic directly-receivable weather birds (plus ISS as a bonus).
static const SatDef SATS[] = {
    { "NOAA 15",      25338, 137.620e6,  "APT"     },
    { "NOAA 18",      28654, 137.9125e6, "APT"     },
    { "NOAA 19",      33591, 137.100e6,  "APT"     },
    { "Meteor-M2 3",  57166, 137.900e6,  "LRPT"    },
    { "Meteor-M2 4",  59051, 137.100e6,  "LRPT"    },
    { "ISS",          25544, 145.800e6,  "FM/SSTV" },
};
static const int NUM_SATS = sizeof(SATS) / sizeof(SATS[0]);

struct SatState {
    sgp4::Tle tle;
    sgp4::Sgp4 prop;
    bool haveTle = false;
    // current
    double az = 0, el = 0, rng = 0, dopplerHz = 0;
    // next pass
    bool inPass = false;
    bool havePass = false;
    double aosUnix = 0, losUnix = 0, maxEl = 0, maxElUnix = 0, aosAz = 0, losAz = 0;
};

static double unixToJd(double unix) { return 2440587.5 + unix / 86400.0; }

static double gmstRad(double jd) {
    double T = (jd - 2451545.0) / 36525.0;
    double g = 67310.54841 + (876600.0 * 3600.0 + 8640184.812866) * T
               + 0.093104 * T * T - 6.2e-6 * T * T * T;
    g = std::fmod(g, 86400.0);
    if (g < 0) { g += 86400.0; }
    return g / 240.0 * sgp4::DEG2RAD;
}

class SatPredictModule : public ModuleManager::Instance {
public:
    SatPredictModule(std::string name) {
        this->name = name;
        tlePath = core::args["root"].s() + "/sat_predict_tles.txt";
        states.resize(NUM_SATS);
        loadConfig();
        loadTleCache();
        gui::menu.registerEntry(name, menuHandler, this, this);
    }

    ~SatPredictModule() {
        gui::menu.removeEntry(name);
        if (worker.joinable()) { worker.join(); }
    }

    void postInit() {}
    void enable() { enabled = true; }
    void disable() { enabled = false; }
    bool isEnabled() { return enabled; }

private:
    // ---- observer look angle ----
    void look(sgp4::Sgp4& s, double jd, double tsinceMin, double& az, double& el, double& rng) {
        double r[3], v[3];
        if (!s.propagate(tsinceMin, r, v)) { az = el = rng = 0; return; }
        double g = gmstRad(jd);
        double cg = std::cos(g), sg = std::sin(g);
        double ex = r[0] * cg + r[1] * sg, ey = -r[0] * sg + r[1] * cg, ez = r[2];
        double phi = lat * sgp4::DEG2RAD, lam = lon * sgp4::DEG2RAD, h = altM / 1000.0;
        double a = 6378.137, f = 1.0 / 298.257223563, e2 = f * (2 - f);
        double N = a / std::sqrt(1 - e2 * std::sin(phi) * std::sin(phi));
        double ox = (N + h) * std::cos(phi) * std::cos(lam);
        double oy = (N + h) * std::cos(phi) * std::sin(lam);
        double oz = (N * (1 - e2) + h) * std::sin(phi);
        double rx = ex - ox, ry = ey - oy, rz = ez - oz;
        double rs = std::sin(phi) * std::cos(lam) * rx + std::sin(phi) * std::sin(lam) * ry - std::cos(phi) * rz;
        double re = -std::sin(lam) * rx + std::cos(lam) * ry;
        double ru = std::cos(phi) * std::cos(lam) * rx + std::cos(phi) * std::sin(lam) * ry + std::sin(phi) * rz;
        rng = std::sqrt(rx * rx + ry * ry + rz * rz);
        el = std::asin(ru / rng) / sgp4::DEG2RAD;
        az = std::atan2(re, -rs) / sgp4::DEG2RAD;
        if (az < 0) { az += 360.0; }
    }

    double elAt(sgp4::Sgp4& s, double unix) {
        double jd = unixToJd(unix);
        double ts = (jd - s.tle.epochJd) * 1440.0;
        double az, el, rng;
        look(s, jd, ts, az, el, rng);
        return el;
    }

    double rangeAt(sgp4::Sgp4& s, double unix) {
        double jd = unixToJd(unix);
        double ts = (jd - s.tle.epochJd) * 1440.0;
        double az, el, rng;
        look(s, jd, ts, az, el, rng);
        return rng;
    }

    double refineCross(sgp4::Sgp4& s, double t0, double t1) {
        for (int i = 0; i < 25; i++) {
            double tm = 0.5 * (t0 + t1);
            if ((elAt(s, t0) <= 0) == (elAt(s, tm) <= 0)) { t0 = tm; }
            else { t1 = tm; }
        }
        return 0.5 * (t0 + t1);
    }

    void compute() {
        double now = (double)time(NULL);
        for (int i = 0; i < NUM_SATS; i++) {
            SatState& st = states[i];
            if (!st.haveTle || !st.prop.ok) { continue; }
            double jd = unixToJd(now);
            double ts = (jd - st.tle.epochJd) * 1440.0;
            look(st.prop, jd, ts, st.az, st.el, st.rng);
            // doppler from a 1 s numeric range rate
            double r0 = rangeAt(st.prop, now - 0.5), r1 = rangeAt(st.prop, now + 0.5);
            double rr = (r1 - r0);                         // km/s
            st.dopplerHz = -SATS[i].freqHz * rr / C_KMS;   // +ve = shifted up (approaching)

            // next pass within 24 h, 10 s steps
            st.havePass = false;
            st.inPass = (st.el > 0);
            double prevEl = st.el, prevT = now;
            st.maxEl = st.el; st.maxElUnix = now;
            st.aosUnix = st.inPass ? now : 0;
            st.aosAz = st.az;
            bool found = st.inPass;
            double end = now + 24.0 * 3600.0;
            for (double t = now + 10.0; t < end; t += 10.0) {
                double el = elAt(st.prop, t);
                if (!st.inPass && prevEl <= 0 && el > 0) {
                    st.aosUnix = refineCross(st.prop, prevT, t);
                    double a, e, r; look(st.prop, unixToJd(st.aosUnix), (unixToJd(st.aosUnix) - st.tle.epochJd) * 1440.0, a, e, r);
                    st.aosAz = a;
                    st.inPass = true; found = true;
                    st.maxEl = el; st.maxElUnix = t;
                }
                if (st.inPass) {
                    if (el > st.maxEl) { st.maxEl = el; st.maxElUnix = t; }
                    if (el <= 0) {
                        st.losUnix = refineCross(st.prop, prevT, t);
                        double a, e, r; look(st.prop, unixToJd(st.losUnix), (unixToJd(st.losUnix) - st.tle.epochJd) * 1440.0, a, e, r);
                        st.losAz = a;
                        st.havePass = true;
                        break;
                    }
                }
                prevEl = el; prevT = t;
            }
            if (found && !st.havePass) { st.havePass = true; st.losUnix = end; }  // pass runs past the window
        }
        lastCompute = now;
    }

    // ---- TLE loading ----
    void parseBuffer(const std::string& buf) {
        // split into lines, group name/l1/l2, match by catnr
        std::vector<std::string> lines;
        size_t p = 0;
        while (p < buf.size()) {
            size_t nl = buf.find('\n', p);
            if (nl == std::string::npos) { nl = buf.size(); }
            std::string ln = buf.substr(p, nl - p);
            while (!ln.empty() && (ln.back() == '\r' || ln.back() == ' ')) { ln.pop_back(); }
            if (!ln.empty()) { lines.push_back(ln); }
            p = nl + 1;
        }
        for (size_t i = 0; i + 1 < lines.size(); i++) {
            if (lines[i][0] == '1' && lines[i + 1][0] == '2') {
                std::string nm = (i > 0 && lines[i - 1][0] != '1' && lines[i - 1][0] != '2') ? lines[i - 1] : "";
                sgp4::Tle t = sgp4::parseTle(nm, lines[i], lines[i + 1]);
                for (int s = 0; s < NUM_SATS; s++) {
                    if (t.satnum == SATS[s].catnr && t.valid) {
                        states[s].tle = t;
                        states[s].prop.init(t);
                        states[s].haveTle = states[s].prop.ok;
                    }
                }
            }
        }
    }

    void loadTleCache() {
        FILE* f = fopen(tlePath.c_str(), "rb");
        if (!f) { return; }
        std::string buf;
        char tmp[4096]; size_t n;
        while ((n = fread(tmp, 1, sizeof(tmp), f)) > 0) { buf.append(tmp, n); }
        fclose(f);
        parseBuffer(buf);
    }

    void startTleFetch() {
        if (fetching.load()) { return; }
        if (worker.joinable()) { worker.join(); }
        fetching.store(true);
        { std::lock_guard<std::mutex> lck(mtx); fetchStatus = "Fetching TLEs..."; fetchErr = false; }
        worker = std::thread(&SatPredictModule::fetchWorker, this);
    }

    void fetchWorker() {
        std::string all;
        int okCount = 0;
        for (int s = 0; s < NUM_SATS; s++) {
            std::string out = tlePath + ".one";
            std::string url = "https://celestrak.org/NORAD/elements/gp.php?CATNR="
                              + std::to_string(SATS[s].catnr) + "&FORMAT=tle";
            std::string cmd = "curl -sL --max-time 30 -A \"SDRPlusPlus\" -o \"" + out + "\" \"" + url + "\"";
            if (system(cmd.c_str()) == 0) {
                FILE* f = fopen(out.c_str(), "rb");
                if (f) {
                    std::string buf; char tmp[4096]; size_t n;
                    while ((n = fread(tmp, 1, sizeof(tmp), f)) > 0) { buf.append(tmp, n); }
                    fclose(f);
                    if (buf.find("No GP data found") == std::string::npos && buf.size() > 120) {
                        all += buf;
                        if (!all.empty() && all.back() != '\n') { all += '\n'; }
                        okCount++;
                    }
                }
                remove(out.c_str());
            }
        }
        if (okCount > 0) {
            FILE* f = fopen(tlePath.c_str(), "wb");
            if (f) { fwrite(all.data(), 1, all.size(), f); fclose(f); }
            std::lock_guard<std::mutex> lck(mtx);
            parseBuffer(all);
            lastTleFetch = (double)time(NULL);
            char ts[64]; time_t tt = (time_t)lastTleFetch; struct tm lt;
#ifdef _WIN32
            localtime_s(&lt, &tt);
#else
            localtime_r(&tt, &lt);
#endif
            strftime(ts, sizeof(ts), "%Y-%m-%d %H:%M", &lt);
            fetchStatus = std::string("TLEs updated ") + ts + " (" + std::to_string(okCount) + "/" + std::to_string(NUM_SATS) + ")";
            fetchErr = false;
            saveConfig();
            needCompute = true;
        }
        else {
            std::lock_guard<std::mutex> lck(mtx);
            fetchStatus = "TLE download failed (no connection?)";
            fetchErr = true;
        }
        fetching.store(false);
    }

    static std::string fmtCountdown(double secs) {
        if (secs < 0) { secs = 0; }
        int s = (int)secs;
        int h = s / 3600; s %= 3600; int m = s / 60; s %= 60;
        char b[32];
        if (h > 0) { snprintf(b, sizeof(b), "%dh%02dm", h, m); }
        else { snprintf(b, sizeof(b), "%dm%02ds", m, s); }
        return b;
    }

    static std::string fmtClock(double unix) {
        time_t tt = (time_t)unix; struct tm lt;
#ifdef _WIN32
        localtime_s(&lt, &tt);
#else
        localtime_r(&tt, &lt);
#endif
        char b[32]; strftime(b, sizeof(b), "%H:%M", &lt);
        return b;
    }

    static const char* compass(double az) {
        static const char* d[] = { "N", "NE", "E", "SE", "S", "SW", "W", "NW" };
        int i = (int)std::floor((az + 22.5) / 45.0) & 7;
        return d[i];
    }

    void tuneTo(int i) {
        double freq = SATS[i].freqHz;
        if (!gui::waterfall.selectedVFO.empty()) {
            tuner::tune(tuner::TUNER_MODE_NORMAL, gui::waterfall.selectedVFO, freq);
        }
        else {
            gui::waterfall.setCenterFrequency(freq);
        }
    }

    static void menuHandler(void* ctx) {
        SatPredictModule* _this = (SatPredictModule*)ctx;
        // Turned off with the menu checkbox: no fetching, no window, nothing to draw
        if (!_this->enabled) {
            ImGui::TextDisabled("Off - tick the box in the header to turn it on.");
            return;
        }
        drawMenu(_this);
    }

    static void drawMenu(SatPredictModule* _this) {
        // on first draw while enabled (or if the cache is stale), fetch TLEs once so the
        // table is populated without the user having to press the button
        if (!_this->startupTleChecked) {
            _this->startupTleChecked = true;
            bool anyTle = false;
            for (auto& s : _this->states) { anyTle |= s.haveTle; }
            double age = (double)time(NULL) - _this->lastTleFetch;
            if (!anyTle || age > 2.0 * 86400.0) { _this->startTleFetch(); }
        }
        float menuWidth = ImGui::GetContentRegionAvail().x;

        // observer location
        if (ImGui::TreeNode(("Your location##satpred_loc_" + _this->name).c_str())) {
            bool ch = false;
            ImGui::SetNextItemWidth(menuWidth * 0.5f);
            ch |= ImGui::InputDouble(("Lat##satpred_lat_" + _this->name).c_str(), &_this->lat, 0, 0, "%.4f");
            ImGui::SetNextItemWidth(menuWidth * 0.5f);
            ch |= ImGui::InputDouble(("Lon##satpred_lon_" + _this->name).c_str(), &_this->lon, 0, 0, "%.4f");
            ImGui::SetNextItemWidth(menuWidth * 0.5f);
            ch |= ImGui::InputDouble(("Alt (m)##satpred_alt_" + _this->name).c_str(), &_this->altM, 0, 0, "%.0f");
            if (ch) {
                if (_this->lat > 90) _this->lat = 90; if (_this->lat < -90) _this->lat = -90;
                _this->saveConfig();
                _this->needCompute = true;
            }
            ImGui::TreePop();
        }

        bool busy = _this->fetching.load();
        if (busy) { style::beginDisabled(); }
        if (ImGui::Button(("Refresh TLEs##satpred_tle_" + _this->name).c_str(), ImVec2(menuWidth, 0))) {
            _this->startTleFetch();
        }
        if (busy) { style::endDisabled(); }
        {
            std::lock_guard<std::mutex> lck(_this->mtx);
            if (!_this->fetchStatus.empty()) {
                ImGui::PushTextWrapPos(menuWidth);
                if (_this->fetchErr) { ImGui::TextColored(ImVec4(0.95f, 0.4f, 0.4f, 1), "%s", _this->fetchStatus.c_str()); }
                else { ImGui::TextDisabled("%s", _this->fetchStatus.c_str()); }
                ImGui::PopTextWrapPos();
            }
        }

        bool anyTle = false;
        for (auto& s : _this->states) { anyTle |= s.haveTle; }
        if (!anyTle) {
            ImGui::TextColored(ImVec4(0.95f, 0.7f, 0.2f, 1), "No TLEs yet - press Refresh TLEs.");
            return;
        }

        // recompute passes periodically, and the "now" values every frame is cheap
        double now = (double)time(NULL);
        if (_this->needCompute || (now - _this->lastCompute) >= 5.0) {
            _this->needCompute = false;
            _this->compute();
        }

        if (ImGui::BeginTable(("##satpred_tbl_" + _this->name).c_str(), 4,
                              ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp)) {
            ImGui::TableSetupColumn("Satellite");
            ImGui::TableSetupColumn("Next / now");
            ImGui::TableSetupColumn("Max el");
            ImGui::TableSetupColumn("");
            ImGui::TableHeadersRow();
            for (int i = 0; i < NUM_SATS; i++) {
                SatState& st = _this->states[i];
                if (!st.haveTle) { continue; }
                ImGui::TableNextRow();

                ImGui::TableSetColumnIndex(0);
                if (st.inPass) { ImGui::TextColored(ImVec4(0.3f, 0.95f, 0.3f, 1), "%s", SATS[i].name); }
                else { ImGui::TextUnformatted(SATS[i].name); }
                ImGui::TextDisabled("%.4f %s", SATS[i].freqHz / 1e6, SATS[i].mode);

                ImGui::TableSetColumnIndex(1);
                if (st.inPass) {
                    ImGui::TextColored(ImVec4(0.3f, 0.95f, 0.3f, 1), "NOW el %.0f %s", st.el, compass(st.az));
                    if (st.havePass) { ImGui::TextDisabled("LOS in %s", fmtCountdown(st.losUnix - now).c_str()); }
                    ImGui::TextDisabled("Dop %+.2f kHz", st.dopplerHz / 1e3);
                }
                else if (st.havePass) {
                    ImGui::Text("in %s", fmtCountdown(st.aosUnix - now).c_str());
                    ImGui::TextDisabled("%s %s->%s", fmtClock(st.aosUnix).c_str(), compass(st.aosAz), compass(st.losAz));
                }
                else {
                    ImGui::TextDisabled("no pass 24h");
                }

                ImGui::TableSetColumnIndex(2);
                if (st.havePass || st.inPass) {
                    ImVec4 col = st.maxEl >= 40 ? ImVec4(0.3f, 0.95f, 0.3f, 1)
                                 : st.maxEl >= 20 ? ImVec4(0.9f, 0.9f, 0.3f, 1)
                                 : ImVec4(0.8f, 0.6f, 0.4f, 1);
                    ImGui::TextColored(col, "%.0f", st.maxEl);
                }

                ImGui::TableSetColumnIndex(3);
                if (ImGui::Button(("Tune##satpred_tune_" + std::to_string(i) + "_" + _this->name).c_str())) {
                    _this->tuneTo(i);
                }
            }
            ImGui::EndTable();
        }
        ImGui::TextDisabled("Green = above the horizon now. Max el: higher = better pass.");
        ImGui::TextDisabled("Gruen = jetzt ueber dem Horizont. Max el: hoeher = besserer Ueberflug.");
    }

    void loadConfig() {
        config.acquire();
        if (config.conf.contains(name)) {
            auto& c = config.conf[name];
            if (c.contains("lat")) { lat = c["lat"]; }
            if (c.contains("lon")) { lon = c["lon"]; }
            if (c.contains("altM")) { altM = c["altM"]; }
            if (c.contains("lastTleFetch")) { lastTleFetch = c["lastTleFetch"]; }
        }
        config.release();
    }

    void saveConfig() {
        config.acquire();
        config.conf[name]["lat"] = lat;
        config.conf[name]["lon"] = lon;
        config.conf[name]["altM"] = altM;
        config.conf[name]["lastTleFetch"] = lastTleFetch;
        config.release(true);
    }

    std::string name;
    bool enabled = true;

    std::string tlePath;
    double lat = 47.0, lon = 8.0, altM = 400.0;   // sensible default; user edits it
    std::vector<SatState> states;

    std::thread worker;
    std::atomic<bool> fetching{ false };
    std::mutex mtx;
    std::string fetchStatus;
    bool fetchErr = false;
    double lastTleFetch = 0;
    double lastCompute = 0;
    bool needCompute = true;
    bool startupTleChecked = false;
};

MOD_EXPORT void _INIT_() {
    json def = json({});
    config.setPath(core::args["root"].s() + "/sat_predict_config.json");
    config.load(def);
    config.enableAutoSave();
}

MOD_EXPORT ModuleManager::Instance* _CREATE_INSTANCE_(std::string name) {
    return new SatPredictModule(name);
}

MOD_EXPORT void _DELETE_INSTANCE_(void* instance) {
    delete (SatPredictModule*)instance;
}

MOD_EXPORT void _END_() {
    config.disableAutoSave();
    config.save();
}
