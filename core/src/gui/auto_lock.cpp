#include <gui/auto_lock.h>
#include <gui/gui.h>
#include <gui/style.h>
#include <gui/widgets/waterfall.h>
#include <signal_path/signal_path.h>
#include <core.h>
#include <imgui.h>
#include <utils/flog.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <vector>

namespace autolock {
    struct Settings {
        bool enabled = false;
        float thresholdDb = 12.0f; // above the noise floor
        float holdSec = 3.0f;      // stay on a signal this long after it stopped
        float minWidth = 0.2f;     // accepted signal width, as a fraction of the VFO bandwidth
        float maxWidth = 1.5f;
        bool afc = false;          // follow the signal centre while locked
        bool wholeBand = true;     // search range: whole received band or [rangeMin, rangeMax]
        double rangeMin = 0.0;     // Hz
        double rangeMax = 0.0;
        float snapKHz = 0.0f;      // round the catch frequency to this raster, 0 = off
    };

    struct Runtime {
        bool locked = false;
        double lockedFreq = 0.0;
        double lastSeen = 0.0; // seconds (steady clock)
        double lastTuned = 0.0;
    };

    struct Candidate {
        double freq;  // power-weighted centre
        double width; // occupied width
        float peak;   // dB
    };

    static std::map<std::string, Settings> settings;
    static std::map<std::string, Runtime> runtime;
    static std::vector<float> fft;
    static std::vector<float> scratch;
    static std::vector<Candidate> candidates;
    static float noiseFloor = -120.0f;
    static double lastProcess = 0.0;

    static double now() {
        return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    }

    static void save(const std::string& name) {
        const Settings& s = settings[name];
        core::configManager.acquire();
        json& j = core::configManager.conf["autoLock"][name];
        j["enabled"] = s.enabled;
        j["thresholdDb"] = s.thresholdDb;
        j["holdSec"] = s.holdSec;
        j["minWidth"] = s.minWidth;
        j["maxWidth"] = s.maxWidth;
        j["afc"] = s.afc;
        j["wholeBand"] = s.wholeBand;
        j["rangeMin"] = s.rangeMin;
        j["rangeMax"] = s.rangeMax;
        j["snapKHz"] = s.snapKHz;
        core::configManager.release(true);
    }

    void init() {
        core::configManager.acquire();
        if (core::configManager.conf.contains("autoLock") && core::configManager.conf["autoLock"].is_object()) {
            for (auto& [name, j] : core::configManager.conf["autoLock"].items()) {
                Settings s;
                if (j.contains("enabled")) { s.enabled = j["enabled"]; }
                if (j.contains("thresholdDb")) { s.thresholdDb = j["thresholdDb"]; }
                if (j.contains("holdSec")) { s.holdSec = j["holdSec"]; }
                if (j.contains("minWidth")) { s.minWidth = j["minWidth"]; }
                if (j.contains("maxWidth")) { s.maxWidth = j["maxWidth"]; }
                if (j.contains("afc")) { s.afc = j["afc"]; }
                if (j.contains("wholeBand")) { s.wholeBand = j["wholeBand"]; }
                if (j.contains("rangeMin")) { s.rangeMin = j["rangeMin"]; }
                if (j.contains("rangeMax")) { s.rangeMax = j["rangeMax"]; }
                if (j.contains("snapKHz")) { s.snapKHz = j["snapKHz"]; }
                settings[name] = s;
            }
        }
        core::configManager.release();
    }

    State getState(const std::string& vfoName) {
        auto s = settings.find(vfoName);
        if (s == settings.end() || !s->second.enabled) { return STATE_OFF; }
        auto r = runtime.find(vfoName);
        return (r != runtime.end() && r->second.locked) ? STATE_LOCKED : STATE_SEARCHING;
    }

    bool isEnabled(const std::string& vfoName) {
        auto s = settings.find(vfoName);
        return s != settings.end() && s->second.enabled;
    }

    void setEnabled(const std::string& vfoName, bool enabled) {
        settings[vfoName].enabled = enabled;
        if (!enabled) { runtime[vfoName].locked = false; }
        save(vfoName);
    }

    // Find transmissions in the current spectrum. Runs of bins above
    // floor + threshold, with small gaps bridged, become candidates.
    static void findCandidates(double start, double bw, float thresholdDb) {
        candidates.clear();
        const int n = (int)fft.size();
        if (n < 16) { return; }
        const double binHz = bw / n;

        // noise floor: 30th percentile of a decimated copy (robust against busy bands)
        scratch.clear();
        int step = std::max(1, n / 4096);
        for (int i = 0; i < n; i += step) { scratch.push_back(fft[i]); }
        auto mid = scratch.begin() + scratch.size() * 3 / 10;
        std::nth_element(scratch.begin(), mid, scratch.end());
        noiseFloor = *mid;

        const float thr = noiseFloor + thresholdDb;
        const int maxGap = std::max(2, (int)(1000.0 / binHz)); // bridge gaps up to 1 kHz
        int i = 0;
        while (i < n) {
            if (fft[i] < thr) { i++; continue; }
            int first = i, last = i, gap = 0;
            double wsum = 0.0, fsum = 0.0;
            float peak = -1000.0f;
            for (; i < n; i++) {
                if (fft[i] >= thr) {
                    last = i;
                    gap = 0;
                    double p = pow(10.0, (fft[i] - noiseFloor) / 10.0);
                    wsum += p;
                    fsum += p * i;
                    peak = std::max(peak, fft[i]);
                }
                else if (++gap > maxGap) {
                    break;
                }
            }
            if (wsum > 0.0) {
                Candidate c;
                c.freq = start + (fsum / wsum + 0.5) * binHz;
                c.width = (last - first + 1) * binHz;
                c.peak = peak;
                candidates.push_back(c);
            }
        }
    }

    static double vfoFreq(const std::string& name) {
        return gui::waterfall.getCenterFrequency() + sigpath::vfoManager.getOffset(name);
    }

    // Move a VFO inside the received band without touching the SDR tuning or the view
    static void tuneVFO(const std::string& name, double freq) {
        double center = gui::waterfall.getCenterFrequency();
        double half = gui::waterfall.getBandwidth() / 2.0;
        auto it = gui::waterfall.vfos.find(name);
        double vbw = (it != gui::waterfall.vfos.end()) ? it->second->bandwidth : 0.0;
        double off = std::clamp(freq - center, -half + vbw / 2.0, half - vbw / 2.0);
        sigpath::vfoManager.setCenterOffset(name, off);
    }

    void process() {
        double t = now();
        if (t - lastProcess < 0.05) { return; } // 20 Hz is plenty, the FFT is not faster
        lastProcess = t;

        // anything to do at all?
        bool any = false;
        for (auto& [name, vfo] : gui::waterfall.vfos) {
            auto s = settings.find(name);
            if (s != settings.end() && s->second.enabled) { any = true; break; }
        }
        // forget runtime state of VFOs that are gone
        for (auto it = runtime.begin(); it != runtime.end();) {
            if (gui::waterfall.vfos.find(it->first) == gui::waterfall.vfos.end()) { it = runtime.erase(it); }
            else { ++it; }
        }
        if (!any || !gui::mainWindow.isPlaying()) { return; }
        if (!gui::waterfall.copyRawFFT(fft)) { return; }

        const double bw = gui::waterfall.getBandwidth();
        const double start = gui::waterfall.getCenterFrequency() - bw / 2.0;

        // lowest threshold of all enabled VFOs; each VFO filters by its own below
        float thr = 100.0f;
        for (auto& [name, vfo] : gui::waterfall.vfos) {
            auto s = settings.find(name);
            if (s != settings.end() && s->second.enabled) { thr = std::min(thr, s->second.thresholdDb); }
        }
        findCandidates(start, bw, thr);

        // 1. locked VFOs: still there? follow (AFC) or release after the hold time
        for (auto& [name, vfo] : gui::waterfall.vfos) {
            auto s = settings.find(name);
            if (s == settings.end() || !s->second.enabled) { continue; }
            Settings& st = s->second;
            Runtime& rt = runtime[name];
            if (!rt.locked) { continue; }

            // the user moved the VFO by hand: lock where it was put
            double cur = vfoFreq(name);
            if (fabs(cur - rt.lockedFreq) > std::max(vfo->bandwidth * 0.5, 100.0) && t - rt.lastTuned > 0.5) {
                rt.lockedFreq = cur;
                rt.lastSeen = t;
            }

            const Candidate* best = nullptr;
            for (const Candidate& c : candidates) {
                if (c.peak < noiseFloor + st.thresholdDb) { continue; }
                if (fabs(c.freq - rt.lockedFreq) > vfo->bandwidth * 0.5) { continue; }
                if (!best || c.peak > best->peak) { best = &c; }
            }
            if (best) {
                rt.lastSeen = t;
                if (st.afc && fabs(best->freq - cur) > std::max(50.0, bw / fft.size() * 2.0)) {
                    double nf = cur + (best->freq - cur) * 0.5; // smooth
                    tuneVFO(name, nf);
                    rt.lockedFreq = nf;
                    rt.lastTuned = t;
                }
            }
            else if (t - rt.lastSeen > st.holdSec) {
                rt.locked = false;
            }
        }

        // 2. free VFOs catch the strongest signal nobody else is listening to
        for (auto& [name, vfo] : gui::waterfall.vfos) {
            auto s = settings.find(name);
            if (s == settings.end() || !s->second.enabled) { continue; }
            Settings& st = s->second;
            Runtime& rt = runtime[name];
            if (rt.locked) { continue; }

            double lo = start, hi = start + bw;
            if (!st.wholeBand && st.rangeMax > st.rangeMin) {
                lo = std::max(lo, st.rangeMin);
                hi = std::min(hi, st.rangeMax);
            }

            const Candidate* best = nullptr;
            for (const Candidate& c : candidates) {
                if (c.peak < noiseFloor + st.thresholdDb) { continue; }
                if (c.freq < lo || c.freq > hi) { continue; }
                if (c.width < std::max(st.minWidth * vfo->bandwidth, 3.0 * bw / fft.size())) { continue; }
                if (c.width > st.maxWidth * vfo->bandwidth) { continue; }

                // taken by another VFO (manual or auto, locked or not)?
                bool taken = false;
                for (auto& [oname, ovfo] : gui::waterfall.vfos) {
                    if (oname == name) { continue; }
                    double of = vfoFreq(oname);
                    auto ort = runtime.find(oname);
                    if (ort != runtime.end() && ort->second.locked) { of = ort->second.lockedFreq; }
                    if (fabs(c.freq - of) < std::max(ovfo->bandwidth, vfo->bandwidth) * 0.5) { taken = true; break; }
                }
                if (taken) { continue; }
                if (!best || c.peak > best->peak) { best = &c; }
            }
            if (!best) { continue; }

            double f = best->freq;
            if (st.snapKHz > 0.0f) {
                double sn = st.snapKHz * 1000.0;
                f = round(f / sn) * sn;
            }
            tuneVFO(name, f);
            rt.locked = true;
            rt.lockedFreq = f;
            rt.lastSeen = t;
            rt.lastTuned = t;
            flog::info("Auto-lock: '{0}' caught a signal at {1} Hz ({2:.1f} dB above floor)", name, (int64_t)f, best->peak - noiseFloor);
        }
    }

    void drawMenu(void* ctx) {
        float menuWidth = ImGui::GetContentRegionAvail().x;
        if (gui::waterfall.vfos.empty()) {
            ImGui::TextDisabled("No VFOs. Add a decoder in the Module Manager.");
            return;
        }
        ImGui::TextWrapped("Catch transmissions seen in the spectrum (also short pulses) and lock the VFO on them. VFOs never share a signal.");
        ImGui::Spacing();

        double t = now();
        for (auto& [name, vfo] : gui::waterfall.vfos) {
            Settings& st = settings[name];
            Runtime& rt = runtime[name];
            ImGui::PushID(name.c_str());

            bool changed = false;
            if (ImGui::Checkbox("##en", &st.enabled)) {
                changed = true;
                if (!st.enabled) { rt.locked = false; }
            }
            ImGui::SameLine();
            ImGui::TextUnformatted(name.c_str());
            ImGui::SameLine();
            if (!st.enabled) {
                ImGui::TextDisabled("off");
            }
            else if (rt.locked) {
                ImGui::TextColored(ImVec4(0.3f, 0.9f, 0.4f, 1.0f), "locked %.4f MHz", rt.lockedFreq / 1e6);
                if (t - rt.lastSeen > 0.3) {
                    ImGui::SameLine();
                    ImGui::TextDisabled("(hold %.1f s)", std::max(0.0, st.holdSec - (t - rt.lastSeen)));
                }
            }
            else {
                ImGui::TextColored(ImVec4(0.95f, 0.75f, 0.2f, 1.0f), "searching");
            }

            if (st.enabled && ImGui::TreeNode("Settings")) {
                ImGui::SetNextItemWidth(menuWidth * 0.5f);
                changed |= ImGui::SliderFloat("Threshold", &st.thresholdDb, 3.0f, 40.0f, "%.0f dB");
                ImGui::SetNextItemWidth(menuWidth * 0.5f);
                changed |= ImGui::SliderFloat("Hold", &st.holdSec, 0.2f, 30.0f, "%.1f s");
                ImGui::SetNextItemWidth(menuWidth * 0.5f);
                changed |= ImGui::SliderFloat("Min width", &st.minWidth, 0.02f, 1.0f, "%.2f x BW");
                ImGui::SetNextItemWidth(menuWidth * 0.5f);
                changed |= ImGui::SliderFloat("Max width", &st.maxWidth, 0.5f, 4.0f, "%.2f x BW");
                changed |= ImGui::Checkbox("AFC (follow signal centre)", &st.afc);
                ImGui::SetNextItemWidth(menuWidth * 0.5f);
                changed |= ImGui::InputFloat("Snap", &st.snapKHz, 0.0f, 0.0f, st.snapKHz > 0 ? "%.3f kHz" : "off");
                st.snapKHz = std::max(0.0f, st.snapKHz);
                changed |= ImGui::Checkbox("Search whole band", &st.wholeBand);
                if (!st.wholeBand) {
                    double mhzMin = st.rangeMin / 1e6, mhzMax = st.rangeMax / 1e6;
                    ImGui::SetNextItemWidth(menuWidth * 0.5f);
                    if (ImGui::InputDouble("From MHz", &mhzMin, 0.0, 0.0, "%.4f")) { st.rangeMin = mhzMin * 1e6; changed = true; }
                    ImGui::SetNextItemWidth(menuWidth * 0.5f);
                    if (ImGui::InputDouble("To MHz", &mhzMax, 0.0, 0.0, "%.4f")) { st.rangeMax = mhzMax * 1e6; changed = true; }
                    if (ImGui::Button("Use visible span")) {
                        double c = gui::waterfall.getCenterFrequency() + gui::waterfall.getViewOffset();
                        double v = gui::waterfall.getViewBandwidth();
                        st.rangeMin = c - v / 2.0;
                        st.rangeMax = c + v / 2.0;
                        changed = true;
                    }
                }
                if (rt.locked && ImGui::Button("Release now")) { rt.locked = false; }
                ImGui::TreePop();
            }
            if (changed) { save(name); }
            ImGui::PopID();
        }
        ImGui::Spacing();
        ImGui::TextDisabled("Noise floor %.0f dB, %d signals", noiseFloor, (int)candidates.size());
    }
}
