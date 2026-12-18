#include <gui/auto_lock.h>
#include <gui/gui.h>
#include <gui/style.h>
#include <gui/widgets/waterfall.h>
#include <signal_path/signal_path.h>
#include <core.h>
#include <imgui.h>
#include <gui/smgui.h>
#include <gui/widgets/menu_icons.h>
#include <mutex>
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
        float snapKHz = 0.0f;      // round the catch frequency to this raster, 0 = off
        float minDwell = 5.0f;     // stay at least this long on a caught signal
        float staticSec = 60.0f;   // a signal on air longer than this is steady (carrier, beacon): ignored, 0 = off
    };

    struct Runtime {
        bool locked = false;
        double lockedFreq = 0.0;
        double lastSeen = 0.0; // seconds (steady clock)
        double lastTuned = 0.0;
        double lockTime = 0.0; // when the current signal was caught
    };

    struct Candidate {
        double freq;  // power-weighted centre
        double width; // occupied width
        float peak;   // dB
        double firstSeen = 0.0; // when this transmission started (from its track)
    };

    // a transmission followed over time: a candidate that keeps appearing near the
    // same frequency, with pauses shorter than TRACK_GAP, is the same transmission
    struct Track {
        double freq;
        double firstSeen;
        double lastSeen;
    };
    static constexpr double TRACK_GAP = 1.5;    // s, pauses shorter than this keep a track alive
    static constexpr double PREEXISTING = -1e9; // signals already on air when watching started
    static std::vector<Track> tracks;
    static bool primed = false;
    static std::mutex claimMtx;
    static std::map<std::string, std::string> claims; // VFO -> tool that tunes it now

    static std::map<std::string, Settings> settings;
    static std::map<std::string, Runtime> runtime;
    static std::vector<float> fft;
    static std::vector<float> scratch;
    static std::vector<Candidate> candidates;
    static float noiseFloor = -120.0f;
    static float noiseSpread = 6.0f; // how far noise peaks rise above the floor (90th - 30th percentile)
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
        j["snapKHz"] = s.snapKHz;
        j["minDwell"] = s.minDwell;
        j["staticSec"] = s.staticSec;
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
                if (j.contains("snapKHz")) { s.snapKHz = j["snapKHz"]; }
                if (j.contains("minDwell")) { s.minDwell = j["minDwell"]; }
                if (j.contains("staticSec")) { s.staticSec = j["staticSec"]; }
                settings[name] = s;
            }
        }
        core::configManager.release();
    }

    void claim(const std::string& vfoName, const std::string& owner) {
        std::lock_guard<std::mutex> lck(claimMtx);
        claims[vfoName] = owner;
    }

    void release(const std::string& vfoName) {
        std::lock_guard<std::mutex> lck(claimMtx);
        claims.erase(vfoName);
    }

    std::string claimedBy(const std::string& vfoName) {
        std::lock_guard<std::mutex> lck(claimMtx);
        auto it = claims.find(vfoName);
        return it == claims.end() ? "" : it->second;
    }

    State getState(const std::string& vfoName) {
        auto s = settings.find(vfoName);
        if (s == settings.end() || !s->second.enabled) { return STATE_OFF; }
        if (!claimedBy(vfoName).empty()) { return STATE_PAUSED; }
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

    bool anyEnabled() {
        for (auto& [name, vfo] : gui::waterfall.vfos) {
            auto s = settings.find(name);
            if (s != settings.end() && s->second.enabled) { return true; }
        }
        return false;
    }

    bool anyTuned() {
        for (auto& [name, vfo] : gui::waterfall.vfos) {
            if (getState(name) == STATE_LOCKED) { return true; }
        }
        return false;
    }

    void drawHeaderIcon(ImDrawList* dl, ImVec2 c, float size, ImU32 col, void* ctx) {
        menuicons::drawRadar(dl, c, size, col, anyEnabled(), anyTuned());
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
        auto hi90 = scratch.begin() + scratch.size() * 9 / 10;
        std::nth_element(scratch.begin(), hi90, scratch.end());
        noiseSpread = std::max(1.0f, *hi90 - noiseFloor);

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

    // Match this frame's candidates to the tracks, so each candidate knows when its
    // transmission started. Signals present when watching starts count as old.
    static void updateTracks(double t) {
        std::vector<bool> used(tracks.size(), false);
        for (Candidate& c : candidates) {
            const double tol = std::max(2000.0, c.width * 0.5);
            int bi = -1;
            double bd = tol;
            for (int i = 0; i < (int)tracks.size(); i++) {
                if (used[i]) { continue; }
                const double d = fabs(tracks[i].freq - c.freq);
                if (d < bd) { bd = d; bi = i; }
            }
            if (bi >= 0) {
                used[bi] = true;
                tracks[bi].freq += (c.freq - tracks[bi].freq) * 0.3;
                tracks[bi].lastSeen = t;
                c.firstSeen = tracks[bi].firstSeen;
            }
            else {
                Track tr;
                tr.freq = c.freq;
                tr.firstSeen = primed ? t : PREEXISTING;
                tr.lastSeen = t;
                tracks.push_back(tr);
                used.push_back(true);
                c.firstSeen = tr.firstSeen;
            }
        }
        tracks.erase(std::remove_if(tracks.begin(), tracks.end(), [t](const Track& tr) { return t - tr.lastSeen > TRACK_GAP; }), tracks.end());
        primed = true;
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
        if (!any || !gui::mainWindow.isPlaying()) {
            tracks.clear();
            primed = false;
            return;
        }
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
        updateTracks(t);

        // search range: the part of the band the spectrum window shows
        const double viewC = gui::waterfall.getCenterFrequency() + gui::waterfall.getViewOffset();
        const double viewLo = std::max(start, viewC - gui::waterfall.getViewBandwidth() / 2.0);
        const double viewHi = std::min(start + bw, viewC + gui::waterfall.getViewBandwidth() / 2.0);

        // may this VFO catch candidate c? (strong enough, in range, fitting width,
        // not steady, not listened to by another VFO)
        auto eligible = [&](const Candidate& c, const std::string& name, const ImGui::WaterfallVFO* vfo, const Settings& st) {
            if (c.peak < noiseFloor + st.thresholdDb) { return false; }
            if (c.freq < viewLo || c.freq > viewHi) { return false; } // only what the spectrum shows
            if (c.width < std::max(st.minWidth * vfo->bandwidth, 3.0 * bw / fft.size())) { return false; }
            if (c.width > st.maxWidth * vfo->bandwidth) { return false; }
            if (st.staticSec > 0.0f && t - c.firstSeen > st.staticSec) { return false; }
            for (auto& [oname, ovfo] : gui::waterfall.vfos) {
                if (oname == name) { continue; }
                double of = vfoFreq(oname);
                auto ort = runtime.find(oname);
                if (ort != runtime.end() && ort->second.locked) { of = ort->second.lockedFreq; }
                if (fabs(c.freq - of) < std::max(ovfo->bandwidth, vfo->bandwidth) * 0.5) { return false; }
            }
            return true;
        };
        auto catchSignal = [&](const std::string& name, Settings& st, Runtime& rt, const Candidate& c) {
            double f = c.freq;
            if (st.snapKHz > 0.0f) {
                double sn = st.snapKHz * 1000.0;
                f = round(f / sn) * sn;
            }
            tuneVFO(name, f);
            rt.locked = true;
            rt.lockedFreq = f;
            rt.lastSeen = t;
            rt.lastTuned = t;
            rt.lockTime = t;
            flog::info("Auto tune: '{0}' tuned to a new signal at {1} Hz ({2:.1f} dB above floor)", name, (int64_t)f, c.peak - noiseFloor);
        };

        // 1. locked VFOs: still there? follow (AFC) or release after the hold time
        for (auto& [name, vfo] : gui::waterfall.vfos) {
            auto s = settings.find(name);
            if (s == settings.end() || !s->second.enabled) { continue; }
            Settings& st = s->second;
            Runtime& rt = runtime[name];
            if (!claimedBy(name).empty()) { rt.locked = false; continue; } // the scanner tunes it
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
            else if (t - rt.lastSeen > st.holdSec && t - rt.lockTime >= st.minDwell) {
                rt.locked = false;
            }

            // a new transmission (started after this one was caught) takes over once
            // the minimum stay is up: every new conversation is heard
            if (rt.locked && t - rt.lockTime >= st.minDwell) {
                const Candidate* nw = nullptr;
                for (const Candidate& c : candidates) {
                    if (c.firstSeen <= rt.lockTime) { continue; }
                    if (fabs(c.freq - rt.lockedFreq) <= vfo->bandwidth * 0.5) { continue; }
                    if (!eligible(c, name, vfo, st)) { continue; }
                    if (!nw || c.firstSeen > nw->firstSeen) { nw = &c; }
                }
                if (nw) { catchSignal(name, st, rt, *nw); }
            }
        }

        // 2. free VFOs catch the newest signal nobody else is listening to,
        // the strongest among equally new ones
        for (auto& [name, vfo] : gui::waterfall.vfos) {
            auto s = settings.find(name);
            if (s == settings.end() || !s->second.enabled) { continue; }
            Settings& st = s->second;
            Runtime& rt = runtime[name];
            if (rt.locked || !claimedBy(name).empty()) { continue; }
            const Candidate* best = nullptr;
            for (const Candidate& c : candidates) {
                if (!eligible(c, name, vfo, st)) { continue; }
                if (!best || c.firstSeen > best->firstSeen || (c.firstSeen == best->firstSeen && c.peak > best->peak)) { best = &c; }
            }
            if (best) { catchSignal(name, st, rt, *best); }
        }
    }

    void drawMenu(void* ctx) {
        if (gui::waterfall.vfos.empty()) {
            ImGui::PushTextWrapPos(0.0f);
            ImGui::TextDisabled("No VFOs. Add a decoder in the Module Manager.");
            ImGui::PopTextWrapPos();
            return;
        }
        ImGui::TextWrapped("Tunes to every new transmission in the spectrum window and stays at least the minimum time; steady signals (carriers, beacons) are ignored. VFOs never share a signal.");
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("Made for voice, e.g. on a free amateur band: every new conversation is heard. A new signal takes over once the minimum stay is up.\n"
                              "Für Sprechfunk, z. B. auf einem freien Amateurfunkband: Du bekommst jede neue Unterhaltung mit. Ein neues Signal übernimmt, sobald die Mindestzeit um ist.");
        }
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
                ImGui::TextColored(ImVec4(0.3f, 0.9f, 0.4f, 1.0f), "on %.4f MHz", rt.lockedFreq / 1e6);
                if (t - rt.lastSeen > 0.3) {
                    ImGui::SameLine();
                    ImGui::TextDisabled("(hold %.1f s)", std::max(0.0, st.holdSec - (t - rt.lastSeen)));
                }
            }
            else if (!claimedBy(name).empty()) {
                ImGui::TextColored(ImVec4(0.85f, 0.32f, 0.72f, 1.0f), "paused, %s is scanning", claimedBy(name).c_str());
                if (ImGui::IsItemHovered()) { ImGui::SetTooltip("The scanner tunes this VFO now. Auto tune goes on by itself when the scanner stops.\nDer Scanner stimmt diesen VFO gerade ab. Auto Tune macht von selbst weiter, wenn der Scanner stoppt."); }
            }
            else {
                ImGui::TextColored(ImVec4(0.95f, 0.75f, 0.2f, 1.0f), "searching");
            }

            if (st.enabled) {
                ImGui::Indent();
                const float w = ImGui::GetContentRegionAvail().x;
                auto label = [](const char* en) {
                    ImGui::Spacing();
                    ImGui::TextUnformatted(en);
                };

                // trigger: dB over the live noise floor, with an automatic setting
                label("Trigger level");
                const float autoW = ImGui::CalcTextSize("Auto").x + ImGui::GetStyle().FramePadding.x * 2;
                ImGui::SetNextItemWidth(w - autoW - ImGui::GetStyle().ItemSpacing.x);
                changed |= ImGui::SliderFloat("##thr", &st.thresholdDb, 3.0f, 40.0f, "+%.0f dB over noise");
                ImGui::SameLine();
                if (ImGui::Button("Auto##thr_auto")) {
                    st.thresholdDb = std::clamp(std::round(noiseSpread + 6.0f), 6.0f, 40.0f);
                    changed = true;
                }
                if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Measures the noise now and sets the level 6 dB above its peaks.\nMisst jetzt das Rauschen und legt den Pegel 6 dB über seine Spitzen."); }
                ImGui::TextColored(ImVec4(0.55f, 0.8f, 1.0f, 1.0f), "Noise now %.0f dB  ->  tunes to signals above %.0f dB", noiseFloor, noiseFloor + st.thresholdDb);
                SmGui::Hint("A signal must rise this far above the noise to be tuned to. Lower catches weak stations, higher ignores noise and splatter. Auto measures the noise now.\n"
                            "So weit muss ein Signal über das Rauschen steigen, damit es angesteuert wird. Kleiner erfasst schwache Stationen, größer ignoriert Rauschen und Spritzer. Auto misst jetzt das Rauschen.");

                label("Minimum time per signal");
                ImGui::SetNextItemWidth(w);
                changed |= ImGui::SliderFloat("##dwell", &st.minDwell, 0.0f, 30.0f, "%.0f s");
                SmGui::Hint("Stays at least this long on a signal before jumping to a new one.\n"
                            "Bleibt mindestens so lange auf einem Signal, bevor es zu einem neuen springt.");

                label("Wait after the signal ends");
                ImGui::SetNextItemWidth(w);
                changed |= ImGui::SliderFloat("##hold", &st.holdSec, 0.2f, 30.0f, "%.1f s");
                SmGui::Hint("Keeps listening after a transmission stops, so the answer on the same frequency is heard too.\n"
                            "Hört nach dem Ende einer Sendung weiter zu, damit auch die Antwort auf derselben Frequenz zu hören ist.");

                label("Ignore steady signals after");
                ImGui::SetNextItemWidth(w);
                changed |= ImGui::SliderFloat("##steady", &st.staticSec, 0.0f, 300.0f, st.staticSec > 0 ? "%.0f s on air" : "off");
                SmGui::Hint("A signal on air longer than this without a pause (carrier, beacon, interference) is skipped, as is anything already on air at the start.\n"
                            "Ein Signal, das länger ohne Pause sendet (Träger, Bake, Störung), wird übersprungen, ebenso alles, was beim Start schon sendet.");

                // accepted width, shown in kHz of this VFO's bandwidth
                label("Signal width");
                const double bwk = vfo->bandwidth / 1000.0;
                float wMin = (float)(st.minWidth * bwk), wMax = (float)(st.maxWidth * bwk);
                ImGui::SetNextItemWidth(w);
                if (ImGui::DragFloatRange2("##width", &wMin, &wMax, 0.1f, 0.1f, (float)(bwk * 4.0), "from %.1f kHz", "to %.1f kHz")) {
                    st.minWidth = (float)(std::max(0.1, (double)wMin) / bwk);
                    st.maxWidth = (float)(std::max((double)wMin, (double)wMax) / bwk);
                    changed = true;
                }
                SmGui::Hint("Only signals this wide are tuned to. Narrower ones (carriers, spikes) and wider ones (broadband noise, data) are skipped.\n"
                            "Nur so breite Signale werden angesteuert. Schmalere (Träger, Spitzen) und breitere (Breitbandrauschen, Daten) werden übersprungen.");
                ImGui::TextDisabled("VFO bandwidth %.1f kHz", bwk);

                if (ImGui::TreeNode("More")) {
                    changed |= ImGui::Checkbox("Follow the signal (AFC)", &st.afc);
                    SmGui::Hint("Keeps the VFO centred on a signal that drifts.\nHält den VFO auf einem driftenden Signal mittig.");
                    label("Round to channel raster");
                    ImGui::SetNextItemWidth(w * 0.6f);
                    changed |= ImGui::InputFloat("##snap", &st.snapKHz, 0.0f, 0.0f, st.snapKHz > 0 ? "%.3f kHz" : "off");
                    st.snapKHz = std::max(0.0f, st.snapKHz);
                    SmGui::Hint("E.g. 12.5 puts the VFO exactly on the channel; 0 = off.\nZ. B. 12.5 setzt den VFO genau auf den Kanal; 0 = aus.");
                    ImGui::TreePop();
                }
                ImGui::Spacing();
                if (rt.locked && ImGui::Button("Release now")) { rt.locked = false; }
                ImGui::Unindent();
            }
            if (changed) { save(name); }
            ImGui::PopID();
        }
        ImGui::Spacing();
        ImGui::PushTextWrapPos(0.0f);  // wrap at the menu edge instead of widening it
        ImGui::TextDisabled("%d peaks above the trigger in the band (before the width filter)", (int)candidates.size());
        ImGui::PopTextWrapPos();
    }
}
