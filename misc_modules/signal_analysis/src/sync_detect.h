#pragma once
// Identify a digital radio system by its frame sync word, not by its modulation alone.
// Two systems with the same modulation (DMR, P25 Phase 1, NXDN96 are all 4FSK at 4800 Bd)
// only differ in their framing; finding the sync word repeatedly at the right spacing
// settles which one it is, and the fields next to it (DMR colour code and burst type,
// P25 NAC, POCSAG addresses) come for free.
#include <vector>
#include <complex>
#include <string>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <map>
#include <algorithm>

namespace sync_detect {
    typedef std::complex<float> cf;

    struct Result {
        bool found = false;
        std::string system;      // e.g. "DMR", "POCSAG"
        std::string modulation;  // "4FSK", "2FSK"
        double symbolRate = 0;   // Bd
        std::string summary;     // one line for the list, e.g. "DMR base station, CC 1, 6x CSBK"
        std::string whyEn, whyDe;
        float quality = 0;       // mean correlation of the sync hits (1 = perfect)
        int hits = 0;
    };

    // dibit -> 4FSK level, as DMR, P25 and NXDN map it (01=+3, 00=+1, 10=-1, 11=-3)
    inline std::vector<float> levels(const char* hex) {
        static const float map[4] = { +1, +3, -1, -3 };
        std::vector<float> l;
        for (const char* p = hex; *p; p++) {
            const int v = (*p >= 'A') ? (*p - 'A' + 10) : (*p - '0');
            l.push_back(map[(v >> 2) & 3]);
            l.push_back(map[v & 3]);
        }
        return l;
    }

    // FIR low-pass and decimate to about 48 kHz, then FM discriminator in Hz
    inline std::vector<float> discriminator(const std::vector<cf>& x, double fs, double cutoff, double& fsOut, std::vector<float>* env = nullptr) {
        const int D = std::max(1, (int)(fs / 48000.0));
        fsOut = fs / D;
        const double fc = std::min(cutoff, 0.45 * fsOut) / fs;
        const int nt = std::min(10 * D + 31, 401) | 1;
        std::vector<float> taps(nt);
        double sum = 0;
        for (int k = 0; k < nt; k++) {
            const double m = k - (nt - 1) / 2.0;
            const double sv = m == 0 ? 2 * fc : sin(2 * M_PI * fc * m) / (M_PI * m);
            const double w = 0.54 - 0.46 * cos(2 * M_PI * k / (nt - 1));
            taps[k] = (float)(sv * w);
            sum += taps[k];
        }
        for (auto& t : taps) { t = (float)(t / sum); }
        std::vector<cf> y;
        y.reserve(x.size() / D + 1);
        for (size_t i = nt; i < x.size(); i += D) {
            cf acc(0, 0);
            for (int k = 0; k < nt; k++) { acc += x[i - k] * taps[k]; }
            y.push_back(acc);
        }
        std::vector<float> f(y.size() > 1 ? y.size() - 1 : 0);
        if (env) { env->resize(f.size()); }
        for (size_t i = 1; i < y.size(); i++) {
            f[i - 1] = (float)(std::arg(y[i] * std::conj(y[i - 1])) * fsOut / (2 * M_PI));
            if (env) { (*env)[i - 1] = std::abs(y[i]); }
        }
        return f;
    }

    // remove the carrier offset: median of the discriminator where the signal is on
    inline void removeOffset(std::vector<float>& f, const std::vector<float>& env) {
        if (f.empty()) { return; }
        std::vector<float> e = env;
        std::sort(e.begin(), e.end());
        const float thr = 0.5f * e[e.size() * 98 / 100];
        std::vector<float> on;
        for (size_t i = 0; i < f.size(); i++) { if (env[i] > thr) { on.push_back(f[i]); } }
        if (on.empty()) { return; }
        std::nth_element(on.begin(), on.begin() + on.size() / 2, on.end());
        const float med = on[on.size() / 2];
        for (auto& v : f) { v -= med; }
    }

    // moving average over one symbol (integrate and dump without the dump)
    inline std::vector<float> smooth(const std::vector<float>& f, int len) {
        std::vector<float> s(f.size());
        double acc = 0;
        for (size_t i = 0; i < f.size(); i++) {
            acc += f[i];
            if (i >= (size_t)len) { acc -= f[i - len]; }
            s[i] = (float)(acc / std::min<size_t>(i + 1, len));
        }
        return s;
    }

    // symbols at one timing phase; the moving average ends at the symbol's end
    inline std::vector<float> sample(const std::vector<float>& s, double sps, double phase) {
        std::vector<float> out;
        for (double t = phase + sps - 1; t < (double)s.size(); t += sps) { out.push_back(s[(size_t)t]); }
        return out;
    }

    struct Hit {
        int pos;  // symbol index of the first sync symbol
        float r;  // Pearson correlation
        int pattern;
    };

    // all places where one of the patterns correlates above thr (local best within half a pattern)
    inline std::vector<Hit> findSyncs(const std::vector<float>& sym, const std::vector<std::vector<float>>& pats, float thr) {
        std::vector<Hit> hits;
        for (int p = 0; p < (int)pats.size(); p++) {
            const auto& L = pats[p];
            const int n = (int)L.size();
            if ((int)sym.size() < n) { continue; }
            double lm = 0;
            for (float v : L) { lm += v; }
            lm /= n;
            double ln = 0;
            for (float v : L) { ln += (v - lm) * (v - lm); }
            ln = sqrt(ln);
            for (int i = 0; i + n <= (int)sym.size(); i++) {
                double m = 0;
                for (int k = 0; k < n; k++) { m += sym[i + k]; }
                m /= n;
                double dot = 0, sn = 0;
                for (int k = 0; k < n; k++) {
                    const double d = sym[i + k] - m;
                    dot += d * (L[k] - lm);
                    sn += d * d;
                }
                const float r = (float)(dot / (sqrt(sn) * ln + 1e-12));
                if (r >= thr) { hits.push_back({ i, r, p }); }
            }
        }
        // keep the best hit within each cluster
        std::sort(hits.begin(), hits.end(), [](const Hit& a, const Hit& b) { return a.r > b.r; });
        std::vector<Hit> keep;
        for (auto& h : hits) {
            bool near = false;
            for (auto& k : keep) { if (abs(k.pos - h.pos) < 12) { near = true; break; } }
            if (!near) { keep.push_back(h); }
        }
        std::sort(keep.begin(), keep.end(), [](const Hit& a, const Hit& b) { return a.pos < b.pos; });
        return keep;
    }

    // hits that sit on a common frame grid (spacing a multiple of frame symbols, +-1)
    inline int onGrid(const std::vector<Hit>& h, int frame) {
        if (h.size() < 2) { return (int)h.size(); }
        int best = 1;
        for (size_t a = 0; a < h.size(); a++) {
            int n = 1;
            for (size_t b = 0; b < h.size(); b++) {
                if (a == b) { continue; }
                const int d = abs(h[b].pos - h[a].pos);
                const int r = d % frame;
                if (r <= 1 || r >= frame - 1) { n++; }
            }
            best = std::max(best, n);
        }
        return best;
    }

    // quantise a sampled symbol to the nearest of +-1, +-3 given the outer level
    inline int dibitOf(float v, float outer) {
        const float x = v / (outer / 3.0f);
        if (x >= 2) { return 1; }   // +3 -> 01
        if (x >= 0) { return 0; }   // +1 -> 00
        if (x >= -2) { return 2; }  // -1 -> 10
        return 3;                   // -3 -> 11
    }

    // outer (+-3) level from the sync symbols of a hit
    inline float outerLevel(const std::vector<float>& sym, const Hit& h, const std::vector<float>& L) {
        double a = 0;
        int n = 0;
        for (size_t k = 0; k < L.size(); k++) {
            if (fabs(L[k]) > 2) { a += fabs(sym[h.pos + k]); n++; }
        }
        return n ? (float)(a / n) : 1.0f;
    }

    // best timing phase: the one with the most hits on the grid, then the best correlation
    template <class F>
    inline void bestPhase(const std::vector<float>& sm, double sps, F score) {
        const int steps = std::max(8, std::min(32, (int)(sps * 2)));
        for (int i = 0; i < steps; i++) { score(sample(sm, sps, sps * i / steps)); }
    }

    // DMR slot type: Golay(20,8) = (23,12) Golay with generator 0xC75, shortened to 8 data
    // bits, plus an even parity bit. Returns the 8 data bits, or -1 if more than 3 bits are wrong.
    inline int golay2087(int word) {
        static int table[256] = { -1 };
        if (table[0] == -1) {
            for (int d = 0; d < 256; d++) {
                uint32_t v = (uint32_t)d << 11;
                for (int i = 22; i >= 11; i--) {
                    if (v & (1u << i)) { v ^= 0xC75u << (i - 11); }
                }
                const uint32_t cw23 = ((uint32_t)d << 11) | v;
                const int par = __builtin_popcount(cw23) & 1;
                table[d] = (int)((d << 12) | (v << 1) | par);
            }
        }
        int best = -1, bd = 99;
        for (int d = 0; d < 256; d++) {
            const int dist = __builtin_popcount((unsigned)(table[d] ^ word));
            if (dist < bd) { bd = dist; best = d; }
        }
        return bd <= 3 ? best : -1;
    }

    // ---------------------------------------------------------------- 4FSK at 4800 Bd
    inline bool tryDmr(const std::vector<float>& sm, double fs, Result& res) {
        static const char* names[] = { "BS voice", "BS data", "MS voice", "MS data", "Direct TS1 voice", "Direct TS1 data", "Direct TS2 voice", "Direct TS2 data" };
        static const char* hex[] = { "755FD7DF75F7", "DFF57D75DF5D", "7F7D5DD57DFD", "D5D7F77FD757", "5D577F7757FF", "F7FDD5DDFD55", "7DFFD5F55D5F", "D7557F5FF7F5" };
        static const char* dtype[] = { "PI header", "Voice LC header", "Terminator", "CSBK", "MBC header", "MBC continuation", "Data header", "Rate 1/2 data", "Rate 3/4 data", "Idle", "Rate 1 data", "USB data", "Reserved", "Reserved", "Reserved", "Reserved" };
        std::vector<std::vector<float>> pats;
        for (auto h : hex) { pats.push_back(levels(h)); }
        const double sps = fs / 4800.0;
        std::vector<Hit> best;
        std::vector<float> bestSym;
        int bestGrid = 0;
        double bestEye = -1;
        bestPhase(sm, sps, [&](const std::vector<float>& sym) {
            auto h = findSyncs(sym, pats, 0.85f);
            const int g = onGrid(h, 144);
            // among phases with as many hits, the widest eye: largest outer level times fit
            double eye = 0;
            for (auto& x : h) { eye += x.r * outerLevel(sym, x, pats[x.pattern]); }
            if (g > bestGrid || (g == bestGrid && h.size() >= best.size() && eye > bestEye)) {
                bestEye = eye;
                bestGrid = g;
                best = h;
                bestSym = sym;
            }
        });
        // two hits on the 30 ms slot grid, or one near-perfect hit (a single MS burst)
        const bool ok = bestGrid >= 2 || (best.size() == 1 && best[0].r >= 0.95f);
        if (!ok) { return false; }

        std::map<int, int> cc;
        std::map<std::string, int> kinds;
        int bs = 0, ms = 0, dm = 0;
        double q = 0;
        for (auto& h : best) {
            q += h.r;
            const std::string nm = names[h.pattern];
            if (nm.rfind("BS", 0) == 0) { bs++; }
            else if (nm.rfind("MS", 0) == 0) { ms++; }
            else { dm++; }
            if (nm.find("voice") != std::string::npos) {
                kinds["Voice"]++;
                continue;
            }
            // slot type: 10 bits before and 10 after the sync, Golay(20,8) protected;
            // the 8 data bits are the colour code and the data type
            if (h.pos < 5 || h.pos + 29 > (int)bestSym.size()) { continue; }
            const float outer = outerLevel(bestSym, h, pats[h.pattern]);
            int word = 0;
            for (int k = 0; k < 5; k++) { word = (word << 2) | dibitOf(bestSym[h.pos - 5 + k], outer); }
            for (int k = 0; k < 5; k++) { word = (word << 2) | dibitOf(bestSym[h.pos + 24 + k], outer); }
            const int st = golay2087(word);
            if (st < 0) {
                kinds["unreadable"]++;
                continue;
            }
            cc[(st >> 4) & 15]++;
            kinds[dtype[st & 15]]++;
        }
        int ccBest = -1, ccN = 0;
        for (auto& [k, n] : cc) {
            if (n > ccN) { ccBest = k; ccN = n; }
        }
        std::string station = bs >= ms && bs >= dm ? "base station / repeater" : ms >= dm ? "handheld / mobile" : "direct mode (no repeater)";
        std::string stationDe = bs >= ms && bs >= dm ? "Basisstation / Repeater" : ms >= dm ? "Handfunkgerät / Mobilgerät" : "Direktmodus (ohne Repeater)";
        std::string bursts;
        for (auto& [k, n] : kinds) { bursts += (bursts.empty() ? "" : ", ") + std::to_string(n) + "x " + k; }
        char b[256];
        if (ccBest >= 0) { snprintf(b, sizeof(b), "DMR %s, Color Code %d, %s", bs >= ms && bs >= dm ? "base station" : ms >= dm ? "mobile" : "direct mode", ccBest, bursts.c_str()); }
        else { snprintf(b, sizeof(b), "DMR %s, %s", bs >= ms && bs >= dm ? "base station" : ms >= dm ? "mobile" : "direct mode", bursts.c_str()); }
        res.summary = b;
        res.system = "DMR";
        res.modulation = "4FSK";
        res.symbolRate = 4800;
        res.hits = (int)best.size();
        res.quality = (float)(q / best.size());
        char w[600];
        snprintf(w, sizeof(w),
                 "Verified by the DMR sync word: found %d times (mean correlation %.2f)%s. Sync type: %s. "
                 "The 20 bits around each sync carry the colour code and the burst type.",
                 res.hits, res.quality, bestGrid >= 2 ? ", exactly on the 30 ms slot grid" : "", station.c_str());
        res.whyEn = w;
        snprintf(w, sizeof(w),
                 "Durch das DMR-Synchronwort bestätigt: %d-mal gefunden (mittlere Korrelation %.2f)%s. Sync-Art: %s. "
                 "Die 20 Bit um jedes Sync tragen Farbcode (Color Code) und Burst-Typ.",
                 res.hits, res.quality, bestGrid >= 2 ? ", genau im 30-ms-Zeitschlitzraster" : "", stationDe.c_str());
        res.whyDe = w;
        return true;
    }

    inline bool tryP25(const std::vector<float>& sm, double fs, Result& res) {
        std::vector<std::vector<float>> pats = { levels("5575F5FF77FF") };
        const double sps = fs / 4800.0;
        std::vector<Hit> best;
        std::vector<float> bestSym;
        bestPhase(sm, sps, [&](const std::vector<float>& sym) {
            auto h = findSyncs(sym, pats, 0.85f);
            if (h.size() > best.size()) {
                best = h;
                bestSym = sym;
            }
        });
        if (best.empty() || (best.size() == 1 && best[0].r < 0.95f)) { return false; }
        // NAC: the first 12 bits (6 symbols) after the 24-symbol frame sync
        std::map<int, int> nacs;
        double q = 0;
        for (auto& h : best) {
            q += h.r;
            if (h.pos + 30 > (int)bestSym.size()) { continue; }
            const float outer = outerLevel(bestSym, h, pats[0]);
            int nac = 0;
            for (int k = 0; k < 6; k++) { nac = (nac << 2) | dibitOf(bestSym[h.pos + 24 + k], outer); }
            nacs[nac]++;
        }
        int nac = -1, nN = 0;
        for (auto& [k, n] : nacs) {
            if (n > nN) { nac = k; nN = n; }
        }
        res.system = "P25 Phase 1";
        res.modulation = "4FSK";
        res.symbolRate = 4800;
        res.hits = (int)best.size();
        res.quality = (float)(q / best.size());
        char b[128];
        if (nac >= 0) { snprintf(b, sizeof(b), "P25 Phase 1, NAC %03X, %d frames", nac, res.hits); }
        else { snprintf(b, sizeof(b), "P25 Phase 1, %d frames", res.hits); }
        res.summary = b;
        char w[400];
        snprintf(w, sizeof(w), "Verified by the P25 frame sync: found %d times (mean correlation %.2f). The network access code (NAC) follows each sync.", res.hits, res.quality);
        res.whyEn = w;
        snprintf(w, sizeof(w), "Durch das P25-Rahmensync bestätigt: %d-mal gefunden (mittlere Korrelation %.2f). Nach jedem Sync folgt der Netzzugangscode (NAC).", res.hits, res.quality);
        res.whyDe = w;
        return true;
    }

    // NXDN frame sync is only 10 symbols: demand several hits on the 80 ms frame grid
    inline bool tryNxdn(const std::vector<float>& sm, double fs, double baud, Result& res) {
        std::vector<std::vector<float>> pats = { levels("CDF59") };
        const double sps = fs / baud;
        const int frame = baud > 3000 ? 384 : 192;
        int bestGrid = 0;
        double bq = 0;
        bestPhase(sm, sps, [&](const std::vector<float>& sym) {
            auto h = findSyncs(sym, pats, 0.92f);
            const int g = onGrid(h, frame);
            if (g > bestGrid) {
                bestGrid = g;
                bq = 0;
                for (auto& x : h) { bq += x.r; }
                bq /= std::max<size_t>(1, h.size());
            }
        });
        if (bestGrid < 3) { return false; }
        res.system = baud > 3000 ? "NXDN96" : "NXDN48";
        res.modulation = "4FSK";
        res.symbolRate = baud;
        res.hits = bestGrid;
        res.quality = (float)bq;
        res.summary = res.system + ", " + std::to_string(bestGrid) + " frames";
        char w[400];
        snprintf(w, sizeof(w), "Verified by the NXDN frame sync word: %d times on the 80 ms frame grid.", bestGrid);
        res.whyEn = w;
        snprintf(w, sizeof(w), "Durch das NXDN-Rahmensync bestätigt: %d-mal im 80-ms-Rahmenraster.", bestGrid);
        res.whyDe = w;
        return true;
    }

    // ---------------------------------------------------------------- POCSAG (2FSK)
    inline bool bchOk(uint32_t cw) {
        // BCH(31,21) with generator x^10+x^9+x^8+x^6+x^5+x^3+1, plus even parity over 32 bits
        uint32_t v = cw >> 1;
        for (int i = 30; i >= 10; i--) {
            if (v & (1u << i)) { v ^= 0x769u << (i - 10); }
        }
        if (v != 0) { return false; }
        return (__builtin_popcount(cw) & 1) == 0;
    }

    // e*Message sends one burst at 512 bps and one at 1200 bps: each rate is judged on its own
    inline bool tryPocsag(const std::vector<float>& f, double fs, Result& res) {
        const uint32_t SYNC = 0x7CD215D8, IDLE = 0x7A89C197;
        struct RateRes {
            int rate = 0, batches = 0, good = 0, total = 0, addrs = 0, msgs = 0;
            std::vector<int> rics;
        };
        std::vector<RateRes> found;
        for (int rate : { 512, 1200, 2400 }) {
            const double sps = fs / rate;
            const auto sm = smooth(f, std::max(1, (int)sps));
            const int steps = std::max(4, std::min(16, (int)sps));
            RateRes best;
            best.rate = rate;
            for (int ph = 0; ph < steps; ph++) {
                const auto sym = sample(sm, sps, sps * ph / steps);
                for (int inv = 0; inv < 2; inv++) {
                    std::vector<uint8_t> bits(sym.size());
                    for (size_t i = 0; i < sym.size(); i++) { bits[i] = (uint8_t)(((sym[i] < 0) ? 1 : 0) ^ inv); }
                    uint32_t w = 0;
                    std::vector<size_t> hits;
                    for (size_t i = 0; i < bits.size(); i++) {
                        w = (w << 1) | bits[i];
                        if (i >= 31 && __builtin_popcount(w ^ SYNC) <= 2) { hits.push_back(i + 1); }
                    }
                    if (hits.empty()) { continue; }
                    // the 16 codewords after each sync: idle, or address/message with a valid BCH
                    RateRes r;
                    r.rate = rate;
                    r.batches = (int)hits.size();
                    for (size_t st : hits) {
                        for (int k = 0; k < 16; k++) {
                            if (st + (k + 1) * 32 > bits.size()) { break; }
                            uint32_t cw = 0;
                            for (int j = 0; j < 32; j++) { cw = (cw << 1) | bits[st + k * 32 + j]; }
                            r.total++;
                            if (cw == IDLE) { r.good++; continue; }
                            if (!bchOk(cw)) { continue; }
                            r.good++;
                            if (cw >> 31) { r.msgs++; }
                            else {
                                r.addrs++;
                                const int ric = (int)(((cw >> 13) & 0x3FFFF) << 3) | (k / 2);
                                const int code = (ric << 2) | (int)((cw >> 11) & 3);
                                if (std::find(r.rics.begin(), r.rics.end(), code) == r.rics.end()) { r.rics.push_back(code); }
                            }
                        }
                    }
                    if (r.good > best.good) { best = r; }
                }
            }
            // a sync with <= 2 errors in 32 bits plus at least two valid codewords
            if (best.good >= 2) { found.push_back(best); }
        }
        if (found.empty()) { return false; }
        int batches = 0, addrs = 0, msgs = 0, good = 0, total = 0;
        std::string rates;
        std::vector<int> rics;
        for (auto& r : found) {
            batches += r.batches;
            addrs += r.addrs;
            msgs += r.msgs;
            good += r.good;
            total += r.total;
            rates += (rates.empty() ? "" : " + ") + std::to_string(r.rate);
            for (int c : r.rics) { if (std::find(rics.begin(), rics.end(), c) == rics.end()) { rics.push_back(c); } }
        }
        res.system = "POCSAG";
        res.modulation = "2FSK";
        res.symbolRate = found.back().rate;
        res.hits = batches;
        res.quality = total ? (float)good / total : 0;
        char b[256];
        snprintf(b, sizeof(b), "POCSAG pager %s bps, %d batch%s, %d address%s, %d message words", rates.c_str(), batches, batches == 1 ? "" : "es", addrs, addrs == 1 ? "" : "es", msgs);
        res.summary = b;
        std::string ricList;
        for (size_t i = 0; i < rics.size() && i < 12; i++) { ricList += (i ? ", " : "") + std::to_string(rics[i] >> 5) + "/" + (char)('A' + (rics[i] & 3)); }
        char w[800];
        snprintf(w, sizeof(w),
                 "Verified by the POCSAG sync codeword 0x7CD215D8: %d batches (%s bps), %d of %d codewords pass the BCH check. "
                 "A paging network (in Germany e*Message, formerly Cityruf; also fire brigade alerting). "
                 "It transmits only now and then: with no message queued the channel stays silent. Read the text with the Pager decoder.%s%s",
                 batches, rates.c_str(), good, total, ricList.empty() ? "" : " Addresses (RIC/function): ", ricList.c_str());
        res.whyEn = w;
        snprintf(w, sizeof(w),
                 "Durch das POCSAG-Synchronwort 0x7CD215D8 bestätigt: %d Batches (%s bps), %d von %d Codewörtern bestehen die BCH-Prüfung. "
                 "Ein Funkrufnetz (in Deutschland e*Message, früher Cityruf; auch Feuerwehr-Alarmierung). "
                 "Es sendet nur ab und zu: ohne Nachricht bleibt der Kanal stumm. Den Text liest der Pager-Decoder.%s%s",
                 batches, rates.c_str(), good, total, ricList.empty() ? "" : " Adressen (RIC/Funktion): ", ricList.c_str());
        res.whyDe = w;
        return true;
    }

    // x: the capture with the signal at 0 Hz, fs its sample rate
    inline Result detect(const std::vector<cf>& x, double fs) {
        Result res;
        if (x.size() < 2048 || fs < 9600) { return res; }

        // 4FSK at 4800 Bd: 12.5 kHz channel, +-1.944 kHz outer deviation
        {
            double fsD;
            std::vector<float> env;
            auto f = discriminator(x, fs, 5500, fsD, &env);
            removeOffset(f, env);
            // half a symbol: enough against noise, little smearing between symbols
            const auto sm = smooth(f, std::max(1, (int)(fsD / 4800.0 / 2)));
            if (tryDmr(sm, fsD, res) || tryP25(sm, fsD, res) || tryNxdn(sm, fsD, 4800, res)) {
                res.found = true;
                return res;
            }
            const auto sm2 = smooth(f, std::max(1, (int)(fsD / 2400.0 / 2)));
            if (tryNxdn(sm2, fsD, 2400, res)) {
                res.found = true;
                return res;
            }
        }
        // 2FSK pager: +-4.5 kHz deviation
        {
            double fsD;
            std::vector<float> env;
            auto f = discriminator(x, fs, 8000, fsD, &env);
            removeOffset(f, env);
            if (tryPocsag(f, fsD, res)) {
                res.found = true;
                return res;
            }
        }
        return res;
    }
}
