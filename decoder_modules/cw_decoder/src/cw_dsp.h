#pragma once
// CW (Morse code) receiver DSP, shared by the live module (main.cpp) and the offline decoder (offline.h).
// Standard library only, no global state (thread-safe as long as each thread uses its own Decoder).
//
// Signal chain (input: complex baseband at any rate, ~12 .. 24 kHz):
//   [AM-tone mode: envelope |iq| - DC]  ->  carrier/tone finder (FFT, averaged, slow tracking)
//   -> NCO mix to 0 Hz -> decimating low-pass to ~1 kHz "ticks" -> narrow low-pass (50..500 Hz wide)
//   -> envelope -> adaptive threshold (noise floor from key-up percentiles + signal level, hysteresis)
//   -> debounce -> mark/space durations -> speed estimate (2-cluster of marks) -> dit/dah, gaps -> ITU table
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <deque>
#include <functional>
#include <string>
#include <utility>
#include <vector>

namespace cwdsp {
    using cf = std::complex<float>;
    constexpr double PI = 3.14159265358979323846;

    // ------------------------------------------------------------------------------------------------
    // Morse table (ITU + common extensions). Ambiguous codes: .-.-. = <AR> (also '+'), -...- = '=' (<BT>),
    // -.--. = <KN> (also '('), .-... = <AS> (also '&').
    struct MorseEntry {
        const char* pat;
        const char* txt;
    };
    static const MorseEntry MORSE_TABLE[] = {
        { ".-", "A" }, { "-...", "B" }, { "-.-.", "C" }, { "-..", "D" }, { ".", "E" }, { "..-.", "F" },
        { "--.", "G" }, { "....", "H" }, { "..", "I" }, { ".---", "J" }, { "-.-", "K" }, { ".-..", "L" },
        { "--", "M" }, { "-.", "N" }, { "---", "O" }, { ".--.", "P" }, { "--.-", "Q" }, { ".-.", "R" },
        { "...", "S" }, { "-", "T" }, { "..-", "U" }, { "...-", "V" }, { ".--", "W" }, { "-..-", "X" },
        { "-.--", "Y" }, { "--..", "Z" },
        { "-----", "0" }, { ".----", "1" }, { "..---", "2" }, { "...--", "3" }, { "....-", "4" },
        { ".....", "5" }, { "-....", "6" }, { "--...", "7" }, { "---..", "8" }, { "----.", "9" },
        { ".-.-.-", "." }, { "--..--", "," }, { "..--..", "?" }, { "-..-.", "/" }, { "-...-", "=" },
        { "-....-", "-" }, { "-.--.-", ")" }, { ".----.", "'" }, { ".-..-.", "\"" }, { "---...", ":" },
        { "-.-.-.", ";" }, { ".--.-.", "@" }, { "-.-.--", "!" }, { "..--.-", "_" }, { "...-..-", "$" },
        { ".-.-.", "<AR>" }, { "...-.-", "<SK>" }, { "-.--.", "<KN>" }, { ".-...", "<AS>" },
        { "-...-.-", "<BK>" }, { "...---...", "<SOS>" }, { "...-.", "<SN>" }, { "-.-.-", "<KA>" },
        { ".-.-", "\xC3\x84" },  // Ä
        { "---.", "\xC3\x96" },  // Ö
        { "..--", "\xC3\x9C" },  // Ü
        { "----", "CH" }, { "..-..", "\xC3\x89" }, // É
    };

    // Returns the text for a dit/dah pattern or nullptr if unknown. 8+ dits = <HH> (error).
    inline const char* morseLookup(const std::string& pat) {
        if (pat.size() >= 8 && pat.size() <= 12 && pat.find('-') == std::string::npos) { return "<HH>"; }
        for (const auto& e : MORSE_TABLE) {
            if (pat == e.pat) { return e.txt; }
        }
        return nullptr;
    }

    // ------------------------------------------------------------------------------------------------
    // Helpers
    inline std::vector<float> lowpassTaps(int taps, double cutoff, double fs) {
        if (taps < 1) { taps = 1; }
        std::vector<float> t(taps);
        const double fc = cutoff / fs;
        const double m = (taps - 1) / 2.0;
        double sum = 0.0;
        for (int i = 0; i < taps; i++) {
            double x = i - m;
            double s = (std::fabs(x) < 1e-9) ? 2.0 * fc : std::sin(2.0 * PI * fc * x) / (PI * x);
            double w = (taps > 1) ? 0.42 - 0.5 * std::cos(2.0 * PI * i / (taps - 1)) + 0.08 * std::cos(4.0 * PI * i / (taps - 1)) : 1.0;
            t[i] = (float)(s * w);
            sum += t[i];
        }
        for (auto& v : t) { v = (float)(v / sum); }
        return t;
    }

    // Complex FIR with a fixed-capacity history, so the tap count can change without losing the history.
    class FirC {
    public:
        explicit FirC(size_t cap = 256) : C(cap), buf(2 * cap, cf(0.0f)) {}
        void setTaps(const std::vector<float>& t) {
            taps = t;
            if (taps.size() > C) { taps.resize(C); }
        }
        void clear() { std::fill(buf.begin(), buf.end(), cf(0.0f)); pos = 0; }
        void push(cf x) {
            buf[pos] = x;
            buf[pos + C] = x;
            if (++pos == C) { pos = 0; }
        }
        cf dot() const {
            const size_t L = taps.size();
            const cf* p = &buf[pos + C - L]; // last L samples, oldest first
            float re = 0.0f, im = 0.0f;
            for (size_t k = 0; k < L; k++) {
                re += taps[k] * p[k].real();
                im += taps[k] * p[k].imag();
            }
            return cf(re, im);
        }
        size_t length() const { return taps.size(); }

    private:
        size_t C;
        std::vector<cf> buf;
        std::vector<float> taps;
        size_t pos = 0;
    };

    // Radix-2 FFT with precomputed twiddles
    class FFT {
    public:
        void init(size_t n) {
            N = n;
            tw.resize(N / 2);
            for (size_t i = 0; i < N / 2; i++) { tw[i] = cf((float)std::cos(-2.0 * PI * i / N), (float)std::sin(-2.0 * PI * i / N)); }
            rev.resize(N);
            int bits = 0;
            while ((size_t(1) << bits) < N) { bits++; }
            for (size_t i = 0; i < N; i++) {
                size_t r = 0;
                for (int b = 0; b < bits; b++) {
                    if (i & (size_t(1) << b)) { r |= size_t(1) << (bits - 1 - b); }
                }
                rev[i] = r;
            }
        }
        void run(cf* a) const {
            for (size_t i = 0; i < N; i++) {
                if (i < rev[i]) { std::swap(a[i], a[rev[i]]); }
            }
            for (size_t len = 2; len <= N; len <<= 1) {
                size_t step = N / len;
                for (size_t i = 0; i < N; i += len) {
                    for (size_t j = 0; j < len / 2; j++) {
                        cf u = a[i + j];
                        cf v = a[i + j + len / 2] * tw[j * step];
                        a[i + j] = u + v;
                        a[i + j + len / 2] = u - v;
                    }
                }
            }
        }

    private:
        size_t N = 0;
        std::vector<cf> tw;
        std::vector<size_t> rev;
    };

    // ------------------------------------------------------------------------------------------------
    // Carrier / tone finder: averaged power spectrum over a search range, picks the strongest *keyed* peak
    // (score = mean power x min(1, 3 x coefficient of variation), so a steady carrier/birdie loses against a
    // keyed signal), refines it by parabolic interpolation and tracks it slowly. A different peak must be
    // clearly stronger for ~0.4 s before the tracker jumps to it.
    class CarrierFinder {
    public:
        void init(double fs, double fmin, double fmax, double centreWeightHz, double tau = 1.0) {
            this->fs = fs;
            N = 256;
            while ((double)N < fs / 6.0) { N <<= 1; }
            hop = N / 2;
            fft.init(N);
            win.resize(N);
            for (size_t i = 0; i < N; i++) { win[i] = (float)(0.5 - 0.5 * std::cos(2.0 * PI * i / N)); }
            buf.assign(N, cf(0.0f));
            tmp.assign(N, cf(0.0f));
            avg.assign(N, 0.0f);
            avg2.assign(N, 0.0f);
            this->tau = tau;
            setRange(fmin, fmax, centreWeightHz);
            reset();
        }
        void setRange(double fmin, double fmax, double centreWeightHz) {
            const double df = fs / N;
            imin = (int)std::ceil(fmin / df);
            imax = (int)std::floor(fmax / df);
            const int lim = (int)N / 2 - 2;
            imin = std::max(imin, -lim);
            imax = std::min(imax, lim);
            cw = centreWeightHz;
        }
        void reset() {
            std::fill(avg.begin(), avg.end(), 0.0f);
            std::fill(avg2.begin(), avg2.end(), 0.0f);
            fill = 0;
            frames = 0;
            isLocked = false;
            jumpCount = 0;
            weakTime = 0.0;
            version++;
        }
        void setFreq(double f) {
            freqHz = f;
            isLocked = true;
            version++;
        }
        void push(cf x) {
            buf[fill++] = x;
            if (fill == N) {
                analyse();
                std::memmove(buf.data(), buf.data() + hop, (N - hop) * sizeof(cf));
                fill = N - hop;
            }
        }
        bool locked() const { return isLocked; }
        double freq() const { return freqHz; }
        uint32_t changes() const { return version; } // increments whenever freq()/locked() changes
        bool jumpedFlag() {
            bool j = jumped;
            jumped = false;
            return j;
        }

    private:
        double binFreq(double i) const { return i * fs / (double)N; }
        size_t bin(int i) const { return (size_t)((i + (int)N) % (int)N); }
        double weight(int i) const {
            if (cw <= 0.0) { return 1.0; }
            double f = binFreq(i) / cw;
            return 1.0 / (1.0 + f * f);
        }
        double score(int i) const {
            size_t k = bin(i);
            double m = avg[k];
            if (m <= 0.0) { return 0.0; }
            double var = std::max(0.0, (double)avg2[k] - m * m);
            double cv = std::sqrt(var) / m;
            return m * std::min(1.0, 3.0 * cv) * weight(i);
        }

        void analyse() {
            for (size_t i = 0; i < N; i++) { tmp[i] = buf[i] * win[i]; }
            fft.run(tmp.data());
            frames++;
            const double hopSec = (double)hop / fs;
            const float a = (float)std::max(1.0 / frames, std::min(1.0, hopSec / tau));
            for (int i = imin; i <= imax; i++) {
                size_t k = bin(i);
                float p = std::norm(tmp[k]);
                avg[k] += a * (p - avg[k]);
                avg2[k] += a * (p * p - avg2[k]);
            }
            if (frames < MIN_FRAMES || imax - imin < 8) { return; }

            // Noise reference: median of the range
            med.clear();
            for (int i = imin; i <= imax; i++) { med.push_back(avg[bin(i)]); }
            std::nth_element(med.begin(), med.begin() + med.size() / 2, med.end());
            const double noise = std::max(1e-30, (double)med[med.size() / 2]);

            int best = INT32_MIN;
            double bestScore = 0.0;
            for (int i = imin + 1; i < imax; i++) {
                size_t k = bin(i);
                if (avg[k] < MIN_PROM * noise) { continue; }
                if (avg[k] < avg[bin(i - 1)] || avg[k] < avg[bin(i + 1)]) { continue; } // local maxima only
                double s = score(i);
                if (s > bestScore) {
                    bestScore = s;
                    best = i;
                }
            }
            if (best == INT32_MIN) {
                if (isLocked) {
                    weakTime += hopSec;
                    if (weakTime > 4.0) {
                        isLocked = false;
                        version++;
                    }
                }
                return;
            }
            weakTime = 0.0;

            // Parabolic interpolation on log power
            double l0 = std::log(std::max(1e-30f, avg[bin(best - 1)]));
            double l1 = std::log(std::max(1e-30f, avg[bin(best)]));
            double l2 = std::log(std::max(1e-30f, avg[bin(best + 1)]));
            double den = l0 - 2.0 * l1 + l2;
            double d = (std::fabs(den) > 1e-12) ? 0.5 * (l0 - l2) / den : 0.0;
            d = std::max(-0.5, std::min(0.5, d));
            const double fc = binFreq(best + d);

            if (!isLocked) {
                freqHz = fc;
                isLocked = true;
                jumpCount = 0;
                version++;
                return;
            }
            const double df = fs / N;
            if (std::fabs(fc - freqHz) <= 3.0 * df) {
                double nf = freqHz + 0.3 * (fc - freqHz);
                if (std::fabs(nf - freqHz) > 0.05) {
                    freqHz = nf;
                    version++;
                }
                jumpCount = 0;
                return;
            }
            int cur = (int)std::lround(freqHz / df);
            double curScore = (cur > imin && cur < imax) ? score(cur) : 0.0;
            if (bestScore > 2.0 * curScore) {
                if (++jumpCount >= 4) {
                    freqHz = fc;
                    jumpCount = 0;
                    jumped = true;
                    version++;
                }
            }
            else { jumpCount = 0; }
        }

        static constexpr int MIN_FRAMES = 6;
        static constexpr double MIN_PROM = 5.0;

        double fs = 12000.0, tau = 1.0, cw = 0.0;
        size_t N = 2048, hop = 1024, fill = 0;
        int imin = 0, imax = 0;
        FFT fft;
        std::vector<float> win, avg, avg2, med;
        std::vector<cf> buf, tmp;
        long frames = 0;
        bool isLocked = false, jumped = false;
        int jumpCount = 0;
        double weakTime = 0.0;
        double freqHz = 0.0;
        uint32_t version = 0;
    };

    // ------------------------------------------------------------------------------------------------
    struct Stats {
        int chars = 0;      // valid characters
        int bad = 0;        // unknown patterns ('*')
        int elements = 0;   // marks in valid characters
        int dits = 0, dahs = 0;
        int marks = 0;      // classified marks
        int consistent = 0; // marks within tolerance of 1 or 3 units
        int longMarks = 0;  // marks far too long for a dah (carrier, OOK bursts)
        int gaps = 0;       // gaps between marks
        int gapsConsistent = 0; // gaps near 1 or 3 units, or >= 5 units
    };

    // Plausibility of a decoded Morse string: enough valid characters, few unknowns, both dits and dahs,
    // timing consistent with one speed, and not just a stream of single-element characters (noise -> E/T).
    inline bool plausible(const Stats& s) {
        const int total = s.chars + s.bad;
        if (s.chars < 4) { return false; }
        if (s.bad * 4 >= total) { return false; }
        if (s.dits < 2 || s.dahs < 2) { return false; }
        if ((double)s.elements < 1.8 * s.chars) { return false; }
        if ((double)s.consistent < 0.8 * s.marks) { return false; }
        if ((double)s.gapsConsistent < 0.8 * s.gaps) { return false; }
        if (s.dits > 3 * s.dahs + 3) { return false; } // noise blips decode as runs of dits (E, I, S, H, 5)
        if (s.longMarks > s.chars) { return false; }
        return true;
    }

    inline float confidence(const Stats& s) {
        const int total = s.chars + s.bad;
        if (total == 0) { return 0.0f; }
        float ratio = (float)s.chars / (float)total;
        float timing = s.marks ? (float)s.consistent / (float)s.marks : 0.0f;
        if (s.gaps) { timing *= (float)s.gapsConsistent / (float)s.gaps; }
        float amount = std::min(1.0f, (float)s.chars / 12.0f);
        float c = ratio * timing * (0.5f + 0.5f * amount);
        if (!plausible(s)) { c = std::min(c, 0.3f); }
        return std::max(0.0f, std::min(0.98f, c));
    }

    // ------------------------------------------------------------------------------------------------
    // Morse timing layer: marks/gaps (seconds) -> characters.
    class Morse {
    public:
        std::function<void(const std::string&)> emit;
        std::function<void()> idle;

        void reset() {
            marks.clear();
            gaps.clear();
            pending.clear();
            cur.clear();
            locked = !autoWpm;
            if (autoWpm) { unit = initUnit; }
            delta = 0.0;
            goodFit = false;
            needSpace = false;
            emittedSinceIdle = false;
            st = Stats();
        }
        void setSpeed(bool autoMode, double wpm) {
            autoWpm = autoMode;
            if (!autoWpm) {
                unit = 1.2 / std::max(5.0, std::min(60.0, wpm));
                if (!locked) {
                    locked = true;
                    replay();
                }
            }
        }

        void onMark(double m) {
            const double lim = locked ? std::max(7.5 * unit, 0.25) : 2.0;
            if (m > lim) {
                st.longMarks++;
                cur.clear();
                if (!locked) { pending.push_back({ true, -1.0 }); }
                return;
            }
            marks.push_back(m);
            if (marks.size() > 32) { marks.pop_front(); }
            estimate();
            if (!locked) {
                pending.push_back({ true, m });
                tryLock(false);
            }
            else { cur.push_back(m); }
        }

        void onGap(double g) {
            if (g < 2.5) {
                gaps.push_back(g);
                if (gaps.size() > 32) { gaps.pop_front(); }
            }
            if (!locked) {
                pending.push_back({ false, g });
                return;
            }
            countGap(g);
            gapDecision(g);
        }

        // Called continuously during key-up with the time since the last key-up edge
        void onSilence(double up) {
            if (!locked) {
                bool anyMark = false;
                for (auto& p : pending) { anyMark |= (p.first && p.second > 0.0); }
                if (anyMark && up > std::max(2.0, 20.0 * unit)) {
                    tryLock(true);
                }
                if (!locked) { return; }
            }
            gapDecision(up);
            if (emittedSinceIdle && up >= std::max(2.5, 15.0 * unit)) {
                emittedSinceIdle = false;
                if (idle) { idle(); }
            }
        }

        // End of data: decode what is buffered. A character still open (its closing gap not yet seen) may be cut
        // off by the end of the recording, so it is dropped.
        void flush() {
            if (!locked) { tryLock(true); }
            cur.clear();
        }

        double initUnit = 0.06; // dot length assumed before the speed is known, s
        double unit = 0.06;  // dot length, s
        double delta = 0.0;  // mark lengthening by the filter/threshold, s (gaps are shortened by the same)
        bool locked = false; // speed known, decoding live
        bool autoWpm = true;
        Stats st;

    private:
        void countGap(double g) {
            const double r = (g + delta) / unit;
            st.gaps++;
            if ((r >= 0.5 && r <= 1.6) || (r >= 2.2 && r <= 4.2) || r >= 5.0) { st.gapsConsistent++; }
        }

        void gapDecision(double g) {
            const double gc = g + delta;
            if (!cur.empty() && gc >= 2.0 * unit) { finalizeChar(); }
            if (needSpace && gc >= 5.0 * unit) {
                needSpace = false;
                if (emit) { emit(" "); }
            }
        }

        // Robust fit of unit u and mark lengthening d to the recent marks and gaps: corrected marks (m - d) / u
        // should be near 1 or 3, corrected gaps (g + d) / u near 1, 3 or 7. Loss = sum of squared relative
        // errors, capped so glitches (noise blips, dropouts) cannot pull the estimate. Coarse grid + refinement.
        double fitLoss(double u, double df, const std::vector<double>& m, const std::vector<double>& g, int* nDit, int* nDah) const {
            const double d = df * u;
            double L = 0.0;
            for (double v : m) {
                const double r = (v - d) / u;
                const double T = (r < 1.732) ? 1.0 : 3.0;
                const double e = (r - T) / T;
                L += std::min(e * e, 0.09);
                if (nDit) { (T < 2.0 ? *nDit : *nDah)++; }
            }
            for (double v : g) {
                const double r = (v + d) / u;
                double e;
                if (r > 10.0) { e = 0.15; } // pause: neutral
                else {
                    const double T = (r < 1.732) ? 1.0 : (r < 4.583 ? 3.0 : 7.0);
                    e = (r - T) / T;
                }
                L += 0.5 * std::min(e * e, 0.09);
            }
            return L;
        }

        void estimate() {
            if (marks.size() < 3) { return; }
            std::vector<double> m(marks.begin(), marks.end());
            std::vector<double> g;
            for (double v : gaps) { g.push_back(v); }
            if (!autoWpm) {
                double bestL = 1e30, bestD = delta;
                for (double df = -0.3; df <= 0.6001; df += 0.025) {
                    double L = fitLoss(unit, df, m, g, nullptr, nullptr);
                    if (L < bestL) {
                        bestL = L;
                        bestD = df * unit;
                    }
                }
                delta = bestD;
                return;
            }
            double bestL = 1e30, bu = unit, bd = 0.0;
            for (double u = 0.02; u <= 0.245; u *= 1.06) {
                for (double df = -0.3; df <= 0.6001; df += 0.15) {
                    double L = fitLoss(u, df, m, g, nullptr, nullptr);
                    if (L < bestL) {
                        bestL = L;
                        bu = u;
                        bd = df;
                    }
                }
            }
            const double u0 = bu, d0 = bd;
            for (double u = u0 / 1.06; u <= u0 * 1.061; u *= 1.01) {
                for (double df = d0 - 0.15; df <= d0 + 0.1501; df += 0.025) {
                    double L = fitLoss(u, df, m, g, nullptr, nullptr);
                    if (L < bestL) {
                        bestL = L;
                        bu = u;
                        bd = df;
                    }
                }
            }
            int nDit = 0, nDah = 0;
            fitLoss(bu, bd, m, g, &nDit, &nDah);
            const double meanLoss = bestL / (double)(m.size() + 0.5 * g.size());
            goodFit = nDit >= 2 && nDah >= 2 && meanLoss < 0.03;
            unit = std::max(0.02, std::min(0.24, bu));
            delta = bd * unit;
        }

        void tryLock(bool force) {
            if (!(force || (marks.size() >= 8 && goodFit) || marks.size() >= 16)) { return; }
            locked = true;
            replay();
        }

        // Decode the elements buffered before the speed was known. Glitches (marks or gaps shorter than 0.35 units,
        // i.e. noise blips in a gap or dropouts in a mark) are merged into their neighbours first.
        void replay() {
            std::vector<std::pair<bool, double>> p;
            for (auto& e : pending) {
                const bool glitchMark = e.first && e.second >= 0.0 && (e.second - delta) / unit < 0.35;
                const bool glitchGap = !e.first && (e.second + delta) / unit < 0.35;
                const bool prevMark = !p.empty() && p.back().first && p.back().second >= 0.0;
                const bool prevGap = !p.empty() && !p.back().first;
                if (glitchMark) {
                    if (prevGap) {
                        p.back().second += e.second;
                        mergeNext = true;
                    }
                    continue;
                }
                if (glitchGap && prevMark) {
                    p.back().second += e.second;
                    mergeNext = true;
                    continue;
                }
                if (mergeNext && !p.empty() && p.back().first == e.first && e.second >= 0.0 && p.back().second >= 0.0) {
                    p.back().second += e.second;
                    mergeNext = false;
                    continue;
                }
                mergeNext = false;
                p.push_back(e);
            }
            mergeNext = false;
            pending.clear();
            for (auto& e : p) {
                if (e.first) {
                    if (e.second < 0.0) { cur.clear(); }
                    else { cur.push_back(e.second); }
                }
                else {
                    countGap(e.second);
                    gapDecision(e.second);
                }
            }
        }

        void finalizeChar() {
            std::string pat;
            for (double m : cur) {
                const double r = (m - delta) / unit;
                pat += (r < 2.0) ? '.' : '-';
                st.marks++;
                if ((r > 0.4 && r < 1.7) || (r > 2.0 && r < 4.6)) { st.consistent++; }
            }
            const char* t = (pat.size() <= 12) ? morseLookup(pat) : nullptr;
            if (t) {
                st.chars++;
                st.elements += (int)pat.size();
                for (char c : pat) {
                    if (c == '.') { st.dits++; }
                    else { st.dahs++; }
                }
                if (emit) { emit(t); }
            }
            else {
                st.bad++;
                if (emit) { emit("*"); }
            }
            cur.clear();
            needSpace = true;
            emittedSinceIdle = true;
        }

        std::deque<double> marks, gaps;
        std::vector<std::pair<bool, double>> pending; // before speed lock: (isMark, duration), mark -1 = break
        std::vector<double> cur;
        bool goodFit = false;
        bool mergeNext = false;
        bool needSpace = false;
        bool emittedSinceIdle = false;
    };

    // ------------------------------------------------------------------------------------------------
    struct Options {
        bool autoFreq = true;
        double manualFreq = 0.0;  // CW: carrier offset from the centre, Hz; AM tone: audio tone, Hz
        bool autoWpm = true;
        double manualWpm = 20.0;
        double filterBw = 0.0;    // narrow filter width, Hz; 0 = auto from the speed
        bool amTone = false;      // AM envelope demodulation, then tone detection (VOR/NDB idents, MCW)
        float sensitivity = 0.5f; // 0 (fewer false marks) .. 1 (weak signals)
        double searchHz = 1400.0; // CW mode: carrier search range +-Hz around the centre
        double wpmHint = 0.0;     // expected speed before it is measured (sets the initial filter), 0 = none
        double lookahead = 0.6;   // s the carrier finder runs ahead of the keyer (live: first marks not lost)
    };

    class Decoder {
    public:
        std::function<void(const std::string&)> onText; // a character, prosign or " " (word gap)
        std::function<void()> onIdle;                   // transmission paused after text

        Decoder() : fir1(512), fir2(256) {}

        void init(double fs, const Options& o) {
            this->fs = fs;
            opt = o;
            D = std::max(1, (int)std::lround(fs / 1000.0));
            fsT = fs / D;
            dtT = 1.0 / fsT;
            int L1 = ((int)std::ceil(0.011 * fs)) | 1;
            L1 = std::min(L1, 511);
            fir1.setTaps(lowpassTaps(L1, 400.0, fs));
            morse.emit = [this](const std::string& s) {
                if (onText) { onText(s); }
            };
            morse.idle = [this]() {
                if (onIdle) { onIdle(); }
            };
            configureFinder();
            reset();
        }

        void setOptions(const Options& o) {
            const bool modeChanged = o.amTone != opt.amTone || o.searchHz != opt.searchHz || o.autoFreq != opt.autoFreq ||
                                     o.lookahead != opt.lookahead;
            const bool freqChanged = !o.autoFreq && o.manualFreq != opt.manualFreq;
            opt = o;
            morse.setSpeed(opt.autoWpm, opt.manualWpm);
            if (modeChanged) {
                configureFinder();
                reset();
                return;
            }
            if (freqChanged) {
                finder.reset();
                applyFreq();
            }
            updateFilter(true);
        }

        void reset() {
            finder.reset();
            fir1.clear();
            fir2.clear();
            morse.autoWpm = opt.autoWpm;
            morse.initUnit = (opt.wpmHint > 0.0) ? 1.2 / std::max(5.0, std::min(60.0, opt.wpmHint)) : 0.06;
            morse.reset();
            morse.setSpeed(opt.autoWpm, opt.manualWpm);
            decCnt = 0;
            t = 0.0;
            dc = 0.0;
            dcInit = false;
            hist.assign(HIST_N, 0.0f);
            histPos = histCount = histDec = statTick = 0;
            noiseMed = 0.0f;
            sig = 0.0f;
            ready = false;
            rawState = state = false;
            debCnt = 0;
            haveUp = false;
            tUp = tDown = 0.0;
            upTicks = 0;
            curBw = 0.0;
            updateFilter(true);
            applyFreq();
            renorm = 0;
            const size_t dl = opt.autoFreq ? (size_t)std::lround(std::max(0.0, opt.lookahead) * fs) : 0;
            delay.assign(dl, cf(0.0f));
            delayPos = 0;
        }

        // Offline use: lock the carrier/tone from the whole buffer before decoding it
        void preset(const cf* x, size_t n) {
            if (!opt.autoFreq || n == 0) { return; }
            CarrierFinder f2;
            double fmin, fmax, cwt;
            finderRange(fmin, fmax, cwt);
            f2.init(fs, fmin, fmax, cwt, 1e9);
            double d = 0.0;
            bool di = false;
            for (size_t i = 0; i < n; i++) { f2.push(frontEnd(x[i], d, di)); }
            if (f2.locked()) {
                finder.setFreq(f2.freq());
                applyFreq();
            }
        }

        void process(const cf* x, size_t n) {
            for (size_t i = 0; i < n; i++) {
                cf s = frontEnd(x[i], dc, dcInit);
                if (opt.autoFreq) {
                    finder.push(s);
                    if (finder.changes() != finderVersion) {
                        applyFreq();
                        if (finder.jumpedFlag()) { sig = 0.0f; }
                    }
                }
                if (!delay.empty()) {
                    // look-ahead: the finder sees the signal before the keyer, so the first marks are not lost
                    cf old = delay[delayPos];
                    delay[delayPos] = s;
                    if (++delayPos == delay.size()) { delayPos = 0; }
                    s = old;
                }
                mixAndFilter(s);
            }
        }

        void flush() {
            // drain the look-ahead delay line, then finish the last character
            for (size_t i = 0; i < delay.size(); i++) {
                cf old = delay[delayPos];
                delay[delayPos] = cf(0.0f);
                if (++delayPos == delay.size()) { delayPos = 0; }
                mixAndFilter(old);
            }
            morse.flush();
        }

    private:
        void mixAndFilter(cf s) {
            cf y = s * cf((float)rot.real(), (float)rot.imag());
            rot *= rotStep;
            if (++renorm >= 4096) {
                renorm = 0;
                rot /= std::abs(rot);
            }
            fir1.push(y);
            if (++decCnt >= D) {
                decCnt = 0;
                tick(fir1.dot());
            }
        }

    public:

        // Offline use: after a pre-roll over the start of a recording (noise floor, signal level and carrier are
        // then known) restart the timing and the Morse layer, so the recording can be decoded from its first mark.
        void rewind() {
            fir1.clear();
            fir2.clear();
            morse.reset();
            morse.setSpeed(opt.autoWpm, opt.manualWpm);
            decCnt = 0;
            t = WARMUP; // noise floor already valid
            rawState = state = false;
            debCnt = 0;
            haveUp = false;
            tUp = tDown = 0.0;
            upTicks = 0;
            dcInit = false;
        }

        // Status (read by the owner thread; the live module copies them into atomics)
        double wpm() const { return 1.2 / morse.unit; }
        bool speedLocked() const { return morse.locked; }
        bool carrierLocked() const { return opt.autoFreq ? finder.locked() : true; }
        double freq() const { return mixFreq; }
        bool keyDown() const { return state; }
        float snrDb() const {
            if (!ready || noiseMed <= 0.0f || sig <= noiseMed) { return 0.0f; }
            return 20.0f * std::log10(sig / noiseMed);
        }
        double filterBw() const { return curBw; }
        const Stats& stats() const { return morse.st; }
        const Options& options() const { return opt; }

    private:
        cf frontEnd(cf s, double& d, bool& di) const {
            if (!opt.amTone) { return s; }
            const double a = std::abs(s);
            if (!di) {
                d = a;
                di = true;
            }
            d += dcA * (a - d);
            return cf((float)(a - d), 0.0f);
        }

        void finderRange(double& fmin, double& fmax, double& cwt) const {
            if (opt.amTone) {
                fmin = 300.0;
                fmax = std::min(1500.0, 0.45 * fs);
                cwt = 0.0;
            }
            else {
                double r = std::min(opt.searchHz, 0.45 * fs);
                fmin = -r;
                fmax = r;
                cwt = 2000.0;
            }
        }

        void configureFinder() {
            double fmin, fmax, cwt;
            finderRange(fmin, fmax, cwt);
            finder.init(fs, fmin, fmax, cwt);
            dcA = 1.0 - std::exp(-1.0 / (0.1 * fs));
        }

        void applyFreq() {
            double f = opt.autoFreq ? (finder.locked() ? finder.freq() : 0.0) : opt.manualFreq;
            finderVersion = finder.changes();
            mixFreq = f;
            rotStep = std::complex<double>(std::cos(-2.0 * PI * f / fs), std::sin(-2.0 * PI * f / fs));
        }

        void updateFilter(bool force) {
            double bw = opt.filterBw;
            if (bw <= 0.0) { bw = (morse.locked || opt.wpmHint > 0.0) ? std::max(50.0, std::min(300.0, 3.0 / morse.unit)) : 150.0; }
            bw = std::max(50.0, std::min(500.0, bw));
            if (!force && curBw > 0.0 && std::fabs(bw / curBw - 1.0) < 0.4) { return; }
            if (curBw > 0.0 && ready) {
                // Noise scales with sqrt(bandwidth): rescale the noise history instead of starting over
                float k = (float)std::sqrt(bw / curBw);
                for (auto& v : hist) { v *= k; }
                noiseMed *= k;
            }
            curBw = bw;
            // Fixed length (constant group delay), so a bandwidth change does not shift the envelope in time
            fir2.setTaps(lowpassTaps(FIR2_LEN, bw / 2.0, fsT));
            skipTicks = 2 + (int)std::lround(1.5 / bw / dtT);
        }

        void tick(cf y) {
            fir2.push(y);
            const float e = std::abs(fir2.dot());
            t += dtT;
            const bool active = carrierLocked();

            // Noise floor: 10th percentile of the envelope during key-up (8 s window, 200 Hz)
            const bool pushNoise = t > WARMUP && ((!state && upTicks > skipTicks) || (state && (t - tDown) > 1.5));
            if (pushNoise && ++histDec >= 5) {
                histDec = 0;
                hist[histPos] = e;
                histPos = (histPos + 1) % HIST_N;
                histCount = std::min(histCount + 1, HIST_N);
            }
            if (++statTick >= 50) {
                statTick = 0;
                if (histCount >= 80) {
                    tmpHist.assign(hist.begin(), hist.begin() + histCount);
                    size_t k = histCount / 10;
                    std::nth_element(tmpHist.begin(), tmpHist.begin() + k, tmpHist.end());
                    noiseMed = tmpHist[k] * 2.565f; // Rayleigh: median / 10th percentile
                    ready = true;
                }
                if (opt.filterBw <= 0.0) { updateFilter(false); }
            }

            // Thresholds with hysteresis
            const float kn = 3.6f - 1.6f * std::max(0.0f, std::min(1.0f, opt.sensitivity));
            const float nm = noiseMed;
            const float thOn = std::max(nm * kn, nm + 0.5f * (sig - nm));
            const float thOff = std::max(nm * kn * 0.7f, nm + 0.3f * (sig - nm));
            bool raw = rawState;
            if (!active || !ready) { raw = false; }
            else if (!rawState && e > thOn) { raw = true; }
            else if (rawState && e < thOff) { raw = false; }
            rawState = raw;

            // Signal level
            if (state && e > thOn) { sig += 0.03f * (e - sig); }
            else if (!state) { sig = nm + (sig - nm) * SIG_DECAY; }

            // Debounce (transition time is back-dated, so durations are preserved)
            const int debTicks = std::max(2, (int)std::lround(std::min(0.04, 0.25 * morse.unit) / dtT));
            if (raw != state) {
                if (++debCnt >= debTicks) {
                    const double tt = t - debCnt * dtT;
                    debCnt = 0;
                    state = raw;
                    if (state) {
                        if (haveUp) { morse.onGap(tt - tUp); }
                        tDown = tt;
                    }
                    else {
                        morse.onMark(tt - tDown);
                        tUp = tt;
                        haveUp = true;
                        upTicks = 0;
                    }
                }
            }
            else { debCnt = 0; }

            if (!state) {
                upTicks++;
                if (haveUp) { morse.onSilence((t - debCnt * dtT) - tUp); }
            }
        }

        static constexpr int HIST_N = 1600; // 8 s at 200 Hz
        static constexpr int FIR2_LEN = 255;
        static constexpr double WARMUP = 0.3; // s, filter settling before the noise floor is measured
        static constexpr float SIG_DECAY = 0.99980f; // ~5 s at 1 kHz

        double fs = 12000.0, fsT = 1000.0, dtT = 0.001;
        int D = 12, decCnt = 0;
        Options opt;
        CarrierFinder finder;
        uint32_t finderVersion = 0;
        double mixFreq = 0.0;
        std::complex<double> rot{ 1.0, 0.0 }, rotStep{ 1.0, 0.0 };
        int renorm = 0;
        std::vector<cf> delay;
        size_t delayPos = 0;
        FirC fir1, fir2;
        double curBw = 0.0;
        int skipTicks = 3;
        double dc = 0.0, dcA = 0.001;
        bool dcInit = false;

        double t = 0.0;
        std::vector<float> hist, tmpHist;
        int histPos = 0, histCount = 0, histDec = 0, statTick = 0;
        float noiseMed = 0.0f, sig = 0.0f;
        bool ready = false;
        bool rawState = false, state = false;
        int debCnt = 0;
        bool haveUp = false;
        double tUp = 0.0, tDown = 0.0;
        int upTicks = 0;
        Morse morse;
    };
}
