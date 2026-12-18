#pragma once
// Tone decoder DSP (C++ standard library only, shared by the live module and offline.h).
//
// Input: complex baseband centred on an NFM channel at any sample rate. A two stage decimator
// (triangular CIC-2 style integrate-and-dump + windowed-sinc FIR) brings it to ~16 kHz, a
// discriminator turns it into audio in Hz of deviation (so all thresholds are absolute deviations).
//
// Audio decoders:
//  - DTMF: overlapping 25.6 ms Goertzel blocks, level/twist/relative-peak checks, 2-block debounce,
//    digits grouped per key-down sequence (1.5 s of silence ends a group)
//  - 5-tone selcall (ZVEI1/2/3, CCIR, EEA): zero-crossing frequency estimator on 10 ms windows,
//    tone segmentation, runs of 5..8 gapless tones, standard auto detected from tone length and
//    tone table, repeat tone resolved. After a sequence the following 300 ms are scanned for a
//    single or double follow-up tone (TR-BOS "Weckton"/siren control), reported by frequency
//  - CTCSS: 51 Goertzels over 0.8 s blocks on the sub-audio band (~1 kHz sample rate)
//  - DCS: 134.4 bit/s NRZ slicer + DPLL, exact Golay(23,12) codeword match with the fixed "100"
//    bits, normal and inverted polarity, 3 identical consecutive words needed
#include <algorithm>
#include <atomic>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <functional>
#include <string>
#include <vector>

namespace tonedec {

    static constexpr double kPi = 3.14159265358979323846;

    struct Event {
        double t = 0;       // seconds since start of processing
        std::string type;   // "DTMF", "5-tone", "Follow-up", "CTCSS", "DCS"
        std::string value;  // "0815", "ZVEI1 21345", "675+1240 Hz", "123.0 Hz", "023N"
    };

    // ---------------------------------------------------------------------------------------
    // Tables

    static const float CTCSS_TONES[] = {
        67.0f, 69.3f, 71.9f, 74.4f, 77.0f, 79.7f, 82.5f, 85.4f, 88.5f, 91.5f, 94.8f, 97.4f,
        100.0f, 103.5f, 107.2f, 110.9f, 114.8f, 118.8f, 123.0f, 127.3f, 131.8f, 136.5f, 141.3f,
        146.2f, 150.0f, 151.4f, 156.7f, 159.8f, 162.2f, 165.5f, 167.9f, 171.3f, 173.8f, 177.3f,
        179.9f, 183.5f, 186.2f, 189.9f, 192.8f, 196.6f, 199.5f, 203.5f, 206.5f, 210.7f, 218.1f,
        225.7f, 229.1f, 233.6f, 241.8f, 250.3f, 254.1f
    };
    static constexpr int CTCSS_COUNT = (int)(sizeof(CTCSS_TONES) / sizeof(CTCSS_TONES[0]));

    // Standard DCS codes (octal, written as decimal digits of the octal number)
    static const int DCS_STANDARD[] = {
        023, 025, 026, 031, 032, 036, 043, 047, 051, 053, 054, 065, 071, 072, 073, 074,
        0114, 0115, 0116, 0122, 0125, 0131, 0132, 0134, 0143, 0145, 0152, 0155, 0156, 0162, 0165, 0172, 0174,
        0205, 0212, 0223, 0225, 0226, 0243, 0244, 0245, 0246, 0251, 0252, 0255, 0261, 0263, 0265, 0266, 0271, 0274,
        0306, 0311, 0315, 0325, 0331, 0332, 0343, 0346, 0351, 0356, 0364, 0365, 0371,
        0411, 0412, 0413, 0423, 0431, 0432, 0445, 0446, 0452, 0454, 0455, 0462, 0464, 0465, 0466,
        0503, 0506, 0516, 0523, 0526, 0532, 0546, 0565,
        0606, 0612, 0624, 0627, 0631, 0632, 0654, 0662, 0664,
        0703, 0712, 0723, 0731, 0732, 0734, 0743, 0754
    };

    inline bool dcsIsStandard(int code) {
        for (int c : DCS_STANDARD) { if (c == code) { return true; } }
        return false;
    }

    // DCS codeword: bits 0..8 = octal code (bit 0 sent first), bits 9..11 = fixed 0,0,1,
    // bits 12..22 = Golay(23,12) parity (generator 0xC75 in this bit order). DCS 023 -> 0x763813.
    inline uint32_t dcsEncode(int code) {
        uint32_t d = 0x800u | ((uint32_t)code & 0x1FFu);
        uint32_t v = d << 11;
        for (int i = 22; i >= 11; i--) {
            if ((v >> i) & 1u) { v ^= 0xC75u << (i - 11); }
        }
        return (v << 12) | d;
    }

    // Returns code (0..511) if w is a valid DCS word, else -1
    inline int dcsCheck(uint32_t w) {
        w &= 0x7FFFFFu;
        if ((w & 0xE00u) != 0x800u) { return -1; }
        int code = (int)(w & 0x1FFu);
        return dcsEncode(code) == w ? code : -1;
    }

    inline std::string dcsName(int code, bool inverted) {
        char buf[16];
        snprintf(buf, sizeof(buf), "%03o%c", code & 0x1FF, inverted ? 'I' : 'N');
        return buf;
    }

    // The same waveform read with the other polarity: the standard code it aliases to ("" if none)
    inline std::string dcsAlias(int code, bool inverted) {
        const uint32_t M = 0x7FFFFFu;
        uint32_t w = (~dcsEncode(code)) & M;
        for (int k = 0; k < 23; k++) {
            uint32_t r = ((w >> k) | (w << (23 - k))) & M;
            int c = dcsCheck(r);
            if (c >= 0 && dcsIsStandard(c)) { return dcsName(c, !inverted); }
        }
        return "";
    }

    // 5-tone standards. f[0..9] digits, f[10..15] A..F. repeat = frequency of the repeat tone.
    struct SelcallStd {
        const char* name;
        int family; // 0 = EEA (40 ms), 1 = ZVEI (70 ms), 2 = CCIR (100 ms)
        float f[16];
        float repeat;
    };
    static const SelcallStd SELCALL_STDS[] = {
        { "ZVEI1", 1, { 2400, 1060, 1160, 1270, 1400, 1530, 1670, 1830, 2000, 2200, 2800, 810, 970, 885, 2600, 680 }, 2600 },
        { "ZVEI2", 1, { 2400, 1060, 1160, 1270, 1400, 1530, 1670, 1830, 2000, 2200, 885, 810, 740, 680, 970, 2600 }, 2600 },
        { "ZVEI3", 1, { 2200, 970, 1060, 1160, 1270, 1400, 1530, 1670, 1830, 2000, 885, 810, 740, 680, 2400, 2600 }, 2600 },
        { "CCIR", 2, { 1981, 1124, 1197, 1275, 1358, 1446, 1540, 1640, 1747, 1860, 2400, 930, 2247, 991, 2110, 1055 }, 2110 },
        { "EEA", 0, { 1981, 1124, 1197, 1275, 1358, 1446, 1540, 1640, 1747, 1860, 1055, 930, 2247, 991, 2110, 2400 }, 2110 },
    };
    static constexpr int SELCALL_STD_COUNT = (int)(sizeof(SELCALL_STDS) / sizeof(SELCALL_STDS[0]));

    // ---------------------------------------------------------------------------------------
    // Building blocks

    struct Biquad {
        double b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0, z1 = 0, z2 = 0;
        static Biquad make(bool high, double fs, double fc, double q) {
            Biquad b;
            double w0 = 2.0 * kPi * fc / fs, c = std::cos(w0), al = std::sin(w0) / (2.0 * q), a0 = 1.0 + al;
            if (high) {
                b.b0 = (1.0 + c) / 2.0 / a0;
                b.b1 = -(1.0 + c) / a0;
            }
            else {
                b.b0 = (1.0 - c) / 2.0 / a0;
                b.b1 = (1.0 - c) / a0;
            }
            b.b2 = b.b0;
            b.a1 = -2.0 * c / a0;
            b.a2 = (1.0 - al) / a0;
            return b;
        }
        inline double process(double x) {
            double y = b0 * x + z1;
            z1 = b1 * x - a1 * y + z2;
            z2 = b2 * x - a2 * y;
            return y;
        }
        void reset() { z1 = z2 = 0; }
    };

    // 4th order Butterworth as two biquads
    struct Butter4 {
        Biquad s1, s2;
        void init(bool high, double fs, double fc) {
            s1 = Biquad::make(high, fs, fc, 0.54119610);
            s2 = Biquad::make(high, fs, fc, 1.30656296);
        }
        inline double process(double x) { return s2.process(s1.process(x)); }
        void reset() { s1.reset(); s2.reset(); }
    };

    // Goertzel power at an arbitrary (non bin centred) frequency
    inline double goertzelPower(const float* x, int n, double coef) {
        double s1 = 0, s2 = 0;
        for (int i = 0; i < n; i++) {
            double s = x[i] + coef * s1 - s2;
            s2 = s1;
            s1 = s;
        }
        return s1 * s1 + s2 * s2 - coef * s1 * s2;
    }

    // Complex baseband -> FM audio (Hz of deviation) at ~16 kHz
    class FmFrontend {
    public:
        void init(double fs) {
            d1 = std::max(1, (int)std::floor(fs / 64000.0));
            r1 = fs / d1;
            d2 = std::max(1, (int)std::floor(r1 / 16000.0));
            fa = r1 / d2;
            wFall.assign(d1, 0.0f);
            wRise.assign(d1, 0.0f);
            const float norm = 1.0f / (float)(d1 * (d1 + 1));
            for (int i = 0; i < d1; i++) {
                wFall[i] = (float)(d1 - i) * norm;
                wRise[i] = (float)(i + 1) * norm;
            }
            double fc = std::min(6000.0, 0.42 * fa);
            double trans = std::max(1000.0, fa - 2.0 * fc);
            nt = ((int)(3.3 * r1 / trans)) | 1;
            nt = std::clamp(nt, 15, 301);
            taps.assign(nt, 0.0f);
            double sum = 0;
            for (int i = 0; i < nt; i++) {
                double m = i - (nt - 1) / 2.0;
                double x = 2.0 * fc / r1;
                double s = (m == 0) ? x : std::sin(kPi * x * m) / (kPi * m);
                double w = 0.54 - 0.46 * std::cos(2.0 * kPi * i / (nt - 1));
                taps[i] = (float)(s * w);
                sum += s * w;
            }
            for (auto& t : taps) { t = (float)(t / sum); }
            reset();
        }
        void reset() {
            ph = 0;
            c2 = 0;
            hp = 0;
            fr = fi = rr = ri = prr = pri = 0;
            hr.assign(nt * 2, 0.0f);
            hi.assign(nt * 2, 0.0f);
            prev = std::complex<float>(1, 0);
        }
        double audioRate() const { return fa; }

        void process(const std::complex<float>* in, size_t n, std::vector<float>& out) {
            const float* p = (const float*)in;
            if (d1 == 1) {
                for (size_t k = 0; k < n; k++) { stage2(p[2 * k], p[2 * k + 1], out); }
                return;
            }
            for (size_t k = 0; k < n; k++) {
                float re = p[2 * k], im = p[2 * k + 1];
                fr += re * wFall[ph];
                fi += im * wFall[ph];
                rr += re * wRise[ph];
                ri += im * wRise[ph];
                if (++ph == d1) {
                    stage2(prr + fr, pri + fi, out);
                    prr = rr;
                    pri = ri;
                    fr = fi = rr = ri = 0;
                    ph = 0;
                }
            }
        }

    private:
        inline void stage2(float re, float im, std::vector<float>& out) {
            hr[hp] = re;
            hr[hp + nt] = re;
            hi[hp] = im;
            hi[hp + nt] = im;
            if (++hp == nt) { hp = 0; }
            if (++c2 < d2) { return; }
            c2 = 0;
            const float* a = &hr[hp];
            const float* b = &hi[hp];
            float yr = 0, yi = 0;
            for (int i = 0; i < nt; i++) {
                yr += a[i] * taps[i];
                yi += b[i] * taps[i];
            }
            std::complex<float> z(yr, yi);
            std::complex<float> d = z * std::conj(prev);
            prev = z;
            out.push_back((float)(std::atan2(d.imag(), d.real()) * fa / (2.0 * kPi)));
        }

        int d1 = 1, d2 = 1, nt = 15, ph = 0, c2 = 0, hp = 0;
        double r1 = 0, fa = 0;
        std::vector<float> wFall, wRise, taps, hr, hi;
        float fr = 0, fi = 0, rr = 0, ri = 0, prr = 0, pri = 0;
        std::complex<float> prev;
    };

    // ---------------------------------------------------------------------------------------
    // DTMF

    class DtmfDetector {
    public:
        std::function<void(double, char)> onDigit;
        std::function<void(double, const std::string&)> onGroup;

        void init(double fs_) {
            fs = fs_;
            N = std::max(64, (int)std::lround(fs * 0.0256));
            hop = N / 2;
            static const double fr[8] = { 697, 770, 852, 941, 1209, 1336, 1477, 1633 };
            for (int i = 0; i < 8; i++) { coef[i] = 2.0 * std::cos(2.0 * kPi * fr[i] / fs); }
            buf.assign(N, 0.0f);
            lin.assign(N, 0.0f);
            reset();
        }
        void reset() {
            std::fill(buf.begin(), buf.end(), 0.0f);
            pos = cnt = 0;
            total = 0;
            cand = held = -1;
            candN = miss = 0;
            group.clear();
            lastDigitT = groupT = 0;
        }
        void push(float x) {
            buf[pos] = x;
            if (++pos == N) { pos = 0; }
            total++;
            if (++cnt >= hop) {
                cnt = 0;
                if (total >= (int64_t)N) { analyze(); }
            }
        }
        void flush() {
            if (!group.empty() && onGroup) { onGroup(groupT, group); }
            group.clear();
        }
        int digitsTotal = 0;

    private:
        void analyze() {
            static const char KEYS[] = "123A456B789C*0#D";
            const double t = (double)total / fs;
            for (int i = 0, j = pos; i < N; i++) {
                lin[i] = buf[j];
                if (++j == N) { j = 0; }
            }
            double E = 0;
            for (int i = 0; i < N; i++) { E += (double)lin[i] * lin[i]; }
            int d = -1;
            if (E / N > 150.0 * 150.0) {
                double p[8];
                for (int i = 0; i < 8; i++) { p[i] = 2.0 * goertzelPower(lin.data(), N, coef[i]) / ((double)N * E); }
                int r = 0, c = 4;
                for (int i = 1; i < 4; i++) { if (p[i] > p[r]) { r = i; } }
                for (int i = 5; i < 8; i++) { if (p[i] > p[c]) { c = i; } }
                double r2 = 0, c2v = 0;
                for (int i = 0; i < 4; i++) { if (i != r) { r2 = std::max(r2, p[i]); } }
                for (int i = 4; i < 8; i++) { if (i != c) { c2v = std::max(c2v, p[i]); } }
                double twist = 10.0 * std::log10((p[c] + 1e-12) / (p[r] + 1e-12));
                if (p[r] > 0.08 && p[c] > 0.08 && p[r] + p[c] > 0.6 && twist > -8.0 && twist < 12.0 &&
                    p[r] > 6.0 * r2 && p[c] > 6.0 * c2v) {
                    d = r * 4 + (c - 4);
                }
            }
            if (d == cand) { candN++; }
            else {
                cand = d;
                candN = 1;
            }
            if (d < 0) {
                if (++miss >= 2) { held = -1; }
            }
            else {
                miss = 0;
                if (candN >= 2 && cand != held) {
                    held = cand;
                    char ch = KEYS[cand];
                    if (group.empty()) { groupT = t; }
                    group += ch;
                    lastDigitT = t;
                    digitsTotal++;
                    if (onDigit) { onDigit(t, ch); }
                }
            }
            if (!group.empty() && held < 0 && t - lastDigitT > 1.5) {
                if (onGroup) { onGroup(groupT, group); }
                group.clear();
            }
        }

        double fs = 16000;
        int N = 410, hop = 205, pos = 0, cnt = 0;
        int64_t total = 0;
        double coef[8] = {};
        std::vector<float> buf, lin;
        int cand = -1, candN = 0, held = -1, miss = 0;
        std::string group;
        double lastDigitT = 0, groupT = 0;
    };

    // ---------------------------------------------------------------------------------------
    // 5-tone selective calling

    class SelcallDetector {
    public:
        std::function<void(double, const std::string&, const std::string&)> onSequence; // t, standard, digits
        std::function<void(double, const std::string&)> onFollowup;                     // t, "675+1240 Hz"

        void init(double fs_) {
            fs = fs_;
            hop = std::max(8, (int)std::lround(fs * 0.005));
            win = 2 * hop;
            hopSec = hop / fs;
            ringSize = (int)std::lround(fs * 1.5);
            ring.assign(ringSize, 0.0f);
            reset();
        }
        void reset() {
            n = 0;
            prevX = 0;
            hopCnt = 0;
            eCur = ePrev = 0;
            cross.clear();
            seg = Seg();
            run.clear();
            fuPending = false;
            lastSeqText.clear();
            lastSeqT = -100;
            std::fill(ring.begin(), ring.end(), 0.0f);
        }
        void push(float x) {
            ring[n % ringSize] = x;
            if (prevX < 0 && x >= 0) { cross.push_back((double)(n - 1) + (double)(-prevX) / (double)(x - prevX)); }
            prevX = x;
            eCur += (double)x * x;
            n++;
            if (++hopCnt >= hop) {
                hopCnt = 0;
                window();
                ePrev = eCur;
                eCur = 0;
            }
        }
        void flush() {
            double now = (double)n / fs;
            closeSeg();
            finishRun();
            if (fuPending) {
                double avail = std::min(fuEnd, now) - fuStart;
                if (avail >= 0.15) { analyzeFollowup(fuStart, fuStart + avail); }
                fuPending = false;
            }
        }
        int sequencesTotal = 0;

    private:
        struct Seg {
            bool active = false;
            double start = 0, end = 0, sum = 0;
            int cnt = 0, miss = 0;
            double mean() const { return cnt ? sum / cnt : 0; }
        };
        struct Tone {
            double start, end, dur, freq;
        };

        void window() {
            const double endS = (double)n, startS = endS - win;
            while (!cross.empty() && cross.front() < startS) { cross.pop_front(); }
            const double tEnd = endS / fs, tStart = startS / fs;
            bool tonal = false;
            double freq = 0;
            int k = (int)cross.size();
            double rms = std::sqrt((eCur + ePrev) / win);
            if (k >= 4 && rms > 150.0) {
                double span = cross.back() - cross.front();
                double mean = span / (k - 1);
                double var = 0;
                for (int i = 1; i < k; i++) {
                    double d = cross[i] - cross[i - 1] - mean;
                    var += d * d;
                }
                double cv = std::sqrt(var / (k - 1)) / mean;
                freq = fs / mean;
                tonal = cv < 0.04 && freq > 400 && freq < 3100;
            }
            if (tonal) {
                if (seg.active && std::fabs(freq - seg.mean()) < 0.02 * seg.mean()) {
                    seg.sum += freq;
                    seg.cnt++;
                    seg.end = tEnd;
                    seg.miss = 0;
                }
                else {
                    closeSeg();
                    seg.active = true;
                    seg.start = tStart;
                    seg.end = tEnd;
                    seg.sum = freq;
                    seg.cnt = 1;
                    seg.miss = 0;
                }
            }
            else if (seg.active) {
                if (++seg.miss >= 2) { closeSeg(); }
            }
            checkRun(tEnd);
            if (fuPending && tEnd >= fuEnd) {
                fuPending = false;
                analyzeFollowup(fuStart, fuEnd);
            }
        }

        void closeSeg() {
            if (!seg.active) { return; }
            seg.active = false;
            Tone t{ seg.start, seg.end, seg.end - seg.start + hopSec, seg.mean() };
            if (t.dur < 0.022) { return; } // glitch / transition window
            if (t.dur > 0.16) {
                finishRun();
                return;
            }
            if (!run.empty() && t.start - run.back().end > 0.030) { finishRun(); }
            run.push_back(t);
        }

        void checkRun(double now) {
            if (run.empty()) { return; }
            // the next tone of the run is still being measured
            if (seg.active && seg.start - run.back().end <= 0.030 && now - seg.start < 0.16) { return; }
            if (now - run.back().end > 0.045) { finishRun(); }
        }

        void finishRun() {
            std::vector<Tone> r;
            r.swap(run);
            if (r.size() < 5 || r.size() > 8) { return; }
            std::vector<double> durs;
            for (auto& t : r) { durs.push_back(t.dur); }
            std::sort(durs.begin(), durs.end());
            double med = durs[durs.size() / 2];
            for (auto& t : r) {
                if (t.dur < 0.5 * med || t.dur > 1.8 * med) { return; }
            }
            int family;
            if (med >= 0.028 && med < 0.055) { family = 0; }
            else if (med >= 0.055 && med < 0.085) { family = 1; }
            else if (med >= 0.085 && med < 0.130) { family = 2; }
            else { return; }

            int bestStd = -1, bestPenalty = 1 << 30;
            std::string bestDigits;
            for (int s = 0; s < SELCALL_STD_COUNT; s++) {
                const SelcallStd& st = SELCALL_STDS[s];
                if (st.family != family) { continue; }
                std::string digits;
                int penalty = 0;
                bool ok = true;
                for (auto& t : r) {
                    int bi = -1;
                    double be = 1e9;
                    for (int j = 0; j < 16; j++) {
                        double e = std::fabs(t.freq - st.f[j]) / st.f[j];
                        if (e < be) {
                            be = e;
                            bi = j;
                        }
                    }
                    if (be > 0.025) {
                        ok = false;
                        break;
                    }
                    if (st.f[bi] == st.repeat) { digits += digits.empty() ? '?' : digits.back(); }
                    else if (bi < 10) { digits += (char)('0' + bi); }
                    else {
                        digits += (char)('A' + bi - 10);
                        penalty++;
                    }
                }
                if (ok && penalty < bestPenalty) {
                    bestPenalty = penalty;
                    bestStd = s;
                    bestDigits = digits;
                }
            }
            if (bestStd < 0) { return; }
            std::string name = SELCALL_STDS[bestStd].name;
            const double t0 = r.front().start, t1 = r.back().end;
            std::string text = name + " " + bestDigits;
            bool dup = (text == lastSeqText && t0 - lastSeqT < 3.0);
            lastSeqText = text;
            lastSeqT = t1;
            if (!dup) {
                sequencesTotal++;
                if (onSequence) { onSequence(t0, name, bestDigits); }
            }
            // scan for a follow-up tone right after the sequence
            fuPending = true;
            fuStart = t1 + 0.06;
            fuEnd = fuStart + 0.30;
        }

        void analyzeFollowup(double t0, double t1) {
            int64_t s0 = (int64_t)(t0 * fs), s1 = (int64_t)(t1 * fs);
            if (s1 > n) { s1 = n; }
            if (s0 < n - ringSize + 1) { s0 = n - ringSize + 1; }
            int M = (int)(s1 - s0);
            if (M < (int)(0.12 * fs)) { return; }
            std::vector<float> y(M);
            double sw = 0, sw2 = 0, ey = 0;
            for (int i = 0; i < M; i++) {
                double w = 0.5 - 0.5 * std::cos(2.0 * kPi * i / (M - 1));
                y[i] = (float)(ring[(s0 + i) % ringSize] * w);
                sw += w;
                sw2 += w * w;
                ey += (double)y[i] * y[i];
            }
            double P = ey / sw2; // mean power of the unwindowed signal
            if (P < 150.0 * 150.0) { return; }
            const double fLo = 400, fStep = 2;
            const int nb = (int)((3000 - fLo) / fStep) + 1;
            std::vector<double> amp2(nb);
            for (int b = 0; b < nb; b++) {
                double f = fLo + b * fStep;
                double pw = goertzelPower(y.data(), M, 2.0 * std::cos(2.0 * kPi * f / fs));
                double a = 2.0 * std::sqrt(std::max(0.0, pw)) / sw; // tone amplitude estimate
                amp2[b] = a * a / 2.0;                              // tone power
            }
            auto peakFreq = [&](int b) {
                double f = fLo + b * fStep;
                if (b > 0 && b < nb - 1) {
                    double l = std::sqrt(amp2[b - 1]), c = std::sqrt(amp2[b]), r = std::sqrt(amp2[b + 1]);
                    double den = l - 2 * c + r;
                    if (den != 0) { f += fStep * 0.5 * (l - r) / den; }
                }
                return 5.0 * std::round(f / 5.0);
            };
            int b1 = (int)(std::max_element(amp2.begin(), amp2.end()) - amp2.begin());
            int b2 = -1;
            for (int b = 0; b < nb; b++) {
                if (std::abs(b - b1) * fStep < 40) { continue; }
                if (b2 < 0 || amp2[b] > amp2[b2]) { b2 = b; }
            }
            double f1 = amp2[b1] / P, f2 = b2 >= 0 ? amp2[b2] / P : 0;
            char buf[64];
            if (f1 + f2 > 0.6 && f2 > 0.08) {
                double fa1 = peakFreq(b1), fa2 = peakFreq(b2);
                if (fa1 > fa2) { std::swap(fa1, fa2); }
                snprintf(buf, sizeof(buf), "%.0f+%.0f Hz", fa1, fa2);
            }
            else if (f1 > 0.55 && f2 < 0.08) {
                snprintf(buf, sizeof(buf), "%.0f Hz", peakFreq(b1));
            }
            else { return; }
            if (onFollowup) { onFollowup(t0, buf); }
        }

        double fs = 16000, hopSec = 0.005;
        int hop = 80, win = 160, hopCnt = 0, ringSize = 1;
        int64_t n = 0;
        float prevX = 0;
        double eCur = 0, ePrev = 0;
        std::deque<double> cross;
        std::vector<float> ring;
        Seg seg;
        std::vector<Tone> run;
        bool fuPending = false;
        double fuStart = 0, fuEnd = 0;
        std::string lastSeqText;
        double lastSeqT = -100;
    };

    // ---------------------------------------------------------------------------------------
    // CTCSS

    class CtcssDetector {
    public:
        std::function<void(double, int)> onTone; // t, index into CTCSS_TONES (new stable tone)
        std::atomic<int> stable{ -1 };

        void init(double fs_) {
            fs = fs_;
            N = (int)std::lround(fs * 0.8);
            hop = N / 2;
            hp = Biquad::make(true, fs, 50.0, 0.7071);
            for (int i = 0; i < CTCSS_COUNT; i++) { coef[i] = 2.0 * std::cos(2.0 * kPi * CTCSS_TONES[i] / fs); }
            buf.assign(N, 0.0f);
            lin.assign(N, 0.0f);
            reset();
        }
        void reset() {
            hp.reset();
            std::fill(buf.begin(), buf.end(), 0.0f);
            pos = cnt = 0;
            total = 0;
            cand = -1;
            candN = miss = 0;
            stable = -1;
        }
        void push(float x) {
            buf[pos] = (float)hp.process(x);
            if (++pos == N) { pos = 0; }
            total++;
            if (++cnt >= hop) {
                cnt = 0;
                if (total >= (int64_t)N) { analyze(); }
            }
        }
        bool suppressed = false; // set while DCS is decoded (DCS has spectral lines in the CTCSS band)

    private:
        void analyze() {
            for (int i = 0, j = pos; i < N; i++) {
                lin[i] = buf[j];
                if (++j == N) { j = 0; }
            }
            double E = 0;
            for (int i = 0; i < N; i++) { E += (double)lin[i] * lin[i]; }
            int det = -1;
            if (!suppressed && E / N > 20.0 * 20.0) {
                int best = -1;
                double pb = 0, ps = 0;
                for (int i = 0; i < CTCSS_COUNT; i++) {
                    double p = 2.0 * goertzelPower(lin.data(), N, coef[i]) / ((double)N * E);
                    if (p > pb) {
                        ps = pb;
                        pb = p;
                        best = i;
                    }
                    else if (p > ps) { ps = p; }
                }
                if (pb > 0.25 && pb > 4.0 * ps) { det = best; }
            }
            if (det >= 0 && det == cand) { candN++; }
            else {
                cand = det;
                candN = 1;
            }
            if (det < 0) {
                if (++miss >= 3) { stable = -1; }
            }
            else {
                miss = 0;
                if (candN >= 2 && stable != cand) {
                    stable = cand;
                    if (onTone) { onTone((double)total / fs, cand); }
                }
            }
        }

        double fs = 1000;
        int N = 800, hop = 400, pos = 0, cnt = 0;
        int64_t total = 0;
        Biquad hp;
        double coef[CTCSS_COUNT] = {};
        std::vector<float> buf, lin;
        int cand = -1, candN = 0, miss = 0;
    };

    // ---------------------------------------------------------------------------------------
    // DCS

    class DcsDetector {
    public:
        std::function<void(double, int, bool)> onCode; // t, code, inverted (new stable code)
        std::atomic<int> stable{ -1 };                 // code | (inverted << 9), -1 = none

        void init(double fs_) {
            fs = fs_;
            step = 134.4 / fs;
            envK = 1.0 / (0.3 * fs);
            reset();
        }
        void reset() {
            mx = mn = 0;
            lastBit = 0;
            phase = 0;
            sr = 0;
            bits = 0;
            decideAt = -1;
            lastAny = -1000000;
            for (auto& c : cands) { c = Cand(); }
            stable = -1;
        }
        void push(float x) {
            mx = std::max<double>(x, mx - envK * (mx - mn));
            mn = std::min<double>(x, mn + envK * (mx - mn));
            int bit = x > 0.5 * (mx + mn) ? 1 : 0;
            if (bit != lastBit) { phase += 0.35 * (0.5 - phase); }
            lastBit = bit;
            phase += step;
            if (phase >= 1.0) {
                phase -= 1.0;
                shiftIn(bit, mx - mn > 100.0);
            }
            samples++;
        }

    private:
        struct Cand {
            int64_t last = -1000000;
            int count = 0;
        };

        void shiftIn(int bit, bool levelOk) {
            sr = (sr >> 1) | ((uint32_t)bit << 22);
            bits++;
            if (bits >= 23 && levelOk) {
                for (int inv = 0; inv < 2; inv++) {
                    int code = dcsCheck(inv ? ~sr : sr);
                    if (code < 0) { continue; }
                    Cand& c = cands[code | (inv << 9)];
                    c.count = (bits - c.last == 23) ? c.count + 1 : 1;
                    c.last = bits;
                    lastAny = bits;
                    if (c.count >= 3 && decideAt < 0) { decideAt = bits + 23; }
                }
            }
            if (decideAt >= 0 && bits >= decideAt) {
                decideAt = -1;
                int best = -1, bestScore = -1;
                for (int k = 0; k < 1024; k++) {
                    const Cand& c = cands[k];
                    if (c.count < 3 || bits - c.last > 23) { continue; }
                    int code = k & 0x1FF;
                    bool inv = k >> 9;
                    int score = (dcsIsStandard(code) ? 4 : 0) + (inv ? 0 : 2);
                    if (score > bestScore) {
                        bestScore = score;
                        best = k;
                    }
                }
                if (best >= 0 && stable != best) {
                    stable = best;
                    if (onCode) { onCode((double)samples / fs, best & 0x1FF, (best >> 9) != 0); }
                }
            }
            if (stable >= 0 && bits - lastAny > 3 * 23) { stable = -1; }
        }

        double fs = 1000, step = 0.1344, envK = 0.003;
        double mx = 0, mn = 0, phase = 0;
        int lastBit = 0;
        uint32_t sr = 0;
        int64_t bits = 0, decideAt = -1, lastAny = -1000000, samples = 0;
        Cand cands[1024];
    };

    // ---------------------------------------------------------------------------------------
    // Complete decoder

    class ToneDecoder {
    public:
        std::function<void(const Event&)> onEvent;     // completed events
        std::function<void(double, char)> onDtmfDigit; // every DTMF digit as it is detected
        std::atomic<bool> enDtmf{ true }, enSelcall{ true }, enCtcss{ true }, enDcs{ true };

        void init(double fs) {
            fe.init(fs);
            fa = fe.audioRate();
            tbp.init(true, fa, 450.0);
            tlp.init(false, fa, 3200.0);
            slp.init(false, fa, 300.0);
            ds = std::max(1, (int)std::lround(fa / 1000.0));
            fsub = fa / ds;
            dtmf.init(fa);
            sel.init(fa);
            ctcss.init(fsub);
            dcs.init(fsub);
            dtmf.onDigit = [this](double t, char c) {
                if (onDtmfDigit) { onDtmfDigit(t, c); }
            };
            dtmf.onGroup = [this](double t, const std::string& g) { emit(t, "DTMF", g); };
            sel.onSequence = [this](double t, const std::string& std_, const std::string& d) { emit(t, "5-tone", std_ + " " + d); };
            sel.onFollowup = [this](double t, const std::string& v) { emit(t, "Follow-up", v); };
            ctcss.onTone = [this](double t, int i) {
                char buf[32];
                snprintf(buf, sizeof(buf), "%.1f Hz", CTCSS_TONES[i]);
                emit(t, "CTCSS", buf);
            };
            dcs.onCode = [this](double t, int code, bool inv) {
                std::string v = dcsName(code, inv);
                std::string alias = dcsAlias(code, inv);
                if (!alias.empty()) { v += " (=" + alias + ")"; }
                emit(t, "DCS", v);
            };
            reset();
        }
        void reset() {
            fe.reset();
            tbp.reset();
            tlp.reset();
            slp.reset();
            dtmf.reset();
            sel.reset();
            ctcss.reset();
            dcs.reset();
            dsc = 0;
        }
        void processIQ(const std::complex<float>* iq, size_t n) {
            audio.clear();
            fe.process(iq, n, audio);
            const bool eD = enDtmf, eS = enSelcall, eC = enCtcss, eX = enDcs;
            for (float a : audio) {
                float s = (float)tlp.process(tbp.process(a));
                if (eD) { dtmf.push(s); }
                if (eS) { sel.push(s); }
                float u = (float)slp.process(a);
                if (++dsc >= ds) {
                    dsc = 0;
                    if (eX) { dcs.push(u); }
                    ctcss.suppressed = dcs.stable >= 0;
                    if (eC) { ctcss.push(u); }
                }
            }
            if (!eC) { ctcss.stable = -1; }
            if (!eX) { dcs.stable = -1; }
        }
        void flush() {
            dtmf.flush();
            sel.flush();
        }
        int ctcssStable() const { return ctcss.stable; }
        int dcsStable() const { return dcs.stable; }
        double audioRate() const { return fa; }

    private:
        void emit(double t, const char* type, const std::string& v) {
            if (!onEvent) { return; }
            Event e;
            e.t = t;
            e.type = type;
            e.value = v;
            onEvent(e);
        }

        FmFrontend fe;
        double fa = 16000, fsub = 1000;
        Butter4 tbp, tlp, slp;
        int ds = 16, dsc = 0;
        DtmfDetector dtmf;
        SelcallDetector sel;
        CtcssDetector ctcss;
        DcsDetector dcs;
        std::vector<float> audio;
    };
}
