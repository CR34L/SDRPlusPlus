#pragma once
// NOAA POES HRPT receiver, header only, C++ standard library only.
// Shared by the live module (main.cpp) and the offline decoder (offline.h).
//
// Signal: 665.4 kbit/s split-phase (Manchester) data phase modulated (+-67 deg)
// onto a residual carrier. Minor frame: 11090 10-bit words, 6 frames/s,
// starting with the 60-bit frame sync 0x284 0x16F 0x35C 0x19D 0x20F 0x095.
//
// Chain: coarse carrier search (FFT) -> 2nd-order carrier PLL -> Im() = data
// waveform -> optional linear upsampling to >= 3 samples/chip -> Gardner chip
// timing recovery (1.3308 Mchip/s) -> 120-chip Manchester sync correlation
// (both polarities, handles the PLL 180 deg ambiguity) -> minor frame words.
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <functional>
#include <vector>

namespace hrpt {
    static constexpr double BIT_RATE = 665400.0;
    static constexpr double CHIP_RATE = 2.0 * BIT_RATE;
    static constexpr int FRAME_WORDS = 11090;
    static constexpr int FRAME_BITS = FRAME_WORDS * 10;
    static constexpr int SYNC_BITS = 60;
    static constexpr double MIN_SAMPLERATE = 2.0e6;

    static const uint16_t SYNC_WORDS[6] = { 0x284, 0x16F, 0x35C, 0x19D, 0x20F, 0x095 };

    // Spacecraft address (minor frame word 7, bits 4-7), NOAA KLM User's Guide
    inline const char* satelliteName(int scid) {
        switch (scid) {
        case 7: return "NOAA-15";
        case 13: return "NOAA-18";
        case 15: return "NOAA-19";
        default: return nullptr;
        }
    }

    // In-place radix-2 FFT, n must be a power of two
    inline void fft(std::vector<std::complex<float>>& a) {
        const size_t n = a.size();
        for (size_t i = 1, j = 0; i < n; i++) {
            size_t bit = n >> 1;
            for (; j & bit; bit >>= 1) { j ^= bit; }
            j ^= bit;
            if (i < j) { std::swap(a[i], a[j]); }
        }
        for (size_t len = 2; len <= n; len <<= 1) {
            const double ang = -2.0 * M_PI / (double)len;
            const std::complex<float> wl((float)cos(ang), (float)sin(ang));
            for (size_t i = 0; i < n; i += len) {
                std::complex<float> w(1.0f, 0.0f);
                for (size_t k = 0; k < len / 2; k++) {
                    std::complex<float> u = a[i + k], v = a[i + k + len / 2] * w;
                    a[i + k] = u + v;
                    a[i + k + len / 2] = u - v;
                    w *= wl;
                }
            }
        }
    }

    inline float fastAtan2(float y, float x) {
        const float ax = fabsf(x), ay = fabsf(y);
        if (ax == 0.0f && ay == 0.0f) { return 0.0f; }
        const float a = std::min(ax, ay) / std::max(ax, ay);
        const float s = a * a;
        float r = ((-0.0464964749f * s + 0.15931422f) * s - 0.327622764f) * s * a + a;
        if (ay > ax) { r = 1.57079637f - r; }
        if (x < 0.0f) { r = 3.14159274f - r; }
        return (y < 0.0f) ? -r : r;
    }

    struct Frame {
        const uint16_t* words; // FRAME_WORDS 10-bit words, words[0..5] = sync
        int scid;              // spacecraft address
        int minorFrameId;      // 0..3
    };

    class Receiver {
    public:
        explicit Receiver(double samplerate) {
            syncPattern(pHi, pLo);
            setSamplerate(samplerate);
        }

        void setSamplerate(double samplerate) {
            fs = samplerate;
            valid = fs >= MIN_SAMPLERATE;
            up = 1;
            while (fs * up / CHIP_RATE < 3.0) { up++; }
            const double sps = fs * up / CHIP_RATE;
            omega0 = sps;
            // PLL: ~3 kHz loop bandwidth, damping 0.707
            const double bl = 3000.0 / fs, zeta = 0.707;
            const double th = bl / (zeta + 1.0 / (4.0 * zeta));
            const double d = 1.0 + 2.0 * zeta * th + th * th;
            pllAlpha = (float)(4.0 * zeta * th / d);
            pllBeta = (float)(4.0 * th * th / d);
            reset();
        }

        void reset() {
            acq.clear();
            acquired = false;
            ncoPhase = 0.0;
            ncoFreq = 0.0;
            lastY = 0.0f;
            hist.assign(4, 0.0f);
            mu = 0.0;
            omega = omega0;
            prevChip = 0.0f;
            midSample = 0.0f;
            halfPending = false;
            shA = shB = 0;
            state = SEARCH;
            frameChips.clear();
            samplesSinceSync = 0;
            locked = false;
        }

        // Called for each minor frame whose sync was found
        std::function<void(const Frame&)> onFrame;

        // Counters
        uint64_t framesOk = 0;   // minor frames read after a frame sync
        uint64_t framesBad = 0;  // sync expected right after a frame but not found
        int lastScid = -1;
        double carrierHz() const { return ncoFreq * fs / (2.0 * M_PI); }

        void process(const std::complex<float>* in, size_t n) {
            if (!valid) { return; }
            for (size_t i = 0; i < n; i++) {
                if (!acquired) {
                    acq.push_back(in[i]);
                    if (acq.size() >= ACQ_LEN) { acquire(); }
                    continue;
                }
                processSample(in[i]);
            }
        }

    private:
        enum State { SEARCH, READ };
        static constexpr size_t ACQ_LEN = 1 << 15;

        void acquire() {
            std::vector<std::complex<float>> a(acq.begin(), acq.end());
            fft(a);
            const int n = (int)a.size();
            const int maxBin = std::min(n / 2 - 1, (int)(150e3 / fs * n));
            int best = 0;
            float bestP = -1.0f;
            for (int k = -maxBin; k <= maxBin; k++) {
                float p = std::norm(a[(k + n) % n]);
                if (p > bestP) { bestP = p; best = k; }
            }
            ncoFreq = 2.0 * M_PI * (double)best / (double)n;
            ncoPhase = 0.0;
            acquired = true;
            std::vector<std::complex<float>> buf;
            buf.swap(acq);
            for (auto& s : buf) { processSample(s); }
            samplesSinceSync = 0;
        }

        void processSample(std::complex<float> s) {
            // Carrier PLL
            const float c = (float)cos(ncoPhase), sn = (float)sin(ncoPhase);
            const std::complex<float> r(s.real() * c + s.imag() * sn, s.imag() * c - s.real() * sn);
            const float err = fastAtan2(r.imag(), r.real());
            ncoFreq += pllBeta * err;
            ncoPhase += ncoFreq + pllAlpha * err;
            if (ncoPhase > M_PI) { ncoPhase -= 2.0 * M_PI; }
            else if (ncoPhase < -M_PI) { ncoPhase += 2.0 * M_PI; }
            const float mag = std::abs(r);
            const float y = (mag > 0.0f) ? r.imag() / mag : 0.0f;

            // Linear upsampling
            for (int k = 1; k <= up; k++) {
                const float v = lastY + (y - lastY) * ((float)k / (float)up);
                timing(v);
            }
            lastY = y;

            // Lost lock: re-acquire the carrier
            if (++samplesSinceSync > (size_t)(fs * 1.0)) {
                acquired = false;
                acq.clear();
                locked = false;
                state = SEARCH;
                samplesSinceSync = 0;
            }
        }

        // Gardner timing recovery on the chip waveform, cubic interpolation
        void timing(float v) {
            hist[0] = hist[1]; hist[1] = hist[2]; hist[2] = hist[3]; hist[3] = v;
            mu -= 1.0;
            // two interpolation points per chip: mid (half) and strobe
            while (true) {
                if (mu > 0.0) { break; }
                // interpolate at fractional position (1 + frac) between hist[1] and hist[2]
                const float f = (float)(mu + 1.0);
                const float val = cubic(f);
                if (!halfPending) {
                    midSample = val;
                    halfPending = true;
                    mu += omega / 2.0;
                }
                else {
                    const float cur = val;
                    const float e = (prevChip - cur) * midSample;
                    prevChip = cur;
                    halfPending = false;
                    const float en = std::max(-1.0f, std::min(1.0f, e));
                    omega += TED_SIGN * 0.0005 * en;
                    omega = std::max(omega0 * 0.995, std::min(omega0 * 1.005, omega));
                    mu += omega / 2.0 + TED_SIGN * 0.05 * en;
                    chip(cur);
                }
            }
        }

        float cubic(float f) const {
            // Catmull-Rom between hist[1] (f=0) and hist[2] (f=1)
            const float p0 = hist[0], p1 = hist[1], p2 = hist[2], p3 = hist[3];
            const float f2 = f * f, f3 = f2 * f;
            return 0.5f * ((2.0f * p1) + (-p0 + p2) * f + (2.0f * p0 - 5.0f * p1 + 4.0f * p2 - p3) * f2 + (-p0 + 3.0f * p1 - 3.0f * p2 + p3) * f3);
        }

        // 120-chip sync pattern (Manchester: 1 -> chips 1,0 ; 0 -> chips 0,1)
        static void syncPattern(uint64_t& hi, uint64_t& lo) {
            hi = lo = 0;
            int idx = 0;
            for (int w = 0; w < 6; w++) {
                for (int b = 9; b >= 0; b--) {
                    int bit = (SYNC_WORDS[w] >> b) & 1;
                    for (int c = 0; c < 2; c++) {
                        int chipv = (c == 0) ? bit : !bit;
                        // chip index idx in 0..119, stored so the last chip is bit 0 of lo
                        int pos = 119 - idx;
                        if (chipv) {
                            if (pos < 64) { lo |= (1ULL << pos); }
                            else { hi |= (1ULL << (pos - 64)); }
                        }
                        idx++;
                    }
                }
            }
        }

        static int popcount64(uint64_t x) { return __builtin_popcountll(x); }

        void chip(float v) {
            const int b = v > 0.0f;
            shA = (shA << 1) | (shB >> 63);
            shB = (shB << 1) | (uint64_t)b;
            const uint64_t maskHi = (1ULL << 56) - 1;

            if (state == READ) {
                frameChips.push_back(v);
                if ((int)frameChips.size() == FRAME_BITS * 2) { finishFrame(); }
                return;
            }

            if (locked && ++chipsSinceFrame > 240) {
                framesBad++;
                locked = false;
            }
            const int d = popcount64((shA ^ pHi) & maskHi) + popcount64(shB ^ pLo);
            if (d <= SYNC_MAX_ERR || d >= 120 - SYNC_MAX_ERR) {
                polarity = (d <= SYNC_MAX_ERR) ? 1.0f : -1.0f;
                startFrame();
            }
        }

        void startFrame() {
            state = READ;
            frameChips.clear();
            frameChips.reserve(FRAME_BITS * 2);
            // re-create the sync chips (ideal values) so word extraction is uniform
            uint64_t hi, lo;
            syncPattern(hi, lo);
            for (int i = 0; i < 120; i++) {
                int pos = 119 - i;
                int cv = (pos < 64) ? ((lo >> pos) & 1) : ((hi >> (pos - 64)) & 1);
                frameChips.push_back((cv ? 1.0f : -1.0f) * polarity);
            }
        }

        void finishFrame() {
            words.assign(FRAME_WORDS, 0);
            for (int bi = 0; bi < FRAME_BITS; bi++) {
                const float a = frameChips[2 * bi] * polarity, b = frameChips[2 * bi + 1] * polarity;
                const int bit = (a - b) > 0.0f;
                words[bi / 10] = (uint16_t)((words[bi / 10] << 1) | bit);
            }
            framesOk++;
            samplesSinceSync = 0;
            locked = true;
            Frame f;
            f.words = words.data();
            f.scid = (words[6] >> 3) & 0xF;
            f.minorFrameId = (words[6] >> 7) & 0x3;
            lastScid = f.scid;
            if (onFrame) { onFrame(f); }

            state = SEARCH;
            frameChips.clear();
            chipsSinceFrame = 0;
        }

        static constexpr int SYNC_MAX_ERR = 8;
        static constexpr float TED_SIGN = 1.0f;

        double fs = 0.0;
        bool valid = false;
        int up = 1;
        double omega0 = 3.0;

        std::vector<std::complex<float>> acq;
        bool acquired = false;
        double ncoPhase = 0.0, ncoFreq = 0.0;
        float pllAlpha = 0.0f, pllBeta = 0.0f;
        float lastY = 0.0f;

        std::vector<float> hist;
        double mu = 0.0, omega = 3.0;
        float prevChip = 0.0f, midSample = 0.0f;
        bool halfPending = false;

        uint64_t shA = 0, shB = 0;
        State state = SEARCH;
        float polarity = 1.0f;
        std::vector<float> frameChips;
        std::vector<uint16_t> words;
        size_t samplesSinceSync = 0;
        bool locked = false;
        uint64_t pHi = 0, pLo = 0;
        int chipsSinceFrame = 0;
    };
}
