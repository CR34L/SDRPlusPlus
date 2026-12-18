#pragma once
// KG-STV (digital SSTV) receiver DSP, standard library only.
// Shared by the live module (main.cpp) and the offline decoder (offline.h).
//
// Signal model (taken over from the original upstream WIP code):
//   1200 Bd binary CPFSK, +/-300 Hz deviation (h = 0.5, i.e. MSK),
//   63 bit sync word, then 108 scrambled channel bits of a K=7 r=1/2
//   convolutional code (polynomials 0155, 0117).
// The upstream code never finished the frame layout; here a frame is taken as
// 48 data bits + 6 zero tail bits -> 108 coded bits. Sync detection does not
// depend on that assumption, the payload decoding does.
//
// Chain: [boxcar decimation to ~9.6 kHz] -> FIR lowpass -> FM discriminator
//        -> DC (frequency offset) tracker -> 1 symbol integrate (matched filter)
//        -> zero crossing symbol clock -> sync word correlator -> descramble -> Viterbi

#include <complex>
#include <vector>
#include <functional>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <algorithm>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace kgsstv {
    constexpr double BAUDRATE = 1200.0;
    constexpr double DEVIATION = 300.0;
    constexpr double DSP_RATE = 9600.0;     // target internal sample rate (8 samples/symbol)
    constexpr double LPF_CUTOFF = 1500.0;   // passband edge of the channel filter, Hz

    constexpr int SYNC_BITS = 63;
    constexpr int SYNC_MAX_ERRORS = 4;      // Hamming distance accepted on the sync word
    constexpr int CODED_BITS = 108;
    constexpr int DATA_BITS = 48;
    constexpr int TAIL_BITS = 6;
    constexpr int FRAME_BYTES = DATA_BITS / 8;
    constexpr int MAX_CODE_ERRORS = 12;     // channel bit errors (re-encode check) for a valid frame

    static const uint8_t SYNC_WORD[SYNC_BITS] = {
        0, 0, 0, 0, 1, 1, 1, 0, 0, 0, 0, 1, 0, 0, 1, 0,
        0, 0, 1, 1, 0, 1, 1, 0, 0, 1, 0, 1, 1, 0, 1, 0,
        1, 1, 1, 0, 1, 1, 1, 1, 0, 0, 1, 1, 0, 0, 0, 1,
        0, 1, 0, 1, 0, 0, 1, 1, 1, 1, 1, 1, 0, 1, 0
    };

    static const uint8_t SCRAMBLING[127] = {
        1, 1, 1, 0, 1, 1, 0, 0, 1, 1, 0, 0, 0, 1, 0, 0,
        1, 0, 0, 1, 1, 1, 0, 0, 1, 1, 1, 1, 1, 0, 0, 1,
        0, 0, 0, 0, 0, 1, 0, 0, 0, 1, 1, 0, 1, 0, 1, 0,
        1, 0, 0, 1, 1, 0, 1, 1, 0, 1, 0, 0, 1, 0, 1, 0,
        0, 0, 0, 1, 0, 1, 1, 0, 0, 0, 0, 1, 1, 0, 0, 1,
        0, 1, 1, 1, 1, 1, 1, 1, 0, 1, 0, 1, 1, 0, 1, 1,
        1, 0, 1, 1, 1, 1, 0, 0, 0, 1, 1, 1, 0, 1, 0, 0,
        0, 1, 0, 1, 0, 1, 1, 1, 0, 0, 0, 0, 0, 0, 1
    };

    constexpr unsigned POLY_A = 0155;
    constexpr unsigned POLY_B = 0117;

    inline int parity(unsigned x) {
        x ^= x >> 16; x ^= x >> 8; x ^= x >> 4; x ^= x >> 2; x ^= x >> 1;
        return (int)(x & 1);
    }

    inline int popcount64(uint64_t x) {
        int c = 0;
        while (x) { x &= x - 1; c++; }
        return c;
    }

    inline uint64_t syncPattern() {
        uint64_t p = 0;
        for (int i = 0; i < SYNC_BITS; i++) { p = (p << 1) | SYNC_WORD[i]; }
        return p;
    }

    // Convolutional encoder, register starts at 0, newest bit is the LSB (libcorrect convention)
    inline void convEncode(const uint8_t* bits, int n, uint8_t* out) {
        unsigned sr = 0;
        for (int i = 0; i < n; i++) {
            sr = ((sr << 1) | (bits[i] & 1)) & 0x7F;
            out[2 * i] = (uint8_t)parity(sr & POLY_A);
            out[2 * i + 1] = (uint8_t)parity(sr & POLY_B);
        }
    }

    // Soft decision Viterbi, soft > 0 means bit 1. Start and end state 0 (terminated).
    inline void viterbiDecode(const float* soft, int nBits, uint8_t* bits) {
        const int NS = 64;
        const float NEG = -1e30f;
        float metric[NS], next[NS];
        std::vector<uint8_t> dec((size_t)nBits * NS);
        for (int s = 0; s < NS; s++) { metric[s] = NEG; }
        metric[0] = 0.0f;
        for (int t = 0; t < nBits; t++) {
            const float s0 = soft[2 * t], s1 = soft[2 * t + 1];
            for (int ns = 0; ns < NS; ns++) {
                const int b = ns & 1;
                float best = NEG;
                int bestX = 0;
                for (int x = 0; x < 2; x++) {
                    const int ps = (ns >> 1) | (x << 5);
                    if (metric[ps] <= NEG) { continue; }
                    const unsigned sr = ((unsigned)ps << 1) | (unsigned)b;
                    const float e0 = parity(sr & POLY_A) ? 1.0f : -1.0f;
                    const float e1 = parity(sr & POLY_B) ? 1.0f : -1.0f;
                    const float m = metric[ps] + e0 * s0 + e1 * s1;
                    if (m > best) { best = m; bestX = x; }
                }
                next[ns] = best;
                dec[(size_t)t * NS + ns] = (uint8_t)bestX;
            }
            memcpy(metric, next, sizeof(metric));
        }
        int st = 0;
        for (int t = nBits - 1; t >= 0; t--) {
            bits[t] = (uint8_t)(st & 1);
            st = (st >> 1) | (dec[(size_t)t * NS + st] << 5);
        }
    }

    struct Frame {
        uint8_t data[FRAME_BYTES];
        int syncErrors = 0;   // bit errors in the sync word
        int codeErrors = 0;   // channel bit errors found by re-encoding the decoded bits
        bool inverted = false;
        bool ok = false;      // codeErrors <= MAX_CODE_ERRORS
    };

    class Receiver {
    public:
        explicit Receiver(double fs) { setSampleRate(fs); }

        void setSampleRate(double fs) {
            inRate = fs;
            decim = std::max(1, (int)std::floor(fs / DSP_RATE));
            rate = fs / decim;
            sps = rate / BAUDRATE;
            discGain = (float)(rate / (2.0 * M_PI * DEVIATION));
            dcAlpha = (float)(1.0 / (sps * 64.0));
            mfLen = std::max(1, (int)std::lround(sps));

            // Windowed sinc channel filter (skipped if the rate is too low to need one)
            taps.clear();
            if (rate > 2.5 * LPF_CUTOFF) {
                const int N = 31;
                const double fc = LPF_CUTOFF / rate;
                double sum = 0;
                for (int i = 0; i < N; i++) {
                    const double x = i - (N - 1) / 2.0;
                    const double sinc = (x == 0) ? 2.0 * fc : std::sin(2.0 * M_PI * fc * x) / (M_PI * x);
                    const double w = 0.42 - 0.5 * std::cos(2.0 * M_PI * i / (N - 1)) + 0.08 * std::cos(4.0 * M_PI * i / (N - 1));
                    taps.push_back((float)(sinc * w));
                    sum += sinc * w;
                }
                for (auto& t : taps) { t = (float)(t / sum); }
            }
            reset();
        }

        void reset() {
            decAcc = 0; decCount = 0;
            firHist.assign(taps.size() * 2 + 2, 0);
            firPos = 0;
            prev = std::complex<float>(1, 0);
            dc = 0;
            mfHist.assign(mfLen, 0.0f);
            mfPos = 0; mfSum = 0;
            lastMf = 0;
            phase = 0;
            shiftReg = 0;
            collecting = 0;
            coded.clear();
            framesOk = 0; framesBad = 0; syncCount = 0;
        }

        void process(const std::complex<float>* iq, size_t n) {
            for (size_t i = 0; i < n; i++) {
                decAcc += iq[i];
                if (++decCount < decim) { continue; }
                std::complex<float> s = decAcc;
                decAcc = 0; decCount = 0;
                processDecimated(s);
            }
        }

        double sampleRate() const { return inRate; }
        double samplesPerSymbol() const { return sps; }

        std::function<void(const Frame&)> onFrame;
        std::function<void(float)> onSymbol; // soft symbol (~ +/-1), for diagrams

        uint64_t framesOk = 0, framesBad = 0, syncCount = 0;

    private:
        void processDecimated(std::complex<float> s) {
            // Channel filter
            if (!taps.empty()) {
                const size_t N = taps.size();
                firHist[firPos] = s;
                firHist[firPos + N] = s;
                firPos = (firPos + 1) % N;
                std::complex<float> acc = 0;
                const std::complex<float>* h = &firHist[firPos];
                for (size_t k = 0; k < N; k++) { acc += h[k] * taps[N - 1 - k]; }
                s = acc;
            }

            // FM discriminator, normalised so that +/-DEVIATION -> +/-1
            float f = std::arg(s * std::conj(prev)) * discGain;
            prev = s;
            if (!std::isfinite(f)) { f = 0; }

            // Frequency offset removal
            dc += dcAlpha * (f - dc);
            f -= dc;
            f = std::clamp(f, -4.0f, 4.0f);

            // One symbol integrator (matched filter for rectangular frequency pulses)
            mfSum += f - mfHist[mfPos];
            mfHist[mfPos] = f;
            mfPos = (mfPos + 1) % mfLen;
            const float mf = mfSum / (float)mfLen;

            // Symbol clock: zero crossings of the integrated signal lie half a symbol
            // away from the optimum sampling instant (phase wrap at 1.0)
            if ((mf > 0) != (lastMf > 0)) {
                phase += 0.35 * (0.5 - phase);
            }
            lastMf = mf;
            phase += 1.0 / sps;
            if (phase >= 1.0) {
                phase -= 1.0;
                symbol(mf);
            }
        }

        void symbol(float soft) {
            if (onSymbol) { onSymbol(soft); }

            if (collecting) {
                coded.push_back(invert ? -soft : soft);
                if (--collecting == 0) { decodeFrame(); }
                return;
            }

            shiftReg = ((shiftReg << 1) | (soft > 0 ? 1u : 0u)) & ((1ull << SYNC_BITS) - 1);
            const int d = popcount64(shiftReg ^ syncPattern());
            if (d <= SYNC_MAX_ERRORS || d >= SYNC_BITS - SYNC_MAX_ERRORS) {
                invert = d > SYNC_MAX_ERRORS;
                syncErrors = invert ? SYNC_BITS - d : d;
                syncCount++;
                collecting = CODED_BITS;
                coded.clear();
                shiftReg = 0;
            }
        }

        void decodeFrame() {
            // Normalise soft values and descramble
            float mag = 0;
            for (float v : coded) { mag += std::fabs(v); }
            mag = mag > 0 ? mag / coded.size() : 1.0f;
            float soft[CODED_BITS];
            for (int j = 0; j < CODED_BITS; j++) {
                soft[j] = (SCRAMBLING[j] ? -coded[j] : coded[j]) / mag;
            }

            uint8_t bits[DATA_BITS + TAIL_BITS];
            viterbiDecode(soft, DATA_BITS + TAIL_BITS, bits);

            uint8_t re[CODED_BITS];
            convEncode(bits, DATA_BITS + TAIL_BITS, re);
            int errs = 0;
            for (int j = 0; j < CODED_BITS; j++) { errs += ((soft[j] > 0) != (re[j] != 0)); }

            Frame fr;
            memset(fr.data, 0, sizeof(fr.data));
            for (int i = 0; i < DATA_BITS; i++) { fr.data[i >> 3] |= bits[i] << (7 - (i & 7)); }
            fr.syncErrors = syncErrors;
            fr.codeErrors = errs;
            fr.inverted = invert;
            fr.ok = errs <= MAX_CODE_ERRORS;
            if (fr.ok) { framesOk++; } else { framesBad++; }
            if (onFrame) { onFrame(fr); }
        }

        double inRate = 0, rate = 0, sps = 8;
        int decim = 1;
        std::complex<float> decAcc = 0;
        int decCount = 0;

        std::vector<float> taps;
        std::vector<std::complex<float>> firHist;
        size_t firPos = 0;

        std::complex<float> prev{ 1, 0 };
        float discGain = 1;
        float dc = 0, dcAlpha = 0.001f;

        std::vector<float> mfHist;
        int mfLen = 8, mfPos = 0;
        float mfSum = 0, lastMf = 0;
        double phase = 0;

        uint64_t shiftReg = 0;
        int collecting = 0;
        bool invert = false;
        int syncErrors = 0;
        std::vector<float> coded;
    };

    // Test/synthesis helper: channel bits (sync word + scrambled coded frame) of one frame
    inline std::vector<uint8_t> buildFrameBits(const uint8_t data[FRAME_BYTES]) {
        std::vector<uint8_t> out(SYNC_WORD, SYNC_WORD + SYNC_BITS);
        uint8_t bits[DATA_BITS + TAIL_BITS] = { 0 };
        for (int i = 0; i < DATA_BITS; i++) { bits[i] = (data[i >> 3] >> (7 - (i & 7))) & 1; }
        uint8_t coded[CODED_BITS];
        convEncode(bits, DATA_BITS + TAIL_BITS, coded);
        for (int j = 0; j < CODED_BITS; j++) { out.push_back(coded[j] ^ SCRAMBLING[j]); }
        return out;
    }
}
