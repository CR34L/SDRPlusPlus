#pragma once
// APRS / AX.25 AFSK1200 receiver DSP.
// GUI independent: takes complex baseband (interleaved float I/Q) at the configured
// sample rate (48 kHz by default), FM demodulates it, demodulates Bell 202 AFSK with
// several parallel slicers (different mark/space gain ratios to cope with pre-/de-emphasis),
// recovers the bit clock with a Direwolf-style DPLL, does NRZI decoding, HDLC flag detection,
// bit unstuffing and FCS (CRC-16-CCITT) checking. Valid frames from all slicers are deduplicated.
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <functional>
#include <numeric>
#include <vector>

namespace aprs {
    // CRC-16-CCITT as used by AX.25 (reflected poly 0x8408, init 0xFFFF, final xor 0xFFFF)
    inline uint16_t ax25Crc(const uint8_t* data, int len) {
        uint16_t crc = 0xFFFF;
        for (int i = 0; i < len; i++) {
            crc ^= data[i];
            for (int b = 0; b < 8; b++) {
                crc = (crc & 1) ? ((crc >> 1) ^ 0x8408) : (crc >> 1);
            }
        }
        return crc ^ 0xFFFF;
    }

    // HDLC deframer: NRZI decode, flag detection, bit unstuffing, FCS check.
    class HdlcDecoder {
    public:
        // frame without FCS, crc ok flag
        std::function<void(const std::vector<uint8_t>&, bool)> onFrame;

        // Feed one raw (NRZI encoded) bit
        void pushRawBit(int raw) {
            int bit = (raw == prevRaw) ? 1 : 0;
            prevRaw = raw;
            pushBit(bit);
        }

        bool inFrame() const { return active; }

    private:
        void pushBit(int bit) {
            pattern = (uint8_t)((pattern >> 1) | (bit << 7));

            // Flag: 01111110 (received LSB first, so shift register reads 0x7E)
            if (pattern == 0x7E) {
                // The 7 first bits of the flag (0111111) were already appended, so a byte aligned
                // frame has exactly 7 pending bits here.
                if (active && nbits == 7 && frame.size() >= 17) {
                    int len = (int)frame.size();
                    uint16_t fcs = (uint16_t)frame[len - 2] | ((uint16_t)frame[len - 1] << 8);
                    bool ok = (ax25Crc(frame.data(), len - 2) == fcs);
                    if (onFrame) {
                        std::vector<uint8_t> payload(frame.begin(), frame.end() - 2);
                        onFrame(payload, ok);
                    }
                }
                active = true;
                frame.clear();
                acc = 0;
                nbits = 0;
                ones = 0;
                return;
            }

            // Abort: 7 or more consecutive ones
            if ((pattern & 0xFE) == 0xFE) {
                active = false;
                frame.clear();
                ones = 0;
                return;
            }

            if (!active) { return; }

            if (bit) {
                ones++;
            }
            else {
                if (ones == 5) {
                    // Stuffed zero, drop it
                    ones = 0;
                    return;
                }
                ones = 0;
            }

            acc = (uint8_t)((acc >> 1) | (bit << 7));
            if (++nbits == 8) {
                frame.push_back(acc);
                nbits = 0;
                acc = 0;
                // AX.25 frames are limited (330 bytes max for APRS); drop runaway frames
                if (frame.size() > 400) {
                    active = false;
                    frame.clear();
                }
            }
        }

        int prevRaw = 0;
        uint8_t pattern = 0;
        bool active = false;
        std::vector<uint8_t> frame;
        uint8_t acc = 0;
        int nbits = 0;
        int ones = 0;
    };

    // Simple real FIR filter with a circular (doubled) history buffer
    class RealFir {
    public:
        void init(const std::vector<float>& t) {
            taps = t;
            hist.assign(taps.size() * 2, 0.0f);
            pos = 0;
        }
        inline float process(float x) {
            int n = (int)taps.size();
            hist[pos] = x;
            hist[pos + n] = x;
            pos = (pos + 1) % n;
            // hist[pos .. pos+n-1] is oldest..newest
            const float* h = &hist[pos];
            float acc = 0.0f;
            for (int i = 0; i < n; i++) { acc += h[i] * taps[n - 1 - i]; }
            return acc;
        }

    private:
        std::vector<float> taps;
        std::vector<float> hist;
        int pos = 0;
    };

    // Bell 202 AFSK demodulator with multiple slicers
    class AfskDemod {
    public:
        // frame without FCS, crc ok, slicer index
        std::function<void(const std::vector<uint8_t>&, bool, int)> onFrame;

        explicit AfskDemod(double samplerate = 48000.0, double baud = 1200.0, double mark = 1200.0, double space = 2200.0) {
            fs = samplerate;

            // Band-pass pre-filter (900..2500 Hz), Blackman windowed sinc
            int bpLen = (int)std::lround(fs / baud * 2.0) | 1;
            std::vector<float> bp(bpLen);
            double f1 = 900.0 / fs, f2 = 2500.0 / fs;
            int mid = bpLen / 2;
            for (int i = 0; i < bpLen; i++) {
                int k = i - mid;
                double h = (k == 0) ? 2.0 * (f2 - f1) : (std::sin(2.0 * M_PI * f2 * k) - std::sin(2.0 * M_PI * f1 * k)) / (M_PI * k);
                double w = 0.42 - 0.5 * std::cos(2.0 * M_PI * i / (bpLen - 1)) + 0.08 * std::cos(4.0 * M_PI * i / (bpLen - 1));
                bp[i] = (float)(h * w);
            }
            bpf.init(bp);

            // Correlator low-pass: one symbol long rectangular window (matched filter)
            int corrLen = (int)std::lround(fs / baud);
            std::vector<float> lp(corrLen, 1.0f / corrLen);
            for (auto& f : corrFilt) { f.init(lp); }

            // Local oscillator tables (periodic over lcm of both tone periods)
            long g = std::gcd((long)std::lround(fs), std::gcd((long)std::lround(mark), (long)std::lround(space)));
            tableLen = (int)(std::lround(fs) / g);
            loMark.resize(tableLen * 2);
            loSpace.resize(tableLen * 2);
            for (int i = 0; i < tableLen; i++) {
                loMark[2 * i] = (float)std::cos(2.0 * M_PI * mark * i / fs);
                loMark[2 * i + 1] = (float)std::sin(2.0 * M_PI * mark * i / fs);
                loSpace[2 * i] = (float)std::cos(2.0 * M_PI * space * i / fs);
                loSpace[2 * i + 1] = (float)std::sin(2.0 * M_PI * space * i / fs);
            }

            // AGC constants (per sample, scaled from Direwolf's 44.1 kHz values)
            attack = 1.0f - std::pow(1.0f - 0.82f, (float)(44100.0 / fs));
            decay = 1.0f - std::pow(1.0f - 0.000271f, (float)(44100.0 / fs));

            // Slicers: index 0 uses the AGC normalized discriminator, the others use different
            // space/mark gain ratios (covers roughly +/-9 dB of twist from pre-/de-emphasis).
            const float gains[] = { 0.0f, 0.35f, 0.5f, 0.71f, 1.0f, 1.41f, 2.0f, 2.83f };
            pllStep = (int32_t)(uint32_t)std::llround(4294967296.0 * baud / fs);
            for (int i = 0; i < (int)(sizeof(gains) / sizeof(gains[0])); i++) {
                slicers.emplace_back();
                Slicer& s = slicers.back();
                s.gain = gains[i];
                int idx = i;
                s.hdlc.onFrame = [this, idx](const std::vector<uint8_t>& f, bool ok) {
                    if (onFrame) { onFrame(f, ok, idx); }
                };
            }
        }

        int slicerCount() const { return (int)slicers.size(); }

        // Feed FM demodulated audio
        void process(const float* in, int count) {
            for (int i = 0; i < count; i++) {
                float x = bpf.process(in[i]);

                const float* lm = &loMark[2 * loIdx];
                const float* ls = &loSpace[2 * loIdx];
                if (++loIdx >= tableLen) { loIdx = 0; }

                float mi = corrFilt[0].process(x * lm[0]);
                float mq = corrFilt[1].process(x * lm[1]);
                float si = corrFilt[2].process(x * ls[0]);
                float sq = corrFilt[3].process(x * ls[1]);
                float m = std::sqrt(mi * mi + mq * mq);
                float s = std::sqrt(si * si + sq * sq);

                agc(m, mPeak, mValley);
                agc(s, sPeak, sValley);

                for (auto& sl : slicers) {
                    float d;
                    if (sl.gain == 0.0f) {
                        float mn = (mPeak > mValley) ? (m - mValley) / (mPeak - mValley) : 0.0f;
                        float sn = (sPeak > sValley) ? (s - sValley) / (sPeak - sValley) : 0.0f;
                        d = mn - sn;
                    }
                    else {
                        d = m - sl.gain * s;
                    }
                    runSlicer(sl, d);
                }
            }
        }

    private:
        struct Slicer {
            float gain = 1.0f;
            int32_t pll = 0;
            int prevSym = 0;
            HdlcDecoder hdlc;
        };

        inline void agc(float x, float& peak, float& valley) {
            if (x >= peak) { peak = x * attack + peak * (1.0f - attack); }
            else { peak = x * decay + peak * (1.0f - decay); }
            if (x <= valley) { valley = x * attack + valley * (1.0f - attack); }
            else { valley = x * decay + valley * (1.0f - decay); }
        }

        inline void runSlicer(Slicer& sl, float d) {
            int sym = (d > 0.0f) ? 1 : 0;

            // DPLL: sample when the accumulator overflows (wraps from positive to negative)
            int32_t prev = sl.pll;
            sl.pll = (int32_t)((uint32_t)sl.pll + (uint32_t)pllStep);
            if (prev > 0 && sl.pll < 0) {
                sl.hdlc.pushRawBit(sym);
            }

            // On a transition, pull the phase towards zero (= mid point between samples)
            if (sym != sl.prevSym) {
                float inertia = sl.hdlc.inFrame() ? 0.74f : 0.50f;
                sl.pll = (int32_t)((float)sl.pll * inertia);
            }
            sl.prevSym = sym;
        }

        double fs;
        RealFir bpf;
        RealFir corrFilt[4];
        std::vector<float> loMark, loSpace;
        int tableLen = 1;
        int loIdx = 0;
        float attack, decay;
        float mPeak = 0, mValley = 0, sPeak = 0, sValley = 0;
        int32_t pllStep;
        std::deque<Slicer> slicers;
    };

    // Complete receiver: complex baseband -> FM demod -> AFSK -> deduplicated AX.25 frames
    class Receiver {
    public:
        // Called with each unique valid AX.25 frame (without FCS)
        std::function<void(const std::vector<uint8_t>&)> onPacket;

        explicit Receiver(double samplerate = 48000.0) : demod(samplerate), fs(samplerate) {
            demod.onFrame = [this](const std::vector<uint8_t>& f, bool ok, int idx) { handleFrame(f, ok, idx); };
        }

        // Interleaved I/Q floats, count = number of complex samples
        void processIQ(const float* iq, int count) {
            if ((int)audio.size() < count) { audio.resize(count); }
            for (int i = 0; i < count; i++) {
                float re = iq[2 * i], im = iq[2 * i + 1];
                // z[n] * conj(z[n-1])
                float pr = re * lastRe + im * lastIm;
                float pi = im * lastRe - re * lastIm;
                audio[i] = std::atan2(pi, pr);
                lastRe = re;
                lastIm = im;
            }
            processAudio(audio.data(), count);
        }

        // Already FM demodulated audio
        void processAudio(const float* in, int count) {
            demod.process(in, count);
            sampleCount += count;
        }

        uint64_t framesOk() const { return okCount; }
        uint64_t crcErrors() const { return crcErrCount; }
        void resetStats() { okCount = 0; crcErrCount = 0; }

    private:
        void handleFrame(const std::vector<uint8_t>& f, bool ok, int idx) {
            if (!ok) {
                // Count CRC errors on the reference (AGC) slicer only, to avoid counting duplicates
                if (idx == 0) { crcErrCount++; }
                return;
            }
            // Drop duplicates (same frame from another slicer). Slicers finish the same frame within
            // a few bit times; a genuine retransmission cannot arrive within 100 ms.
            uint64_t window = (uint64_t)(fs * 0.1);
            while (!recent.empty() && sampleCount - recent.front().first > window) { recent.pop_front(); }
            for (auto& r : recent) {
                if (r.second == f) { return; }
            }
            recent.emplace_back(sampleCount, f);
            okCount++;
            if (onPacket) { onPacket(f); }
        }

        AfskDemod demod;
        double fs;
        std::vector<float> audio;
        float lastRe = 1.0f, lastIm = 0.0f;
        uint64_t sampleCount = 0;
        std::deque<std::pair<uint64_t, std::vector<uint8_t>>> recent;
        uint64_t okCount = 0;
        uint64_t crcErrCount = 0;
    };
}
