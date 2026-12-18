#pragma once
// Packet radio / APRS (AX.25) receiver DSP: AFSK1200 (Bell 202), 9600 Bd G3RUH FSK and 300 Bd HF FSK.
// GUI independent: takes complex baseband (interleaved float I/Q) at the configured
// sample rate (48 kHz by default), FM demodulates it, demodulates Bell 202 AFSK with
// several parallel slicers (different mark/space gain ratios to cope with pre-/de-emphasis),
// recovers the bit clock with a Direwolf-style DPLL, does NRZI decoding, HDLC flag detection,
// bit unstuffing and FCS (CRC-16-CCITT) checking. Valid frames from all slicers are deduplicated.
#include <algorithm>
#include <atomic>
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

            // Band-pass pre-filter (900..2500 Hz for Bell 202), Blackman windowed sinc
            int bpLen = (int)std::lround(fs / baud * 2.0) | 1;
            std::vector<float> bp(bpLen);
            double f1 = (std::min(mark, space) - 0.25 * baud) / fs, f2 = (std::max(mark, space) + 0.25 * baud) / fs;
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

    // Windowed-sinc (Blackman) low-pass, unity DC gain
    inline std::vector<float> lowpassTaps(int n, double cutoff, double fs) {
        if (n < 1) { n = 1; }
        std::vector<float> t(n);
        double fc = cutoff / fs;
        double mid = (n - 1) / 2.0;
        double sum = 0.0;
        for (int i = 0; i < n; i++) {
            double k = i - mid;
            double h = (std::fabs(k) < 1e-9) ? 2.0 * fc : std::sin(2.0 * M_PI * fc * k) / (M_PI * k);
            double w = (n > 1) ? 0.42 - 0.5 * std::cos(2.0 * M_PI * i / (n - 1)) + 0.08 * std::cos(4.0 * M_PI * i / (n - 1)) : 1.0;
            t[i] = (float)(h * w);
            sum += t[i];
        }
        for (auto& v : t) { v = (float)(v / sum); }
        return t;
    }

    // FM discriminator: angle of z[n] * conj(z[n-1]), radians per sample
    struct FmDisc {
        float lastRe = 1.0f, lastIm = 0.0f;
        inline float process(float re, float im) {
            float pr = re * lastRe + im * lastIm;
            float pi = im * lastRe - re * lastIm;
            lastRe = re;
            lastIm = im;
            return std::atan2(pi, pr);
        }
    };

    // Check that the frame starts with a plausible AX.25 address field (dst, src, up to 8 digipeaters,
    // upper case letters / digits / trailing spaces, address extension bit set on the last one) followed
    // by a control byte. Rejects most CRC false positives on noise.
    inline bool validAx25Address(const uint8_t* d, int len) {
        int pos = 0;
        for (int a = 0; a < 10; a++) {
            if (pos + 7 > len) { return false; }
            bool space = false;
            for (int i = 0; i < 6; i++) {
                uint8_t c = d[pos + i];
                if (c & 1) { return false; }
                char ch = (char)(c >> 1);
                if (ch == ' ') {
                    if (i == 0) { return false; }
                    space = true;
                    continue;
                }
                if (space) { return false; } // characters after padding
                if (!((ch >= 'A' && ch <= 'Z') || (ch >= '0' && ch <= '9'))) { return false; }
            }
            bool last = d[pos + 6] & 1;
            pos += 7;
            if (last) { return a >= 1 && pos < len; }
        }
        return false;
    }

    // Binary FSK demodulator working on FM discriminator output: low-pass, adaptive threshold,
    // several slicers, DPLL clock recovery, optional G3RUH descrambler (x^17 + x^12 + 1), NRZI + HDLC.
    // Used for 9600 Bd G3RUH (scrambled) and 300 Bd HF packet (plain 200 Hz shift FSK).
    class FskDemod {
    public:
        // frame without FCS, crc ok, slicer index
        std::function<void(const std::vector<uint8_t>&, bool, int)> onFrame;

        FskDemod(double samplerate, double baud, bool scrambled) : fs(samplerate), descramble(scrambled) {
            double sps = fs / baud;
            lpf.init(lowpassTaps(((int)std::lround(sps * 4.0)) | 1, baud * 0.6, fs));
            attack = (float)(1.0 - std::exp(-1.0 / (sps * 0.5)));
            decay = (float)(1.0 - std::exp(-1.0 / (sps * 60.0)));
            pllStep = (int32_t)(uint32_t)std::llround(4294967296.0 * baud / fs);
            // Threshold offsets relative to the peak-valley span (centre plus slight shifts for asymmetric signals)
            const float offsets[] = { 0.0f, -0.12f, 0.12f };
            for (int i = 0; i < 3; i++) {
                slicers.emplace_back();
                Slicer& s = slicers.back();
                s.offset = offsets[i];
                s.hdlc.onFrame = [this, i](const std::vector<uint8_t>& f, bool ok) {
                    if (onFrame) { onFrame(f, ok, i); }
                };
            }
        }

        void process(const float* in, int count) {
            for (int i = 0; i < count; i++) {
                float x = lpf.process(in[i]);
                if (x >= peak) { peak += attack * (x - peak); }
                else { peak += decay * (x - peak); }
                if (x <= valley) { valley += attack * (x - valley); }
                else { valley += decay * (x - valley); }
                float mid = 0.5f * (peak + valley);
                float span = peak - valley;
                for (auto& sl : slicers) { runSlicer(sl, x - (mid + sl.offset * span)); }
            }
        }

    private:
        struct Slicer {
            float offset = 0.0f;
            int32_t pll = 0;
            int prevSym = 0;
            uint32_t lfsr = 0;
            HdlcDecoder hdlc;
        };

        inline void runSlicer(Slicer& sl, float d) {
            int sym = (d > 0.0f) ? 1 : 0;
            int32_t prev = sl.pll;
            sl.pll = (int32_t)((uint32_t)sl.pll + (uint32_t)pllStep);
            if (prev > 0 && sl.pll < 0) {
                int bit = sym;
                if (descramble) {
                    sl.lfsr = (sl.lfsr << 1) | (uint32_t)bit;
                    bit ^= (int)((sl.lfsr >> 12) & 1) ^ (int)((sl.lfsr >> 17) & 1);
                }
                sl.hdlc.pushRawBit(bit);
            }
            if (sym != sl.prevSym) {
                float inertia = sl.hdlc.inFrame() ? 0.74f : 0.50f;
                sl.pll = (int32_t)((float)sl.pll * inertia);
            }
            sl.prevSym = sym;
        }

        double fs;
        bool descramble;
        RealFir lpf;
        float attack, decay;
        float peak = 0.0f, valley = 0.0f;
        int32_t pllStep;
        std::deque<Slicer> slicers;
    };

    enum RxMode {
        RX_MODE_AUTO = 0, // 1200 + 9600 in parallel
        RX_MODE_1200 = 1,
        RX_MODE_9600 = 2,
        RX_MODE_300 = 3,  // HF 300 Bd, 200 Hz shift (1600/1800 Hz audio tones), VFO centred between the tones
        RX_MODE_ALL = 4   // 1200 + 9600 + 300 (offline analysis)
    };

    // Complete receiver: complex baseband (48 kHz by default) -> per-branch channel filter -> FM demod ->
    // AFSK1200 / G3RUH 9600 / HF 300 demodulators -> deduplicated, address-checked AX.25 frames.
    class Receiver {
    public:
        // Called with each unique valid AX.25 frame (without FCS) and the baud rate it was received with
        std::function<void(const std::vector<uint8_t>&, int)> onPacket;

        explicit Receiver(double samplerate = 48000.0) :
            fs(samplerate),
            dec300(std::max(1, (int)std::lround(samplerate / 4800.0))),
            afsk(samplerate),
            g3ruh(samplerate, 9600.0, true),
            hf(samplerate / std::max(1, (int)std::lround(samplerate / 4800.0)), 300.0, false) {
            auto t1 = lowpassTaps(63, 7500.0, fs);
            lp1[0].init(t1);
            lp1[1].init(t1);
            auto t9 = lowpassTaps(31, 11000.0, fs);
            lp9[0].init(t9);
            lp9[1].init(t9);
            auto t3 = lowpassTaps(65, 450.0, fs / dec300);
            lp3[0].init(t3);
            lp3[1].init(t3);
            afsk.onFrame = [this](const std::vector<uint8_t>& f, bool ok, int idx) { handleFrame(f, ok, idx, 1200); };
            g3ruh.onFrame = [this](const std::vector<uint8_t>& f, bool ok, int idx) { handleFrame(f, ok, idx, 9600); };
            hf.onFrame = [this](const std::vector<uint8_t>& f, bool ok, int idx) { handleFrame(f, ok, idx, 300); };
        }

        // Thread safe, takes effect with the next block
        void setMode(int m) { mode = m; }
        int getMode() const { return mode; }

        // Interleaved I/Q floats, count = number of complex samples
        void processIQ(const float* iq, int count) {
            int m = mode;
            bool e1 = (m == RX_MODE_AUTO || m == RX_MODE_1200 || m == RX_MODE_ALL);
            bool e9 = (m == RX_MODE_AUTO || m == RX_MODE_9600 || m == RX_MODE_ALL);
            bool e3 = (m == RX_MODE_300 || m == RX_MODE_ALL);
            if ((int)a1.size() < count) {
                a1.resize(count);
                a9.resize(count);
                a3.resize(count / dec300 + 2);
            }
            int n1 = 0, n9 = 0, n3 = 0;
            for (int i = 0; i < count; i++) {
                float re = iq[2 * i], im = iq[2 * i + 1];
                if (e1) { a1[n1++] = disc1.process(lp1[0].process(re), lp1[1].process(im)); }
                if (e9) { a9[n9++] = disc9.process(lp9[0].process(re), lp9[1].process(im)); }
                if (e3) {
                    accRe += re;
                    accIm += im;
                    if (++accN >= dec300) {
                        float s = 1.0f / (float)dec300;
                        a3[n3++] = disc3.process(lp3[0].process(accRe * s), lp3[1].process(accIm * s));
                        accRe = accIm = 0.0f;
                        accN = 0;
                    }
                }
            }
            sampleCount += count;
            if (n1) { afsk.process(a1.data(), n1); }
            if (n9) { g3ruh.process(a9.data(), n9); }
            if (n3) { hf.process(a3.data(), n3); }
        }

        uint64_t framesOk() const { return okCount; }
        uint64_t crcErrors() const { return crcErrCount; }
        int lastBaud() const { return lastBaudRx; }
        void resetStats() {
            okCount = 0;
            crcErrCount = 0;
        }

    private:
        void handleFrame(const std::vector<uint8_t>& f, bool ok, int idx, int baud) {
            bool addrOk = validAx25Address(f.data(), (int)f.size());
            if (!ok) {
                // Count CRC errors on the reference slicer only (avoids duplicates) and only for frames
                // that look like AX.25, so noise does not count as bad frames
                if (idx == 0 && addrOk) { crcErrCount++; }
                return;
            }
            if (!addrOk) { return; }
            // Drop duplicates (same frame from another slicer / demodulator). Slicers finish the same frame
            // within a few bit times; a genuine retransmission cannot arrive within 100 ms.
            uint64_t window = (uint64_t)(fs * 0.1);
            while (!recent.empty() && sampleCount - recent.front().first > window) { recent.pop_front(); }
            for (auto& r : recent) {
                if (r.second == f) { return; }
            }
            recent.emplace_back(sampleCount, f);
            okCount++;
            lastBaudRx = baud;
            if (onPacket) { onPacket(f, baud); }
        }

        double fs;
        int dec300;
        std::atomic<int> mode{ RX_MODE_AUTO };
        RealFir lp1[2], lp9[2], lp3[2];
        FmDisc disc1, disc9, disc3;
        float accRe = 0.0f, accIm = 0.0f;
        int accN = 0;
        AfskDemod afsk;
        FskDemod g3ruh;
        FskDemod hf;
        std::vector<float> a1, a9, a3;
        uint64_t sampleCount = 0;
        std::deque<std::pair<uint64_t, std::vector<uint8_t>>> recent;
        std::atomic<uint64_t> okCount{ 0 };
        std::atomic<uint64_t> crcErrCount{ 0 };
        std::atomic<int> lastBaudRx{ 0 };
    };
}
