#pragma once
// AIS receiver DSP (GMSK BT 0.4, 9600 bit/s, NRZI, HDLC, CRC-16).
// Standard library only: shared by the live module (main.cpp) and the offline decoder (offline.h).
//
// Per channel: NCO mix to baseband -> triangular (CIC order 2) decimation to ~96..192 kHz ->
// FIR channel filter -> linear resample to 48 kHz (5 samples per bit) -> FM discriminator ->
// power gated frequency offset (DC) tracker -> slicer -> 5 parallel HDLC deframers, one per
// sample phase (no clock recovery needed: 9600 bit/s is exact and AIS bursts are short) ->
// CRC check -> deduplication of the same frame seen on several phases.
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstring>
#include <functional>
#include <memory>
#include <vector>

namespace ais {
    constexpr double BIT_RATE = 9600.0;
    constexpr double DEMOD_RATE = 48000.0; // 5 samples per bit
    constexpr int SPS = 5;
    constexpr int MIN_FRAME_BYTES = 12 + 2; // type 27 (96 bits) + FCS
    constexpr int MAX_FRAME_BYTES = 160;    // 5 slots max ~ 1008 bits + FCS

    // CRC-16-CCITT as used by HDLC/AIS (reflected poly 0x8408, init 0xFFFF, final xor 0xFFFF)
    inline uint16_t crc16(const uint8_t* data, int len) {
        uint16_t crc = 0xFFFF;
        for (int i = 0; i < len; i++) {
            crc ^= data[i];
            for (int b = 0; b < 8; b++) { crc = (crc & 1) ? ((crc >> 1) ^ 0x8408) : (crc >> 1); }
        }
        return crc ^ 0xFFFF;
    }

    inline uint8_t reverseBits(uint8_t b) {
        b = (uint8_t)((b & 0xF0) >> 4 | (b & 0x0F) << 4);
        b = (uint8_t)((b & 0xCC) >> 2 | (b & 0x33) << 2);
        b = (uint8_t)((b & 0xAA) >> 1 | (b & 0x55) << 1);
        return b;
    }

    // HDLC deframer: NRZI decode, flag detection, bit unstuffing.
    // Emits byte aligned frames (bytes assembled LSB first, FCS included).
    class Hdlc {
    public:
        std::function<void(const uint8_t*, int)> onFrame;

        void pushRawBit(int raw) {
            int bit = (raw == prevRaw) ? 1 : 0; // NRZI: no transition = 1
            prevRaw = raw;
            pushBit(bit);
        }

    private:
        void pushBit(int bit) {
            pattern = (uint8_t)((pattern >> 1) | (bit << 7));
            if (pattern == 0x7E) {
                // the first 7 bits of the closing flag were already appended
                if (active && nbits == 7 && len >= MIN_FRAME_BYTES && onFrame) { onFrame(frame, len); }
                active = true;
                len = 0; acc = 0; nbits = 0; ones = 0;
                return;
            }
            if ((pattern & 0xFE) == 0xFE) { // abort / idle: 7 ones
                active = false;
                ones = 0;
                return;
            }
            if (!active) { return; }
            if (bit) { ones++; }
            else {
                if (ones == 5) { ones = 0; return; } // stuffed zero
                ones = 0;
            }
            acc = (uint8_t)((acc >> 1) | (bit << 7));
            if (++nbits == 8) {
                if (len >= MAX_FRAME_BYTES) { active = false; return; }
                frame[len++] = acc;
                nbits = 0;
                acc = 0;
            }
        }

        int prevRaw = 0;
        uint8_t pattern = 0;
        bool active = false;
        uint8_t frame[MAX_FRAME_BYTES];
        int len = 0;
        uint8_t acc = 0;
        int nbits = 0;
        int ones = 0;
    };

    // One AIS channel at `offset` Hz from the centre of an input stream with sample rate fs.
    class Channel {
    public:
        // payload: message bits MSB first packed in bytes (FCS removed), nbits = bytes * 8
        std::function<void(const std::vector<uint8_t>& payload)> onMessage;
        uint64_t framesOk = 0, framesBad = 0;

        Channel(double fs, double offset) {
            dec = std::max(1, (int)std::floor(fs / 96000.0));
            fs1 = fs / dec;
            valid = fs1 >= 40000.0;
            double w = -2.0 * M_PI * offset / fs;
            ncoStep = std::complex<float>((float)std::cos(w), (float)std::sin(w));
            // Hamming windowed sinc low pass, cutoff 7.5 kHz, transition ~6 kHz
            int ntaps = (int)std::ceil(3.3 * fs1 / 6000.0) | 1;
            double fc = 7500.0 / fs1;
            taps.resize(ntaps);
            double sum = 0;
            for (int i = 0; i < ntaps; i++) {
                double m = i - (ntaps - 1) / 2.0;
                double s = (m == 0) ? 2.0 * fc : std::sin(2.0 * M_PI * fc * m) / (M_PI * m);
                double h = s * (0.54 - 0.46 * std::cos(2.0 * M_PI * i / (ntaps - 1)));
                taps[i] = (float)h;
                sum += h;
            }
            for (auto& t : taps) { t = (float)(t / sum); }
            hist.assign(ntaps * 2, std::complex<float>(0, 0));
            ratio = fs1 / DEMOD_RATE;
            for (int p = 0; p < SPS; p++) {
                hdlc[p].onFrame = [this](const uint8_t* f, int n) { frameHandler(f, n); };
            }
        }

        bool isValid() const { return valid; }

        void process(const std::complex<float>* in, size_t n) {
            if (!valid) { return; }
            const float invDec2 = 1.0f / (float)(dec * dec);
            for (size_t i = 0; i < n; i++) {
                std::complex<float> x = in[i] * nco;
                nco *= ncoStep;
                if (++ncoCount >= 4096) {
                    ncoCount = 0;
                    nco /= std::abs(nco);
                }
                if (dec == 1) {
                    filterSample(x);
                    continue;
                }
                // triangular window of 2*dec-1 samples, evaluated every dec samples
                accCur += x * (float)(decPos + 1);
                accNext += x * (float)(dec - 1 - decPos);
                if (++decPos >= dec) {
                    decPos = 0;
                    filterSample((accPrev + accCur) * invDec2);
                    accPrev = accNext;
                    accCur = accNext = std::complex<float>(0, 0);
                }
            }
        }

    private:
        void filterSample(std::complex<float> x) {
            const int nt = (int)taps.size();
            hist[hpos] = x;
            hist[hpos + nt] = x;
            if (++hpos >= nt) { hpos = 0; }
            // hist[hpos .. hpos+nt-1] = oldest .. newest
            const std::complex<float>* h = &hist[hpos];
            float re = 0, im = 0;
            for (int k = 0; k < nt; k++) {
                re += h[k].real() * taps[k];
                im += h[k].imag() * taps[k];
            }
            std::complex<float> y(re, im);
            // linear resampling to 48 kHz
            while (nextOut <= 1.0) {
                demodSample(yPrev + (y - yPrev) * (float)nextOut);
                nextOut += ratio;
            }
            nextOut -= 1.0;
            yPrev = y;
        }

        void demodSample(std::complex<float> z) {
            sampleIdx++;
            float d = std::arg(z * std::conj(zPrev)) * (float)(DEMOD_RATE / (2.0 * M_PI)); // Hz
            zPrev = z;
            // short smoothing
            float s = (d + d1 + d2) * (1.0f / 3.0f);
            d2 = d1;
            d1 = d;

            // signal presence: smoothed power vs. slowly tracked noise floor
            float p = std::norm(z);
            pwr += 0.05f * (p - pwr);
            pwrSlow += 0.002f * (p - pwrSlow);
            // noise floor = minimum of the slow average, creeping up (x2.6 per second) to follow changes
            if (sampleIdx < 1500 || pwrSlow < noiseFloor) { noiseFloor = pwrSlow; } // warm up, then minimum
            else { noiseFloor *= 1.00002f; }
            // constant envelope (GMSK) vs. noise: E[p^2]/E[p]^2 is 1 for a clean signal, 2 for noise.
            // Needed while the noise floor is still unknown (signal at the start of a recording).
            pwr2 += 0.02f * (p * p - pwr2);
            pwrM += 0.02f * (p - pwrM);
            bool constEnv = pwrM > 0.0f && pwr2 < 1.25f * pwrM * pwrM;
            bool present = pwr > 4.0f * noiseFloor || constEnv;
            if (present) {
                // DC (= carrier frequency offset) tracker, only while a signal is present
                dc += 0.006f * (s - dc);
            }
            presence += 0.01f * ((present ? 1.0f : 0.0f) - presence);

            int raw = (s > dc) ? 1 : 0;
            hdlc[phase].pushRawBit(raw);
            if (++phase >= SPS) { phase = 0; }

            // commit a pending bad frame once no good copy of it appeared
            if (badPending && sampleIdx - badPendingIdx > 600) {
                badPending = false;
                framesBad++;
                lastCountIdx = badPendingIdx;
            }
        }

        void frameHandler(const uint8_t* f, int n) {
            bool ok = crc16(f, n - 2) == (uint16_t)(f[n - 2] | (f[n - 1] << 8));
            if (!ok) {
                // only count plausible AIS frames once per burst
                int type = reverseBits(f[0]) >> 2;
                if (presence > 0.8f && plausibleLength(type, n - 2) && !badPending && sampleIdx - lastCountIdx > 1000) {
                    badPending = true;
                    badPendingIdx = sampleIdx;
                }
                return;
            }
            std::vector<uint8_t> payload(n - 2);
            for (int i = 0; i < n - 2; i++) { payload[i] = reverseBits(f[i]); }
            // the same frame is normally found on 2-3 neighbouring sample phases
            for (auto& r : recent) {
                if (sampleIdx - r.idx < 100 && r.data == payload) { return; }
            }
            recent[recentPos].data = payload;
            recent[recentPos].idx = sampleIdx;
            recentPos = (recentPos + 1) % 8;
            badPending = false;
            lastCountIdx = sampleIdx;
            framesOk++;
            if (onMessage) { onMessage(payload); }
        }

        // byte length (without FCS) a frame of this message type can have
        static bool plausibleLength(int type, int len) {
            switch (type) {
                case 1: case 2: case 3: case 4: case 11: case 18: return len == 21;
                case 5: return len == 53 || len == 54;
                case 9: return len == 21;
                case 19: return len == 39;
                case 21: return len >= 34 && len <= 45;
                case 24: return len == 20 || len == 21;
                case 27: return len == 12;
                default: return type >= 6 && type <= 26 && len >= 9;
            }
        }

        struct Recent {
            std::vector<uint8_t> data;
            int64_t idx = -1000000;
        };

        bool valid = false;
        int dec = 1;
        double fs1 = 0;
        std::complex<float> nco{ 1.0f, 0.0f }, ncoStep;
        int ncoCount = 0;
        int decPos = 0;
        std::complex<float> accCur{}, accNext{}, accPrev{};
        std::vector<float> taps;
        std::vector<std::complex<float>> hist;
        int hpos = 0;
        double ratio = 2.0, nextOut = 0.0;
        std::complex<float> yPrev{}, zPrev{};
        float d1 = 0, d2 = 0;
        float pwr = 0, pwr2 = 0, pwrM = 0, pwrSlow = 0, noiseFloor = 0, dc = 0, presence = 0;
        int phase = 0;
        int64_t sampleIdx = 0;
        Hdlc hdlc[SPS];
        Recent recent[8];
        int recentPos = 0;
        bool badPending = false;
        int64_t badPendingIdx = 0, lastCountIdx = -1000000;
    };

    // Several channels on one input stream (e.g. -25 kHz, 0, +25 kHz).
    class Receiver {
    public:
        // channel index, message payload (MSB first bytes)
        std::function<void(int, const std::vector<uint8_t>&)> onMessage;

        Receiver(double fs, const std::vector<double>& offsets) {
            for (size_t i = 0; i < offsets.size(); i++) {
                auto ch = std::make_unique<Channel>(fs, offsets[i]);
                if (!ch->isValid()) { continue; }
                int idx = (int)i;
                ch->onMessage = [this, idx](const std::vector<uint8_t>& p) { if (onMessage) { onMessage(idx, p); } };
                chans.push_back(std::move(ch));
            }
        }

        void process(const std::complex<float>* in, size_t n) {
            for (auto& c : chans) { c->process(in, n); }
        }

        uint64_t framesOk() const {
            uint64_t s = 0;
            for (auto& c : chans) { s += c->framesOk; }
            return s;
        }
        uint64_t framesBad() const {
            uint64_t s = 0;
            for (auto& c : chans) { s += c->framesBad; }
            return s;
        }
        void resetStats() {
            for (auto& c : chans) { c->framesOk = c->framesBad = 0; }
        }

    private:
        std::vector<std::unique_ptr<Channel>> chans;
    };
}
