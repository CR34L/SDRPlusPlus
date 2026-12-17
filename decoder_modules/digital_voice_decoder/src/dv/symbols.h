#pragma once
// 4FSK symbol recovery for FM-discriminator samples at 48 kHz.
//
// Every symbol rate used here divides 48 kHz (4800 -> 10 samples/symbol, 2400 -> 20), so
// symbol timing is resolved to one sample by correlating the frame sync patterns at every
// sample position. After a sync has been found, a protocol handler takes over the channel
// and pulls whole frames of symbols out of the sample history ("flywheel"), re-timing on
// every following sync (or by a decision-directed timing search on frames without one).
// Symbol levels (gain and DC offset) are estimated by a least-squares fit to the sync
// pattern, so neither the FM deviation nor a carrier offset has to be known in advance.

#include <cstdint>
#include <cmath>
#include <vector>
#include <string>
#include <algorithm>

namespace dv {

    // dibit <-> symbol level (ETSI/TIA mapping, used by DMR, P25, NXDN and dPMR):
    // 01 -> +3, 00 -> +1, 10 -> -1, 11 -> -3
    inline int dibitToLevel(int d) {
        static const int lv[4] = { 1, 3, -1, -3 };
        return lv[d & 3];
    }
    inline int sliceDibit(float y) {
        if (y >= 2.0f) { return 1; }
        if (y >= 0.0f) { return 0; }
        if (y >= -2.0f) { return 2; }
        return 3;
    }

    struct SyncPattern {
        std::string name;
        std::vector<int8_t> sym;  // +-1 / +-3
        int maxErrors = 2;        // max dibit errors after level fit
        float minCorr = 0.85f;    // min Pearson correlation
        int id = 0;               // handler specific
        // precomputed
        float mean = 0, var = 0;

        void prepare() {
            float s = 0;
            for (int8_t v : sym) { s += v; }
            mean = s / sym.size();
            var = 0;
            for (int8_t v : sym) { var += (v - mean) * (v - mean); }
        }
    };

    // pattern from a hex string of dibits (2 bits per symbol, first symbol = MSB)
    inline SyncPattern patternFromHex(const std::string& name, uint64_t hex, int nsym, int id, int maxErr, float minCorr) {
        SyncPattern p;
        p.name = name;
        p.id = id;
        p.maxErrors = maxErr;
        p.minCorr = minCorr;
        for (int i = 0; i < nsym; i++) { p.sym.push_back((int8_t)dibitToLevel((int)((hex >> (2 * (nsym - 1 - i))) & 3))); }
        p.prepare();
        return p;
    }

    // pattern from a DSD style string of outer symbols: '1' = +3, '3' = -3
    inline SyncPattern patternFromDsd(const std::string& name, const std::string& str, int id, int maxErr, float minCorr) {
        SyncPattern p;
        p.name = name;
        p.id = id;
        p.maxErrors = maxErr;
        p.minCorr = minCorr;
        for (char c : str) { p.sym.push_back(c == '1' ? 3 : -3); }
        p.prepare();
        return p;
    }

    struct Corr {
        float r = 0;   // Pearson correlation
        float a = 1;   // gain per level unit
        float b = 0;   // DC offset
        int errors = 99;
    };

    class Handler;

    // One symbol rate: matched filter, sample history, sync search, handler scheduling.
    class Channel {
    public:
        static constexpr int HIST = 1 << 16;  // filtered sample history (1.36 s at 48 kHz)

        Channel(int sps) : sps(sps) {
            hist.assign(HIST, 0.0f);
            // root raised cosine, alpha 0.2, 8 symbols span
            const float alpha = 0.2f;
            int span = 8;
            int n = span * sps + 1;
            taps.resize(n);
            float sum = 0;
            for (int i = 0; i < n; i++) {
                float t = (float)(i - n / 2) / (float)sps;
                float h;
                if (fabsf(t) < 1e-6f) {
                    h = 1.0f - alpha + 4.0f * alpha / (float)M_PI;
                }
                else if (fabsf(fabsf(4.0f * alpha * t) - 1.0f) < 1e-6f) {
                    h = alpha / sqrtf(2.0f) * ((1.0f + 2.0f / (float)M_PI) * sinf((float)M_PI / (4.0f * alpha)) + (1.0f - 2.0f / (float)M_PI) * cosf((float)M_PI / (4.0f * alpha)));
                }
                else {
                    h = (sinf((float)M_PI * t * (1.0f - alpha)) + 4.0f * alpha * t * cosf((float)M_PI * t * (1.0f + alpha))) / ((float)M_PI * t * (1.0f - (4.0f * alpha * t) * (4.0f * alpha * t)));
                }
                taps[i] = h;
                sum += h;
            }
            for (float& v : taps) { v /= sum; }
            delay.assign(2 * n, 0.0f);
        }

        void reset() {
            std::fill(hist.begin(), hist.end(), 0.0f);
            std::fill(delay.begin(), delay.end(), 0.0f);
            dpos = 0;
            t = -1;
            busy = nullptr;
            candValid = false;
        }

        // filtered sample at absolute index
        inline float at(int64_t idx) const { return hist[(size_t)(idx & (HIST - 1))]; }
        inline int64_t now() const { return t; }

        // correlation of a sync pattern whose last symbol is centred on sample tEnd
        Corr correlate(const SyncPattern& p, int64_t tEnd) const {
            Corr c;
            int L = (int)p.sym.size();
            int64_t t0 = tEnd - (int64_t)(L - 1) * sps;
            if (t0 < 0 || tEnd > t || t - t0 >= HIST) { return c; }
            float sx = 0, sxx = 0, ssx = 0;
            for (int k = 0; k < L; k++) {
                float x = at(t0 + (int64_t)k * sps);
                sx += x;
                sxx += x * x;
                ssx += p.sym[k] * x;
            }
            float num = ssx - p.mean * sx;
            float vx = sxx - sx * sx / L;
            if (vx <= 1e-12f || p.var <= 0) { return c; }
            c.r = num / sqrtf(p.var * vx);
            c.a = num / p.var;
            c.b = sx / L - c.a * p.mean;
            return c;
        }

        int countErrors(const SyncPattern& p, int64_t tEnd, const Corr& c) const {
            if (c.a <= 0) { return 99; }
            int L = (int)p.sym.size();
            int64_t t0 = tEnd - (int64_t)(L - 1) * sps;
            int e = 0;
            for (int k = 0; k < L; k++) {
                float y = (at(t0 + (int64_t)k * sps) - c.b) / c.a;
                if (dibitToLevel(sliceDibit(y)) != p.sym[k]) { e++; }
            }
            return e;
        }

        // best correlation of pattern p for tEnd within +-range samples
        Corr bestAround(const SyncPattern& p, int64_t tEnd, int range, int* bestOffset) const {
            Corr best;
            best.r = -2;
            *bestOffset = 0;
            for (int o = -range; o <= range; o++) {
                Corr c = correlate(p, tEnd + o);
                if (c.r > best.r) { best = c; *bestOffset = o; }
            }
            if (best.r > -2) { best.errors = countErrors(p, tEnd + *bestOffset, best); }
            return best;
        }

        // normalised symbol values y = (x - b) / a
        void symbols(int64_t tStart, int n, float a, float b, float* out) const {
            for (int i = 0; i < n; i++) { out[i] = (at(tStart + (int64_t)i * sps) - b) / a; }
        }

        // decision-directed timing: offset in [-range, range] samples minimising the
        // mean squared slicing error of n symbols starting at tStart
        int refineTiming(int64_t tStart, int n, float a, float b, int range) const {
            float bestE = 1e30f;
            int best = 0;
            for (int o = -range; o <= range; o++) {
                float e = 0;
                for (int i = 0; i < n; i++) {
                    float y = (at(tStart + o + (int64_t)i * sps) - b) / a;
                    float d = y - dibitToLevel(sliceDibit(y));
                    e += d * d;
                }
                if (e < bestE - 1e-6f) { bestE = e; best = o; }
            }
            return best;
        }

        // decision-directed least squares level fit over n symbols, smoothed into a/b
        void trackLevels(int64_t tStart, int n, float& a, float& b, float weight = 0.5f) const {
            double ss = 0, s = 0, sx = 0, x = 0;
            for (int i = 0; i < n; i++) {
                float v = at(tStart + (int64_t)i * sps);
                float lv = (float)dibitToLevel(sliceDibit((v - b) / a));
                ss += lv * lv; s += lv; sx += lv * v; x += v;
            }
            double den = n * ss - s * s;
            if (den <= 1e-9) { return; }
            double na = (n * sx - s * x) / den;
            double nb = (x - na * s) / n;
            if (na <= 0) { return; }
            a = (float)((1 - weight) * a + weight * na);
            b = (float)((1 - weight) * b + weight * nb);
        }

        // push one discriminator sample; runs the search / handler scheduling
        inline void push(float in);

        const int sps;
        std::vector<Handler*> handlers;
        Handler* busy = nullptr;  // handler owning the channel (search paused)
        bool searchEnabled = true;

    private:
        void search();

        std::vector<float> hist;
        std::vector<float> taps;
        std::vector<float> delay;
        int dpos = 0;
        int64_t t = -1;

        // pending sync candidate (peak picking)
        bool candValid = false;
        Handler* candHandler = nullptr;
        int candPattern = 0;
        int64_t candT = 0;
        Corr candCorr;
    };

    class Handler {
    public:
        virtual ~Handler() {}
        // A sync candidate of one of our patterns peaked at sample t. Return true and set
        // ch.busy = this to take over the channel.
        virtual bool onSync(Channel& ch, int patternIndex, int64_t t, const Corr& c) = 0;
        // Called once ch.now() >= readyAt while this handler owns the channel.
        virtual void onReady(Channel& ch) = 0;
        virtual void reset() {}

        std::vector<SyncPattern> patterns;
        int64_t readyAt = 0;
        bool enabled = true;
    };

    inline void Channel::push(float in) {
        // FIR matched filter (double-length delay line, no modulo in the inner loop)
        int n = (int)taps.size();
        delay[dpos] = in;
        delay[dpos + n] = in;
        const float* d = &delay[dpos + 1];
        float acc = 0;
        for (int i = 0; i < n; i++) { acc += taps[i] * d[i]; }
        dpos = (dpos + 1) % n;

        t++;
        hist[(size_t)(t & (HIST - 1))] = acc;

        if (busy) {
            if (t >= busy->readyAt) {
                Handler* h = busy;
                h->onReady(*this);
            }
            return;
        }
        if (searchEnabled) { search(); }
    }

    inline void Channel::search() {
        for (Handler* h : handlers) {
            if (!h->enabled) { continue; }
            for (int pi = 0; pi < (int)h->patterns.size(); pi++) {
                const SyncPattern& p = h->patterns[pi];
                Corr c = correlate(p, t);
                if (c.r < p.minCorr) { continue; }
                if (candValid && c.r <= candCorr.r) { continue; }
                c.errors = countErrors(p, t, c);
                if (c.errors > p.maxErrors) { continue; }
                candValid = true;
                candHandler = h;
                candPattern = pi;
                candT = t;
                candCorr = c;
            }
        }
        // fire the candidate half a symbol after the correlation peak
        if (candValid && t - candT >= sps / 2) {
            candValid = false;
            candHandler->onSync(*this, candPattern, candT, candCorr);
        }
    }

}
