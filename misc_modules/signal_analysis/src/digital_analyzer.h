#pragma once
#include <vector>
#include <complex>
#include <string>
#include <algorithm>
#include <numeric>
#include <cmath>
#include <cstdio>
#include <fftw3.h>

// Classifies a digital signal from a short stretch of complex baseband samples
// (centred on the signal): modulation family, symbol rate and the systems that
// match. Features, all rules of thumb:
//  - envelope variation: constant (FM/FSK/GMSK) vs. varying (PSK with filtering,
//    QAM, OFDM) vs. on/off (OOK)
//  - histogram of the instantaneous frequency: 2 or 4 levels = 2FSK / 4FSK
//  - spectral lines of x^2, x^4, x^8: BPSK, QPSK, 8PSK; a pair of lines one symbol
//    rate apart: MSK/GMSK (x^2) or pi/4-DQPSK (x^4)
//  - symbol rate from the line of |x|^2 (PSK) or of the frequency changes (FSK)
//  - frequency sweeping across the whole band: chirp (LoRa)
//  - power switching on and off: bursts (TDMA, packets)
namespace digital_analyzer {
    typedef std::complex<float> cf;

    struct Result {
        bool valid = false;
        bool digital = false;
        std::string modulation;   // e.g. "4FSK", "pi/4-DQPSK", "OFDM"
        double symbolRate = 0;    // Bd, 0 = not found
        double deviation = 0;     // FSK: outer deviation in Hz
        bool bursty = false;
        std::string systems;      // matching systems, e.g. "DMR, P25 Phase 1, NXDN96"
        std::string details;      // feature values for the curious
        std::string whyEn, whyDe; // the evidence in words
    };

    // power spectrum in dB, DC in the middle; returns resolution in Hz per bin
    inline double spectrumDb(const std::vector<cf>& in, double fs, std::vector<float>& out) {
        int n = 1;
        while (n * 2 <= (int)in.size() && n < 65536) { n *= 2; }
        fftwf_complex* buf = (fftwf_complex*)fftwf_malloc(sizeof(fftwf_complex) * n);
        fftwf_plan p = fftwf_plan_dft_1d(n, buf, buf, FFTW_FORWARD, FFTW_ESTIMATE);
        for (int i = 0; i < n; i++) {
            float w = 0.5f - 0.5f * cosf(2.0f * (float)M_PI * i / (n - 1));
            buf[i][0] = in[i].real() * w;
            buf[i][1] = in[i].imag() * w;
        }
        fftwf_execute(p);
        out.resize(n);
        for (int i = 0; i < n; i++) {
            int j = (i + n / 2) % n;
            float pw = buf[j][0] * buf[j][0] + buf[j][1] * buf[j][1];
            out[i] = 10.0f * log10f(pw + 1e-20f);
        }
        fftwf_destroy_plan(p);
        fftwf_free(buf);
        return fs / n;
    }

    inline float median(std::vector<float> v) {
        if (v.empty()) { return 0; }
        std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
        return v[v.size() / 2];
    }

    struct Line { int bin = -1; float db = 0; };

    // strongest bins standing out of the median, optionally within +-maxHz of DC
    inline void topLines(const std::vector<float>& s, double res, double minHz, double maxHz, Line& a, Line& b, float& med) {
        const int n = (int)s.size();
        const int c = n / 2;
        med = median(s);
        a = Line(); b = Line();
        const int lo = std::max(0, c - (int)(maxHz / res)), hi = std::min(n - 1, c + (int)(maxHz / res));
        const int minBins = (int)(minHz / res);
        for (int i = lo; i <= hi; i++) {
            if (std::abs(i - c) < minBins) { continue; }
            if (a.bin < 0 || s[i] > a.db) { a.bin = i; a.db = s[i]; }
        }
        if (a.bin < 0) { return; }
        const int guard = std::max(3, n / 2048);
        for (int i = lo; i <= hi; i++) {
            if (std::abs(i - c) < minBins || std::abs(i - a.bin) <= guard) { continue; }
            if (b.bin < 0 || s[i] > b.db) { b.bin = i; b.db = s[i]; }
        }
        a.db -= med;
        if (b.bin >= 0) { b.db -= med; }
    }

    // symbol rate from a real-valued feature: strongest line in its spectrum
    inline double rateFromFeature(const std::vector<float>& feat, double fs, double minRate, double maxRate, float& strength) {
        std::vector<cf> x(feat.size());
        const double mean = std::accumulate(feat.begin(), feat.end(), 0.0) / std::max<size_t>(1, feat.size());
        for (size_t i = 0; i < feat.size(); i++) { x[i] = cf((float)(feat[i] - mean), 0.0f); }
        std::vector<float> s;
        const double res = spectrumDb(x, fs, s);
        const int c = (int)s.size() / 2;
        std::vector<float> pos(s.begin() + c, s.end());
        const float med = median(pos);
        int best = -1;
        for (int i = (int)(minRate / res); i < (int)pos.size() && i * res <= maxRate; i++) {
            if (best < 0 || pos[i] > pos[best]) { best = i; }
        }
        if (best <= 0) { strength = 0; return 0; }
        // a strong line at half the frequency is the real rate (the found one a harmonic)
        for (int iter = 0; iter < 2; iter++) {
            int h = best / 2, w = std::max(2, best / 30), hb = -1;
            for (int i = std::max(1, h - w); i <= h + w && i < (int)pos.size(); i++) {
                if (i * res < minRate) { continue; }
                if (hb < 0 || pos[i] > pos[hb]) { hb = i; }
            }
            if (hb > 0 && pos[hb] - med > 10.0f && pos[hb] >= pos[best] - 8.0f) { best = hb; } else { break; }
        }
        strength = pos[best] - med;
        // refine by the centre of gravity of the peak
        double num = 0, den = 0;
        for (int k = -1; k <= 1; k++) {
            int i = best + k;
            if (i <= 0 || i >= (int)pos.size()) { continue; }
            double w = pow(10.0, pos[i] / 10.0);
            num += w * i;
            den += w;
        }
        return (den > 0 ? num / den : best) * res;
    }

    // snap to a common symbol rate when within 3 %
    inline double snapRate(double r) {
        static const double RATES[] = { 300, 512, 600, 1200, 1600, 2400, 3200, 3600, 4800, 6000, 8000, 9600,
                                        10500, 16000, 18000, 19200, 25000, 32768, 36000, 38400, 50000, 72000,
                                        80000, 100000, 125000, 250000, 270833, 500000 };
        for (double s : RATES) {
            if (fabs(r - s) <= 0.03 * s) { return s; }
        }
        return r;
    }

    inline bool near(double v, double ref, double tol = 0.04) { return fabs(v - ref) <= tol * ref; }
    inline bool in(double f, double lo, double hi) { return f >= lo && f <= hi; }

    // which known systems fit modulation, symbol rate, bandwidth and frequency
    inline std::string systemsFor(const Result& r, double bw, double f) {
        std::vector<std::string> s;
        const std::string& m = r.modulation;
        const double rs = r.symbolRate;
        auto add = [&](const char* n) { s.push_back(n); };
        if (m == "4FSK") {
            if (near(rs, 4800)) {
                add("DMR"); add("P25 Phase 1 (C4FM)"); add("NXDN96"); add("YSF (C4FM)");
                if (bw < 10000) { add("M17"); }
            }
            else if (near(rs, 2400)) { add("dPMR"); add("NXDN48"); }
            else if (near(rs, 3200)) { add("FLEX 6400 (pager)"); }
            else if (near(rs, 9600)) { add("4FSK 9600 data"); }
        }
        else if (m == "2FSK" || m == "GFSK") {
            if (near(rs, 512) || near(rs, 1200) || (near(rs, 2400) && r.deviation > 3000)) { add("POCSAG (pager)"); }
            if (near(rs, 1600)) { add("FLEX (pager)"); }
            if (near(rs, 4800) && in(f, 400e6, 406.1e6)) { add("Radiosonde (RS41/RS92)"); }
            if ((near(rs, 32768) || near(rs, 100000)) && in(f, 868e6, 870e6)) { add("Wireless M-Bus (meters)"); }
            if (in(f, 433.05e6, 434.79e6) || in(f, 863e6, 870e6)) { add("ISM sensor / remote"); }
            if (near(rs, 9600) && in(f, 144e6, 148e6)) { add("Packet 9600 (G3RUH)"); }
        }
        else if (m == "GMSK" || m == "MSK") {
            if (near(rs, 9600) && (fabs(f - 161.975e6) < 15e3 || fabs(f - 162.025e6) < 15e3)) { add("AIS (ships)"); }
            else if (near(rs, 9600)) { add("AIS / GMSK 9600 data"); }
            if (near(rs, 4800)) { add("D-STAR"); }
            if (near(rs, 8000)) { add("TETRAPOL"); }
            if (near(rs, 270833) || (in(f, 925e6, 960e6) && bw > 150e3)) { add("GSM"); }
            if (near(rs, 2400) && in(f, 129e6, 137e6)) { add("ACARS"); }
        }
        else if (m == "pi/4-DQPSK") {
            if (near(rs, 18000)) { add("TETRA"); }
            else if (near(rs, 4800) || near(rs, 6000)) { add("P25 Phase 2 / pi/4-DQPSK"); }
        }
        else if (m == "QPSK" || m == "OQPSK") {
            if ((near(rs, 72000) || near(rs, 80000)) && in(f, 137e6, 138e6)) { add("Meteor-M LRPT (weather satellite)"); }
            else if (near(rs, 18000)) { add("TETRA (QPSK view)"); }
            else if (near(rs, 4800)) { add("P25 Phase 1 (CQPSK simulcast)"); }
        }
        else if (m == "PSK/QAM") {
            if (near(rs, 18000) && bw > 18e3 && bw < 30e3) { add("TETRA"); }
            if (near(rs, 10500) && in(f, 136e6, 137e6)) { add("VDL Mode 2"); }
        }
        else if (m == "8PSK") {
            if (near(rs, 10500) && in(f, 136e6, 137e6)) { add("VDL Mode 2 (aircraft data)"); }
        }
        else if (m == "OFDM") {
            if (bw > 1.3e6 && bw < 1.7e6 && in(f, 174e6, 240e6)) { add("DAB / DAB+"); }
            else if (bw > 1.3e6 && bw < 1.7e6) { add("DAB-like OFDM"); }
            if (bw > 6e6) { add("DVB-T / DVB-T2"); }
            if (bw > 1e6 && !in(f, 174e6, 240e6)) { add("LTE / 5G"); }
            if (bw < 300e3) { add("narrow OFDM data (e.g. DRM, HD)"); }
        }
        else if (m == "Chirp") {
            add("LoRa");
        }
        else if (m == "OOK/ASK") {
            if (fabs(f - 1090e6) < 2e6) { add("ADS-B / Mode S (aircraft)"); }
            else { add("Remote control / sensor (OOK)"); }
        }
        std::string out;
        for (size_t i = 0; i < s.size(); i++) { out += (i ? ", " : "") + s[i]; }
        return out;
    }

    // x: baseband centred on the signal, fs: its sample rate, bw: occupied bandwidth,
    // f: the signal's frequency (only for matching known systems)
    inline Result analyze(const std::vector<cf>& x, double fs, double bw, double f) {
        Result r;
        const int n = (int)x.size();
        if (n < 1024 || bw <= 0) { return r; }
        r.valid = true;

        // envelope
        std::vector<float> env(n);
        double sum = 0;
        for (int i = 0; i < n; i++) { env[i] = std::abs(x[i]); sum += env[i]; }
        const double mean = sum / n;
        double var = 0;
        for (float e : env) { var += (e - mean) * (e - mean); }
        const double cov = sqrt(var / n) / std::max(1e-12, mean);

        // on/off in 1 ms blocks: bursts and OOK
        const int blk = std::max(8, (int)(fs / 1000));
        std::vector<float> pw;
        for (int i = 0; i + blk <= n; i += blk) {
            double p = 0;
            for (int k = 0; k < blk; k++) { p += env[i + k] * env[i + k]; }
            pw.push_back((float)(p / blk));
        }
        std::vector<float> spw = pw;
        std::sort(spw.begin(), spw.end());
        const float pLo = spw[spw.size() / 10], pHi = spw[spw.size() * 9 / 10];
        int on = 0;
        for (float p : pw) { if (p > (pLo + pHi) / 2) { on++; } }
        const double duty = (double)on / std::max<size_t>(1, pw.size());
        r.bursty = pHi > 8 * std::max(pLo, 1e-12f) && duty < 0.85;

        // instantaneous frequency, lightly smoothed
        std::vector<float> fi(n, 0);
        for (int i = 1; i < n; i++) { fi[i] = std::arg(x[i] * std::conj(x[i - 1])) * (float)(fs / (2 * M_PI)); }
        const int L = std::max(1, (int)lround(fs / (3.0 * bw)));
        std::vector<float> fs_(n, 0);
        double acc = 0;
        for (int i = 0; i < n; i++) {
            acc += fi[i];
            if (i >= L) { acc -= fi[i - L]; }
            fs_[i] = (float)(acc / std::min(i + 1, L));
        }

        // histogram of the frequency where the signal is strong (skip gaps of bursts)
        const int HB = 64;
        const double span = bw * 0.6;
        std::vector<float> hist(HB, 0);
        const float envThr = (float)(mean * 0.5);
        for (int i = L; i < n; i++) {
            if (env[i] < envThr) { continue; }
            int b = (int)((fs_[i] + span) / (2 * span) * HB);
            if (b >= 0 && b < HB) { hist[b] += 1; }
        }
        std::vector<float> hs(HB, 0);
        for (int i = 0; i < HB; i++) {
            float a = hist[i] * 2;
            if (i > 0) { a += hist[i - 1]; }
            if (i < HB - 1) { a += hist[i + 1]; }
            hs[i] = a / 4;
        }
        const float hmax = *std::max_element(hs.begin(), hs.end());
        std::vector<int> peaks;
        for (int i = 1; i < HB - 1; i++) {
            if (hs[i] >= hs[i - 1] && hs[i] > hs[i + 1] && hs[i] >= 0.2f * hmax) {
                // must be separated from the previous peak by a valley
                if (!peaks.empty()) {
                    int p = peaks.back();
                    float valley = *std::min_element(hs.begin() + p, hs.begin() + i + 1);
                    if (valley > 0.75f * std::min(hs[p], hs[i])) {
                        if (hs[i] > hs[p]) { peaks.back() = i; }
                        continue;
                    }
                }
                peaks.push_back(i);
            }
        }
        if (!peaks.empty()) {
            const double f0 = ((peaks.front() + 0.5) / HB) * 2 * span - span;
            const double f1 = ((peaks.back() + 0.5) / HB) * 2 * span - span;
            r.deviation = (f1 - f0) / 2;
        }

        // power-law lines
        std::vector<cf> x2(n), x4(n), x8(n);
        for (int i = 0; i < n; i++) {
            cf v = x[i] / std::max(1e-12f, (float)mean);
            x2[i] = v * v;
            x4[i] = x2[i] * x2[i];
            x8[i] = x4[i] * x4[i];
        }
        std::vector<float> s2, s4, s8;
        const double res2 = spectrumDb(x2, fs, s2);
        spectrumDb(x4, fs, s4);
        spectrumDb(x8, fs, s8);
        Line a2, b2, a4, b4, a8, b8;
        float m2, m4, m8;
        topLines(s2, res2, 0, fs / 2, a2, b2, m2);
        topLines(s4, res2, 0, fs / 2, a4, b4, m4);
        topLines(s8, res2, 0, fs / 2, a8, b8, m8);
        const float LINE = 18.0f;
        auto pairRate = [&](const Line& a, const Line& b) { return fabs((double)(a.bin - b.bin)) * res2; };
        const bool pair2 = a2.db > LINE && b2.db > LINE && fabs(a2.db - b2.db) < 6.0f;
        const bool pair4 = a4.db > LINE && b4.db > LINE && fabs(a4.db - b4.db) < 6.0f;

        // symbol rate from the feature that suits the envelope
        float strEnv = 0, strFrq = 0;
        std::vector<float> envSq(n), dfi(n, 0);
        for (int i = 0; i < n; i++) { envSq[i] = env[i] * env[i]; }
        for (int i = 1; i < n; i++) { dfi[i] = fabsf(fs_[i] - fs_[i - 1]); }
        const double minRate = 250, maxRate = std::min(fs / 2.2, bw * 1.2);
        const double rEnv = rateFromFeature(envSq, fs, minRate, maxRate, strEnv);
        const double rFrq = rateFromFeature(dfi, fs, minRate, maxRate, strFrq);

        // chirp: the frequency keeps moving one way through most of the band
        int up = 0, down = 0;
        {
            // averages over 32 samples, compared block to block
            const int W = 32;
            float prev = 0;
            bool have = false;
            for (int i = 0; i + W <= n; i += W) {
                double a = 0;
                for (int k = 0; k < W; k++) { a += fi[i + k]; }
                float cur = (float)(a / W);
                if (have) {
                    float d = cur - prev;
                    if (fabsf(d) < bw * 0.3f) {  // not the wrap of the sawtooth
                        if (d > 0) { up++; } else if (d < 0) { down++; }
                    }
                }
                prev = cur;
                have = true;
            }
        }
        const double monotone = (double)std::max(up, down) / std::max(1, up + down);
        const double flatHist = hmax / std::max(1e-9, (double)std::accumulate(hs.begin(), hs.end(), 0.0f) / HB);

        // a carrier in the plain spectrum (AM, OOK, unmodulated): not PSK
        std::vector<float> s1;
        spectrumDb(x, fs, s1);
        // strongest bin near the centre against the median inside the signal band
        Line a1;
        {
            const int c = (int)s1.size() / 2;
            const int hb = std::max(2, (int)(bw / 2 / res2)), cb = std::max(1, (int)(bw * 0.1 / res2));
            std::vector<float> band(s1.begin() + std::max(0, c - hb), s1.begin() + std::min((int)s1.size(), c + hb));
            const float bandMed = median(band);
            for (int i = std::max(0, c - cb); i <= std::min((int)s1.size() - 1, c + cb); i++) {
                if (a1.bin < 0 || s1[i] > a1.db) { a1.bin = i; a1.db = s1[i]; }
            }
            a1.db -= bandMed;
        }
        // a real carrier (AM) stands far out; long captures of noise-like signals show
        // single bins up to ~25 dB over the median
        const bool carrier = a1.db > 30.0f;

        // pi/4-DQPSK: the x4 line pair lies one symbol rate apart (the x2 pair, if any,
        // only half of it), matching the cyclic rate of the signal
        const double p4 = pairRate(a4, b4), p2 = pairRate(a2, b2);
        const bool pi4pair = pair4 && p4 > 0 && (near(p4, rFrq, 0.04) || near(p4, rEnv, 0.04)) && !(pair2 && near(p2, p4, 0.04));

        // decide
        const bool constEnv = cov < 0.22;
        const bool anyLine = a2.db > LINE || a4.db > LINE || a8.db > LINE;
        if (constEnv && monotone > 0.8 && flatHist < 2.5 && bw > 50e3) {
            r.modulation = "Chirp";
        }
        else if (cov > 0.9 && pHi > 30 * std::max(pLo, 1e-12f)) {
            r.modulation = "OOK/ASK";
            r.symbolRate = rEnv;
        }
        else if (constEnv && peaks.size() == 4) {
            r.modulation = "4FSK";
            r.symbolRate = rFrq;
        }
        else if (constEnv && peaks.size() == 2) {
            // GMSK: smooth transitions (weak rate line in the frequency changes) or
            // modulation index 0.5; else plain 2FSK
            const double h = rFrq > 0 ? 2 * r.deviation / rFrq : 0;
            if (pair2 && (strFrq < 15 || fabs(h - 0.5) < 0.15)) {
                r.modulation = "GMSK";
                r.symbolRate = strFrq < 15 ? pairRate(a2, b2) : rFrq;
            }
            else {
                r.modulation = "2FSK";
                r.symbolRate = rFrq;
            }
        }
        else if (constEnv && peaks.size() >= 3 && strFrq > 12) {
            r.modulation = "MFSK";
            r.symbolRate = rFrq;
        }
        else if (!constEnv && !carrier && pair4 && (a4.db > a2.db + 7.0f || pi4pair)) {
            r.modulation = "pi/4-DQPSK";
            r.symbolRate = pairRate(a4, b4);
        }
        else if (!constEnv && !carrier && a2.db > LINE && !pair2) {
            r.modulation = "BPSK";
            r.symbolRate = rEnv;
        }
        else if (!constEnv && !carrier && a4.db > LINE && !pair4) {
            r.modulation = "QPSK";
            r.symbolRate = rEnv;
        }
        else if (!constEnv && !carrier && a8.db > LINE && a4.db < LINE) {
            r.modulation = "8PSK";
            r.symbolRate = rEnv;
        }
        else if (cov > 0.42 && !carrier && !anyLine && bw > 100e3) {
            r.modulation = "OFDM";
        }
        else if (!constEnv && !carrier && strEnv > 12) {
            r.modulation = "PSK/QAM";
            r.symbolRate = rEnv;
        }
        if (r.symbolRate > 0) { r.symbolRate = snapRate(r.symbolRate); }
        r.digital = !r.modulation.empty();
        if (r.digital) { r.systems = systemsFor(r, bw, f); }

        // the evidence, in words (English / German)
        if (r.digital) {
            char e[400], g[400];
            const std::string& m = r.modulation;
            const double rs = r.symbolRate;
            if (m == "pi/4-DQPSK") {
                snprintf(e, sizeof(e), "Two x4 spectral lines (%.0f/%.0f dB) exactly %.0f Bd apart: pi/4-DQPSK.", a4.db, b4.db, rs);
                snprintf(g, sizeof(g), "Zwei x4-Spektrallinien (%.0f/%.0f dB) im Abstand von genau %.0f Baud: pi/4-DQPSK.", a4.db, b4.db, rs);
            }
            else if (m == "QPSK") {
                snprintf(e, sizeof(e), "One x4 spectral line (%.0f dB), none at x2: QPSK; symbol rate %.0f Bd from the envelope line.", a4.db, rs);
                snprintf(g, sizeof(g), "Eine x4-Spektrallinie (%.0f dB), keine bei x2: QPSK; Symbolrate %.0f Baud aus der Hüllkurvenlinie.", a4.db, rs);
            }
            else if (m == "BPSK") {
                snprintf(e, sizeof(e), "Spectral line at x2 (%.0f dB): BPSK; %.0f Bd from the envelope line.", a2.db, rs);
                snprintf(g, sizeof(g), "Spektrallinie bei x2 (%.0f dB): BPSK; %.0f Baud aus der Hüllkurvenlinie.", a2.db, rs);
            }
            else if (m == "8PSK") {
                snprintf(e, sizeof(e), "Spectral line only at x8 (%.0f dB): 8PSK; %.0f Bd.", a8.db, rs);
                snprintf(g, sizeof(g), "Spektrallinie nur bei x8 (%.0f dB): 8PSK; %.0f Baud.", a8.db, rs);
            }
            else if (m == "GMSK" || m == "MSK") {
                snprintf(e, sizeof(e), "Constant envelope, two frequency levels (+-%.1f kHz), x2 line pair %.0f Bd apart: %s.", r.deviation / 1000, rs, m.c_str());
                snprintf(g, sizeof(g), "Konstante Hüllkurve, zwei Frequenzstufen (+-%.1f kHz), x2-Linienpaar im Abstand von %.0f Baud: %s.", r.deviation / 1000, rs, m.c_str());
            }
            else if (m == "4FSK" || m == "2FSK" || m == "MFSK") {
                snprintf(e, sizeof(e), "Constant envelope, %d frequency levels (outer +-%.1f kHz), steps at %.0f Bd: %s.", (int)peaks.size(), r.deviation / 1000, rs, m.c_str());
                snprintf(g, sizeof(g), "Konstante Hüllkurve, %d Frequenzstufen (außen +-%.1f kHz), Wechsel mit %.0f Baud: %s.", (int)peaks.size(), r.deviation / 1000, rs, m.c_str());
            }
            else if (m == "OFDM") {
                snprintf(e, sizeof(e), "Noise-like envelope (%.2f), flat spectrum, no spectral lines: many carriers at once, OFDM.", cov);
                snprintf(g, sizeof(g), "Rauschartige Hüllkurve (%.2f), flaches Spektrum, keine Spektrallinien: viele Träger gleichzeitig, OFDM.", cov);
            }
            else if (m == "Chirp") {
                snprintf(e, sizeof(e), "The frequency sweeps through the whole band again and again: chirp spread spectrum.");
                snprintf(g, sizeof(g), "Die Frequenz läuft immer wieder durch das ganze Band: Chirp-Spreizspektrum.");
            }
            else if (m == "OOK/ASK") {
                snprintf(e, sizeof(e), "The carrier is switched on and off: OOK/ASK.");
                snprintf(g, sizeof(g), "Der Träger wird ein- und ausgeschaltet: OOK/ASK.");
            }
            else {
                snprintf(e, sizeof(e), "Varying envelope with a symbol-rate line at %.0f Bd (%.0f dB) but no clean power line: linear modulation (PSK/QAM).", rs, strEnv);
                snprintf(g, sizeof(g), "Schwankende Hüllkurve mit Symbolratenlinie bei %.0f Baud (%.0f dB), aber keine saubere Potenzlinie: lineare Modulation (PSK/QAM).", rs, strEnv);
            }
            r.whyEn = e;
            r.whyDe = g;
            // channel the width fits
            static const double CH[] = { 6250, 12500, 25000, 50000, 100000, 200000, 1536000, 8000000 };
            double ch = 0;
            for (double c : CH) { if (bw <= c * 1.05) { ch = c; break; } }
            if (ch > 0) {
                char cs[32], csDe[32];
                if (ch < 1e6) {
                    snprintf(cs, sizeof(cs), "%g kHz", ch / 1000);
                    snprintf(csDe, sizeof(csDe), "%g-kHz", ch / 1000);
                }
                else {
                    snprintf(cs, sizeof(cs), "%g MHz", ch / 1e6);
                    snprintf(csDe, sizeof(csDe), "%g-MHz", ch / 1e6);
                }
                char we[96], wg[96];
                snprintf(we, sizeof(we), " Width %.1f kHz fits a %s channel.", bw / 1000, cs);
                snprintf(wg, sizeof(wg), " Breite %.1f kHz passt zu einem %s-Kanal.", bw / 1000, csDe);
                r.whyEn += we;
                r.whyDe += wg;
            }
            if (!r.systems.empty()) {
                const std::string first = r.systems.substr(0, r.systems.find(", "));
                r.whyEn += " " + m + " at " + std::to_string((int)rs) + " Bd is " + first + (r.systems.find(", ") != std::string::npos ? " (or another listed system)." : ".");
                r.whyDe += " " + m + " mit " + std::to_string((int)rs) + " Baud ist " + first + (r.systems.find(", ") != std::string::npos ? " (oder ein anderes genanntes System)." : ".");
            }
        }

        char d[260];
        snprintf(d, sizeof(d), "env %.2f | FSK levels %d | carrier %.0f dB | x2 %.0f/%.0f x4 %.0f/%.0f x8 %.0f dB | rate env %.0f (%.0f dB) frq %.0f (%.0f dB) | duty %.2f | sweep %.2f flat %.1f",
                 cov, (int)peaks.size(), a1.db, a2.db, b2.db, a4.db, b4.db, a8.db, rEnv, strEnv, rFrq, strFrq, duty, monotone, flatHist);
        r.details = d;
        return r;
    }
}
