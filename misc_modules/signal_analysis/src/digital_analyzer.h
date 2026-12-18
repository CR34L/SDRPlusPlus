#pragma once
#include <vector>
#include <complex>
#include <string>
#include <algorithm>
#include <numeric>
#include <cmath>
#include <cstdio>
#include <mutex>
#include <fftw3.h>
#include "system_table.h"

// Modulation classifier for a short stretch of complex baseband (centred on the
// signal). Analysis only: modulation, symbol rate, carrier offset, constellation,
// SNR and the known systems that fit; nothing is decoded.
//
// Steps:
//  1. Welch spectrum: occupied band, centre, noise floor, in-band SNR.
//  2. The signal is moved to 0 Hz and band-limited (one FFT, masks for the
//     different filters, among them a root-raised-cosine matched filter).
//  3. Envelope: kurtosis E|x|^4/E|x|^2^2 with the noise share removed tells a
//     constant envelope (FSK, GMSK, FM) from linear modulation (PSK, QAM, OFDM);
//     a two-level envelope with short runs is OOK, with long runs TDMA bursts
//     (then only the bursts are analysed).
//  4. Cyclostationary lines: |x|^2 (symbol rate of linear modulation), the FM
//     discriminator's transitions (symbol rate of FSK), x^2/x^4/x^8 centre lines
//     and line pairs (carrier offset; OQPSK, GMSK, pi/4-DQPSK signatures).
//  5. Linear: matched filter, Oerder-Meyr timing with the rate refined over
//     blocks, symbols. Differential phase moments D2/D4/D8 of consecutive symbols
//     (insensitive to carrier offset) give the PSK order: BPSK D2, QPSK +D4,
//     pi/4-DQPSK -D4, 8PSK D8 only; 16QAM vs QPSK by decision-directed EVM;
//     OQPSK by sampling I and Q half a symbol apart. Then carrier removal,
//     constellation and EVM.
//  6. FSK: discriminator sampled at the symbol centres, 1-D k-means with 2 and 4
//     levels; the modulation index splits GFSK / GMSK / 2FSK.
//  7. Else: OFDM by its cyclic-prefix correlation, chirps, AFSK tones, analog
//     AM (carrier) / FM (constant envelope); otherwise "unknown".
namespace digital_analyzer {
    typedef std::complex<float> cf;

    struct Result {
        bool valid = false;
        bool digital = false;
        std::string modulation;   // e.g. "4FSK", "pi/4-DQPSK", "OFDM", "FM (analog)"; empty = unknown
        double symbolRate = 0;    // Bd, 0 = not found
        double deviation = 0;     // FSK: outer deviation in Hz
        bool bursty = false;
        std::string systems;      // matching systems, best first, e.g. "DMR, P25 Phase 1 (C4FM)"
        std::string verified;     // identified by its sync word, e.g. "DMR base station, Color Code 1, 6x CSBK"
        std::string details;      // feature values for the curious
        std::string whyEn, whyDe; // the evidence in words

        float confidence = 0;     // 0..1 for the modulation
        std::string runnerUp;     // second best modulation
        float runnerUpConf = 0;
        double carrierOffset = 0; // Hz, signal carrier relative to the centre of the snippet
        double bandwidth = 0;     // Hz, occupied bandwidth measured in the snippet
        float snrDb = 0;          // in-band SNR (linear modulation: from the EVM)
        float evmPct = -1;        // < 0: not measured
        double rateMeasured = 0;  // symbol rate before snapping to a known one
        std::vector<cf> constellation;  // symbols after carrier removal, unit RMS (at most 1024)
        std::vector<float> fskHist;     // FM discriminator histogram (64 bins over +-fskSpan)
        double fskSpan = 0;             // Hz
        std::vector<float> fskLevels;   // Hz, the frequency levels found
        double ofdmSpacing = 0;   // Hz, OFDM subcarrier spacing
        double ofdmGuard = 0;     // s, OFDM cyclic prefix
    };

    // the numbers behind a decision (for the test harness and the details line)
    struct Features {
        double f0 = 0, B = 0, snrBand = 0;
        double kRaw = 0, kSig = 0;
        double ookContrast = 0, ookEta = 0, ookOnFrac = 0, ookRun = 0, ookRate = 0;
        int ookRuns = 0;
        bool ook = false, bursty = false;
        double rEnv = 0, rFsk = 0;
        float sEnv = 0, sFsk = 0;
        float l2 = 0, l4 = 0, l8 = 0, carrierDb = 0;
        double pair2 = 0, pair4 = 0;
        float pair2Db = 0, pair4Db = 0;
        double rateLin = 0, rateOq = 0;
        float d2 = 0, d4 = 0, d4re = 0, d8 = 0, d4oq = 0, d4al = 0, omMag = 0, rho4 = 0, sLin = 0, kSym = 0, msk = 0, sTrans = 0;
        double rTrans = 0;
        double mskRate = 0;
        float evmBpsk = 1, evmQpsk = 1, evm8 = 1, evmQam = 1;
        int fskK = 0;
        float w2 = 1, w4 = 1, innerRatio = 0, h = 0, minPop = 0;
        double fskDev = 0;
        float cpCorr = 0, cpRel = 0, sweep = 0, flat = 0, afsk = 0, fiSpread = 0;
    };

    // ---------------------------------------------------------------- FFT helpers

    // FFTW's planner is not thread safe; the worker and the burst recorder both plan
    inline std::mutex& fftwMutex() {
        static std::mutex m;
        return m;
    }

    class Fft {
    public:
        Fft(int n, bool inverse = false) : n(n) {
            buf = (fftwf_complex*)fftwf_malloc(sizeof(fftwf_complex) * n);
            std::lock_guard<std::mutex> lck(fftwMutex());
            plan = fftwf_plan_dft_1d(n, buf, buf, inverse ? FFTW_BACKWARD : FFTW_FORWARD, FFTW_ESTIMATE);
        }
        ~Fft() {
            {
                std::lock_guard<std::mutex> lck(fftwMutex());
                fftwf_destroy_plan(plan);
            }
            fftwf_free(buf);
        }
        Fft(const Fft&) = delete;
        Fft& operator=(const Fft&) = delete;
        cf* data() { return (cf*)buf; }
        void run() { fftwf_execute(plan); }
        const int n;

    private:
        fftwf_complex* buf;
        fftwf_plan plan;
    };

    inline int pow2ge(int n) {
        int p = 1;
        while (p < n) { p <<= 1; }
        return p;
    }
    inline int pow2le(int n) {
        int p = 1;
        while (p * 2 <= n) { p <<= 1; }
        return p;
    }

    // power spectrum in dB, DC in the middle; returns resolution in Hz per bin
    inline double spectrumDb(const std::vector<cf>& in, double fs, std::vector<float>& out) {
        int n = pow2le(std::min<int>((int)in.size(), 65536));
        if (n < 2) { out.clear(); return fs; }
        Fft f(n);
        cf* b = f.data();
        for (int i = 0; i < n; i++) { b[i] = in[i] * (0.5f - 0.5f * cosf(2.0f * (float)M_PI * i / (n - 1))); }
        f.run();
        out.resize(n);
        for (int i = 0; i < n; i++) { out[i] = 10.0f * log10f(std::norm(b[(i + n / 2) % n]) + 1e-20f); }
        return fs / n;
    }

    inline float median(std::vector<float> v) {
        if (v.empty()) { return 0; }
        std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
        return v[v.size() / 2];
    }

    inline float percentile(std::vector<float> v, double q) {
        if (v.empty()) { return 0; }
        size_t k = std::min(v.size() - 1, (size_t)(q * v.size()));
        std::nth_element(v.begin(), v.begin() + k, v.end());
        return v[k];
    }

    // power spectrum of v (Hann window, zero padded to N), DC in the middle
    inline std::vector<float> powerSpectrum(const std::vector<cf>& v, int N) {
        Fft f(N);
        cf* b = f.data();
        const int n = std::min((int)v.size(), N);
        for (int i = 0; i < N; i++) { b[i] = 0; }
        for (int i = 0; i < n; i++) { b[i] = v[i] * (0.5f - 0.5f * cosf(2.0f * (float)M_PI * i / std::max(1, n - 1))); }
        f.run();
        std::vector<float> out(N);
        for (int i = 0; i < N; i++) { out[i] = std::norm(b[(i + N / 2) % N]); }
        return out;
    }

    // positive-frequency power spectrum of a real feature (mean removed), bins 0..N/2
    inline std::vector<float> realSpectrum(const std::vector<float>& v, int N) {
        const double mean = std::accumulate(v.begin(), v.end(), 0.0) / std::max<size_t>(1, v.size());
        std::vector<cf> c(v.size());
        for (size_t i = 0; i < v.size(); i++) { c[i] = cf((float)(v[i] - mean), 0); }
        std::vector<float> s = powerSpectrum(c, N);
        return std::vector<float>(s.begin() + N / 2, s.end());
    }

    // averaged spectrum (Welch, Hann, 50 % overlap), DC in the middle, sums to 1
    inline std::vector<float> welch(const std::vector<cf>& x, int nfft) {
        std::vector<float> acc(nfft, 0);
        Fft f(nfft);
        cf* b = f.data();
        const int n = (int)x.size();
        for (int st = 0; st + nfft <= n; st += nfft / 2) {
            for (int i = 0; i < nfft; i++) { b[i] = x[st + i] * (0.5f - 0.5f * cosf(2.0f * (float)M_PI * i / (nfft - 1))); }
            f.run();
            for (int i = 0; i < nfft; i++) { acc[i] += std::norm(b[(i + nfft / 2) % nfft]); }
        }
        const double sum = std::accumulate(acc.begin(), acc.end(), 0.0);
        for (auto& a : acc) { a = (float)(a / std::max(sum, 1e-30)); }
        return acc;
    }

    struct Peak {
        double bin = -1;  // fractional
        float pw = 0;
        float db = 0;     // above the median of the reference range
    };

    inline float rangeMedian(const std::vector<float>& s, int lo, int hi) {
        lo = std::max(0, lo);
        hi = std::min((int)s.size() - 1, hi);
        if (hi < lo) { return 1e-30f; }
        return std::max(1e-30f, median(std::vector<float>(s.begin() + lo, s.begin() + hi + 1)));
    }

    // spectrum divided by its local background (mean log power of +-W bins, the
    // centre +-3 bins left out), so lines stand out of coloured continua
    inline std::vector<float> whiten(const std::vector<float>& s, int W = 48) {
        const int n = (int)s.size();
        std::vector<double> cs(n + 1, 0);
        for (int i = 0; i < n; i++) { cs[i + 1] = cs[i] + log(s[i] + 1e-30); }
        auto sum = [&](int a, int b) { a = std::max(a, 0); b = std::min(b, n - 1); return b >= a ? std::make_pair(cs[b + 1] - cs[a], b - a + 1) : std::make_pair(0.0, 0); };
        std::vector<float> w(n);
        for (int i = 0; i < n; i++) {
            auto all = sum(i - W, i + W), mid = sum(i - 3, i + 3);
            const int cnt = all.second - mid.second;
            const double bg = cnt > 0 ? (all.first - mid.first) / cnt : log(s[i] + 1e-30);
            // the mean of log power of noise lies 2.5 dB under its mean power
            w[i] = (float)((s[i] + 1e-30) / exp(bg) / 1.78);
        }
        return w;
    }

    // strongest bin in [lo, hi], refined by a parabola on the log power; strength
    // against the median of [mlo, mhi], excluding +-skip bins around exclude
    inline Peak findPeak(const std::vector<float>& s, int lo, int hi, float med, double exclude = -1e9, int skip = 0) {
        Peak p;
        lo = std::max(0, lo);
        hi = std::min((int)s.size() - 1, hi);
        int best = -1;
        for (int i = lo; i <= hi; i++) {
            if (fabs(i - exclude) <= skip) { continue; }
            if (best < 0 || s[i] > s[best]) { best = i; }
        }
        if (best < 0) { return p; }
        double off = 0;
        if (best > 0 && best < (int)s.size() - 1) {
            const double a = log(s[best - 1] + 1e-30), b = log(s[best] + 1e-30), c = log(s[best + 1] + 1e-30);
            const double den = a - 2 * b + c;
            if (den < 0) { off = std::clamp(0.5 * (a - c) / den, -0.5, 0.5); }
        }
        p.bin = best + off;
        p.pw = s[best];
        p.db = 10.0f * log10f(s[best] / med);
        return p;
    }

    // symbol-rate line of a real feature in [minRate, maxRate]; a line about half as
    // high in frequency and nearly as strong is the real rate (the found one a harmonic)
    inline double featureRate(const std::vector<float>& feat, double fs, double minRate, double maxRate, float& strength) {
        strength = 0;
        const int N = std::min(pow2ge((int)feat.size()), 262144);
        std::vector<float> s = whiten(realSpectrum(feat, N));
        const double res = fs / N;
        const int lo = std::max(4, (int)(minRate / res)), hi = std::min((int)s.size() - 2, (int)(maxRate / res));
        if (hi <= lo + 2) { return 0; }
        Peak p = findPeak(s, lo, hi, 1.0f);
        if (p.bin < 0) { return 0; }
        for (int it = 0; it < 2; it++) {
            const int h = (int)lround(p.bin / 2), w = std::max(2, (int)(p.bin / 100));
            if (h - w < lo) { break; }
            Peak q = findPeak(s, h - w, h + w, 1.0f);
            if (q.bin > 0 && q.db > 12.0f && q.db >= p.db - 6.0f) { p = q; } else { break; }
        }
        strength = p.db;
        return p.bin * res;
    }

    // Catmull-Rom interpolation of y at fractional index t
    inline cf interp(const std::vector<cf>& y, double t) {
        const int n = (int)y.size();
        int i = (int)floor(t);
        const float u = (float)(t - i);
        auto at = [&](int k) { return y[std::clamp(k, 0, n - 1)]; };
        const cf p0 = at(i - 1), p1 = at(i), p2 = at(i + 1), p3 = at(i + 2);
        return p1 + 0.5f * u * (p2 - p0 + u * (2.0f * p0 - 5.0f * p1 + 4.0f * p2 - p3 + u * (3.0f * (p1 - p2) + p3 - p0)));
    }

    // Oerder & Meyr: phase of the cyclic component of feature g at rate (Bd). The
    // rate is refined from the phase drift over blocks of ~48 symbols.
    inline void omTiming(const std::vector<float>& g, double fs, double& rate, double& phase, float& mag) {
        const int n = (int)g.size();
        for (int it = 0; it < 2; it++) {
            const double sps = fs / rate;
            const int blk = std::max(16, (int)(48 * sps));
            const int nb = n / blk;
            if (nb < 4) { break; }
            std::vector<double> ph(nb), w(nb), tc(nb);
            const double om = 2 * M_PI * rate / fs;
            double prev = 0;
            for (int b = 0; b < nb; b++) {
                std::complex<double> c = 0;
                for (int i = b * blk; i < (b + 1) * blk; i++) { c += (double)g[i] * std::polar(1.0, -om * i); }
                double a = std::arg(c);
                if (b > 0) {
                    while (a - prev > M_PI) { a -= 2 * M_PI; }
                    while (a - prev < -M_PI) { a += 2 * M_PI; }
                }
                prev = a;
                ph[b] = a;
                w[b] = std::abs(c);
                tc[b] = (b + 0.5) * blk;
            }
            double sw = 0, st = 0, sp = 0;
            for (int b = 0; b < nb; b++) { sw += w[b]; st += w[b] * tc[b]; sp += w[b] * ph[b]; }
            if (sw <= 0) { break; }
            const double mt = st / sw, mp = sp / sw;
            double num = 0, den = 0;
            for (int b = 0; b < nb; b++) { num += w[b] * (tc[b] - mt) * (ph[b] - mp); den += w[b] * (tc[b] - mt) * (tc[b] - mt); }
            if (den <= 0) { break; }
            const double slope = num / den;  // rad per sample
            const double d = slope * fs / (2 * M_PI);
            if (fabs(d) > 0.02 * rate) { break; }  // not a clean line: keep the rate
            rate += d;
        }
        const double om = 2 * M_PI * rate / fs;
        std::complex<double> c = 0;
        double sa = 0;
        const double mean = std::accumulate(g.begin(), g.end(), 0.0) / std::max(1, n);
        for (int i = 0; i < n; i++) {
            c += (double)g[i] * std::polar(1.0, -om * i);
            sa += fabs(g[i] - mean);
        }
        phase = std::arg(c);
        mag = (float)(std::abs(c) / std::max(sa, 1e-30));
    }

    // sample y at rate with the cyclic phase of the timing feature; offset in symbols
    inline std::vector<cf> sampleAt(const std::vector<cf>& y, double fs, double rate, double phase, double offset = 0) {
        std::vector<cf> s;
        const double sps = fs / rate;
        double t0 = -phase / (2 * M_PI) * sps + offset * sps;
        t0 = fmod(t0, sps);
        if (t0 < 0) { t0 += sps; }
        for (double t = t0 + 4 * sps; t < y.size() - 4 * sps; t += sps) { s.push_back(interp(y, t)); }
        return s;
    }

    inline void normalise(std::vector<cf>& s) {
        double p = 0;
        for (auto& v : s) { p += std::norm(v); }
        p = sqrt(p / std::max<size_t>(1, s.size()));
        if (p > 0) { for (auto& v : s) { v /= (float)p; } }
    }

    // mean of (z/|z|)^M over z = s[k] conj(s[k-1]) (offset: compare with k-step)
    inline cf diffMoment(const std::vector<cf>& s, int M, int step = 1) {
        std::complex<double> a = 0;
        int cnt = 0;
        for (size_t k = step; k < s.size(); k++) {
            cf z = s[k] * std::conj(s[k - step]);
            const float m = std::abs(z);
            if (m < 1e-9f) { continue; }
            a += std::pow(std::complex<double>(z / m), M);
            cnt++;
        }
        return cnt ? cf((float)(a.real() / cnt), (float)(a.imag() / cnt)) : cf(0, 0);
    }

    inline std::vector<cf> pskPoints(int M, double rot) {
        std::vector<cf> p;
        for (int i = 0; i < M; i++) { p.push_back(std::polar(1.0f, (float)(rot + 2 * M_PI * i / M))); }
        return p;
    }
    inline std::vector<cf> qam16Points() {
        std::vector<cf> p;
        for (int i = -3; i <= 3; i += 2) {
            for (int q = -3; q <= 3; q += 2) { p.push_back(cf((float)i, (float)q) / sqrtf(10.0f)); }
        }
        return p;
    }

    // decision-directed EVM (rms, relative to the constellation's rms) with a fitted
    // complex gain
    inline float ddEvm(const std::vector<cf>& s, const std::vector<cf>& pts) {
        if (s.empty()) { return 1; }
        std::complex<double> a = 1;
        double e2 = 0;
        for (int it = 0; it < 4; it++) {
            std::complex<double> num = 0;
            double den = 0;
            e2 = 0;
            for (const cf& v : s) {
                const std::complex<double> u = std::complex<double>(v) / a;
                double bd = 1e30;
                cf best = pts[0];
                for (const cf& p : pts) {
                    const double d = std::norm(u - std::complex<double>(p));
                    if (d < bd) { bd = d; best = p; }
                }
                e2 += bd;
                num += std::complex<double>(v) * std::conj(std::complex<double>(best));
                den += std::norm(best);
            }
            if (den > 0) { a = num / den; }
        }
        return (float)sqrt(e2 / s.size());
    }

    // 1-D k-means, centres sorted; returns the within-cluster variance
    inline double kmeans1d(const std::vector<float>& v, int K, std::vector<double>& ctr, std::vector<int>& cnt) {
        std::vector<float> s = v;
        std::sort(s.begin(), s.end());
        ctr.assign(K, 0);
        cnt.assign(K, 0);
        if (s.empty()) { return 0; }
        for (int k = 0; k < K; k++) { ctr[k] = s[std::min(s.size() - 1, (size_t)((k + 0.5) / K * s.size()))]; }
        double w = 0;
        for (int it = 0; it < 30; it++) {
            std::vector<double> sum(K, 0);
            std::fill(cnt.begin(), cnt.end(), 0);
            w = 0;
            for (float x : s) {
                int b = 0;
                for (int k = 1; k < K; k++) { if (fabs(x - ctr[k]) < fabs(x - ctr[b])) { b = k; } }
                sum[b] += x;
                cnt[b]++;
                w += (x - ctr[b]) * (x - ctr[b]);
            }
            for (int k = 0; k < K; k++) { if (cnt[k]) { ctr[k] = sum[k] / cnt[k]; } }
            std::sort(ctr.begin(), ctr.end());
        }
        return w / s.size();
    }

    // logistic helper for the scores: 0 at a, 1 at b (either direction)
    inline float ramp(double v, double a, double b) {
        double t = (v - a) / (b - a);
        return (float)std::clamp(t, 0.0, 1.0);
    }

    // ---------------------------------------------------------------- the classifier

    // x: baseband centred on the signal, fs: its sample rate, bw: occupied bandwidth
    // as seen in the main FFT (a hint), f: the signal's frequency (for the system
    // table only, 0 = unknown). feat: optional, receives the feature values.
    inline Result analyze(const std::vector<cf>& xin, double fs, double bw, double freq, Features* featOut = nullptr, bool gated = false) {
        Result r;
        Features F;
        // at most what the centring FFT below holds (2^19 with 1/8 zero padding): the
        // filters copy n samples out of it, and a longer capture would read past its end
        const int n = std::min((int)xin.size(), (1 << 19) / 9 * 8);
        if (n < 1024 || fs <= 0) { return r; }
        r.valid = true;

        // ---- 0. unit power
        std::vector<cf> x(xin.begin(), xin.begin() + n);
        {
            double p = 0;
            for (auto& v : x) { p += std::norm(v); }
            p /= n;
            if (!(p > 0)) { return r; }
            const float g = (float)(1.0 / sqrt(p));
            for (auto& v : x) { v *= g; }
        }

        // ---- 1. Welch spectrum: band, centre, noise
        const int nf = std::clamp(pow2le(n / 8), 256, 4096);
        std::vector<float> psd = welch(x, nf);
        const double res = fs / nf;
        const int c = nf / 2;
        std::vector<float> ps(nf);
        for (int i = 0; i < nf; i++) {
            double a = 0;
            int m = 0;
            for (int k = -2; k <= 2; k++) {
                if (i + k >= 0 && i + k < nf) { a += psd[i + k]; m++; }
            }
            ps[i] = (float)(a / m);
        }
        const int e0 = nf / 20, e1 = nf - nf / 20;
        const float floorP = percentile(std::vector<float>(ps.begin() + e0, ps.begin() + e1), 0.15);
        // noise: in a ring just outside the band the main FFT saw (bw), where the
        // capture's channel filter is still about as open as in the band; the far
        // edges of the snippet are attenuated by that filter
        float n0 = floorP;
        if (bw > 0) {
            std::vector<float> nb;
            const int a = (int)(0.58 * bw / res) + 1, b = (int)(0.72 * bw / res) + 2;
            for (int i = c - b; i <= c - a; i++) { if (i >= e0) { nb.push_back(ps[i]); } }
            for (int i = c + a; i <= c + b; i++) { if (i < e1) { nb.push_back(ps[i]); } }
            if (nb.size() >= 4) { n0 = std::max(floorP, median(nb)); }
        }
        int pk = c;
        for (int i = (int)(nf * 0.12); i < (int)(nf * 0.88); i++) { if (ps[i] > ps[pk]) { pk = i; } }
        const float thr = std::max(n0 * 2.0f, ps[pk] * 0.003f);
        int lo = pk, hi = pk;
        {
            const int gap = std::max(2, nf / 25);
            for (int i = pk - 1, miss = 0; i >= e0 && miss <= gap; i--) {
                if (ps[i] >= thr) { lo = i; miss = 0; } else { miss++; }
            }
            for (int i = pk + 1, miss = 0; i < e1 && miss <= gap; i++) {
                if (ps[i] >= thr) { hi = i; miss = 0; } else { miss++; }
            }
        }
        double B = (hi - lo + 1) * res;
        if (hi - lo < 3) { B = std::max(bw, 4 * res); }
        B = std::min(B, 0.9 * fs);
        double f0;
        {
            double num = 0, den = 0, pin = 0;
            for (int i = lo; i <= hi; i++) {
                const double v = std::max(0.0, (double)psd[i] - n0);
                num += v * (i - c) * res;
                den += v;
                pin += psd[i];
            }
            f0 = den > 0 ? num / den : 0;
            const double nin = (double)n0 * (hi - lo + 1);
            F.snrBand = std::max(1e-3, (pin - nin) / std::max(nin, 1e-12));
        }
        // a carrier in the plain spectrum (AM, OOK, residual carrier)
        {
            const int cb = std::clamp((int)lround(f0 / res) + c, 0, nf - 1);
            int best = cb;
            for (int i = std::max(0, cb - 2); i <= std::min(nf - 1, cb + 2); i++) { if (psd[i] > psd[best]) { best = i; } }
            std::vector<float> band(psd.begin() + lo, psd.begin() + hi + 1);
            F.carrierDb = 10.0f * log10f(psd[best] / std::max(1e-30f, median(band)));
        }
        F.f0 = f0;
        F.B = B;
        r.bandwidth = B;

        // ---- 2. centre the signal, one FFT, filters as masks
        const int N2 = std::min(pow2ge(n + n / 8), 1 << 19);
        std::vector<cf> X(N2);
        {
            Fft fw(N2);
            cf* b = fw.data();
            const double om = -2 * M_PI * f0 / fs;
            for (int i = 0; i < N2; i++) { b[i] = i < n ? x[i] * std::polar(1.0f, (float)fmod(om * i, 2 * M_PI)) : cf(0, 0); }
            fw.run();
            std::copy(b, b + N2, X.begin());
        }
        auto binHz = [&](int k) { return (k < N2 / 2 ? k : k - N2) * fs / N2; };
        auto filtered = [&](auto H) {
            Fft inv(N2, true);
            cf* b = inv.data();
            for (int k = 0; k < N2; k++) { b[k] = X[k] * (float)H(binHz(k)); }
            inv.run();
            std::vector<cf> y(n);
            for (int i = 0; i < n; i++) { y[i] = b[i] / (float)N2; }
            return y;
        };
        const double half = 0.55 * B + 2 * res, taper = 0.1 * B + res;
        auto bandMask = [&](double f) {
            const double a = fabs(f);
            if (a <= half) { return 1.0; }
            if (a >= half + taper) { return 0.0; }
            return 0.5 + 0.5 * cos(M_PI * (a - half) / taper);
        };
        std::vector<cf> xb = filtered(bandMask);
        const double nDens = n0 / res;  // noise power per Hz (unit total power)
        const double Nb = nDens * (2 * half + taper);
        double m2 = 0, m4 = 0;
        for (auto& v : xb) {
            const double p = std::norm(v);
            m2 += p;
            m4 += p * p;
        }
        m2 /= n;
        m4 /= n;
        // ---- 3. envelope
        {
            const double S = std::max(m2 - Nb, 0.02 * m2), Nn = m2 - S;
            F.kRaw = m4 / (m2 * m2);
            F.kSig = (m4 - 4 * S * Nn - 2 * Nn * Nn) / (S * S);
        }

        // ---- on/off: OOK and bursts
        {
            // OOK spectra are dominated by the carrier, so the measured band is
            // narrow; the keying edges need the wider of it and the main FFT's width
            const double Bk = std::max(B, std::min(bw, 0.8 * fs));
            const int Ls = std::max(1, (int)lround(fs / Bk));
            const double hk = 0.55 * Bk + 2 * res;
            std::vector<cf> xk = Bk > 1.2 * B ? filtered([&](double f) { return fabs(f) <= hk ? 1.0 : (fabs(f) >= hk + taper ? 0.0 : 0.5 + 0.5 * cos(M_PI * (fabs(f) - hk) / taper)); }) : xb;
            std::vector<float> pw(n);
            double acc = 0;
            for (int i = 0; i < n + Ls / 2; i++) {
                if (i < n) { acc += std::norm(xk[i]); }
                if (i - Ls >= 0) { acc -= std::norm(xk[i - Ls]); }
                const int o = i - Ls / 2;
                if (o >= 0 && o < n) { pw[o] = (float)std::max(acc / Ls, 1e-12); }
            }
            std::vector<float> lp(n);
            for (int i = 0; i < n; i++) { lp[i] = log10f(pw[i]); }
            const float a = percentile(lp, 0.01), b = percentile(lp, 0.999);
            if (b - a > 0.3f) {
                const int HB = 64;
                std::vector<double> h(HB, 0);
                for (float v : lp) { h[std::clamp((int)((v - a) / (b - a) * HB), 0, HB - 1)] += 1; }
                double tot = 0, totMu = 0;
                for (int i = 0; i < HB; i++) { tot += h[i]; totMu += h[i] * i; }
                double totVar = 0;
                for (int i = 0; i < HB; i++) { totVar += h[i] * (i - totMu / tot) * (i - totMu / tot); }
                double w0 = 0, mu0 = 0, bestBv = -1;
                int bestT = HB / 2;
                for (int t = 0; t < HB - 1; t++) {
                    w0 += h[t];
                    mu0 += h[t] * t;
                    const double w1 = tot - w0;
                    if (w0 <= 0 || w1 <= 0) { continue; }
                    const double m0 = mu0 / w0, m1 = (totMu - mu0) / w1;
                    const double bv = w0 * w1 * (m0 - m1) * (m0 - m1) / tot;
                    if (bv > bestBv) { bestBv = bv; bestT = t; }
                }
                F.ookEta = totVar > 0 ? bestBv / totVar : 0;
                const float tl = a + (bestT + 1.0f) / HB * (b - a);
                double sLo = 0, sHi = 0;
                int nLo = 0, nHi = 0;
                for (int i = 0; i < n; i++) {
                    if (lp[i] > tl) { sHi += pw[i]; nHi++; } else { sLo += pw[i]; nLo++; }
                }
                if (nLo && nHi) {
                    F.ookContrast = (sHi / nHi) / std::max(sLo / nLo, 1e-12);
                    F.ookOnFrac = (double)nHi / n;
                }
                // runs above the threshold, with hysteresis
                const float up = tl + 0.15f, dn = tl - 0.15f;
                bool on = lp[0] > tl;
                int start = 0;
                std::vector<int> runs;
                std::vector<std::pair<int, int>> segs;
                for (int i = 1; i < n; i++) {
                    if (!on && lp[i] > up) { on = true; start = i; }
                    else if (on && lp[i] < dn) {
                        on = false;
                        runs.push_back(i - start);
                        segs.push_back({ start, i });
                    }
                }
                F.ookRuns = (int)runs.size();
                // symbol length: the shortest common pulse / gap; the mean of the
                // runs near it, each divided by its multiple
                {
                    std::vector<float> all;
                    for (size_t k = 1; k < segs.size(); k++) { all.push_back((float)(segs[k].first - segs[k - 1].second)); }
                    for (int rl : runs) { all.push_back((float)rl); }
                    all.erase(std::remove_if(all.begin(), all.end(), [&](float v) { return v < 2 * Ls; }), all.end());
                    if (all.size() >= 6) {
                        const float q = percentile(all, 0.1);
                        double sum = 0;
                        int cnt = 0;
                        for (float v : all) {
                            const double mlt = std::round(v / q);
                            if (mlt >= 1 && mlt <= 8 && fabs(v / q - mlt) < 0.25) { sum += v / mlt; cnt++; }
                        }
                        if (cnt >= 4 && sum > 0) { F.ookRate = fs / (sum / cnt); }
                    }
                }
                if (!runs.empty()) {
                    std::vector<float> rf(runs.begin(), runs.end());
                    F.ookRun = median(rf) * Bk / fs;  // in 1/B units
                }
                const bool twoLevel = F.ookContrast > 8 && F.ookEta > 0.75 && F.ookOnFrac > 0.03 && F.ookOnFrac < 0.97;
                F.ook = twoLevel && F.ookRuns >= 4 && F.ookRun < 300;
                F.bursty = twoLevel && !F.ook && F.ookRuns >= 1 && F.ookOnFrac < 0.9;
                if (on) { segs.push_back({ start, n }); }
                if (F.bursty && !gated) {
                    // only the bursts, trimmed by a few inverse bandwidths at each end
                    std::vector<cf> act;
                    const int trim = 4 * Ls;
                    for (auto& sg : segs) {
                        if (sg.second - sg.first < 40 * Ls) { continue; }
                        act.insert(act.end(), xin.begin() + sg.first + trim, xin.begin() + sg.second - trim);
                    }
                    if ((int)act.size() >= 2048) {
                        Result g = analyze(act, fs, bw, freq, featOut, true);
                        g.bursty = true;
                        return g;
                    }
                }
            }
        }

        const double rmin = std::max(20.0, B / 40), rmax = std::min(1.4 * B, 0.45 * fs);

        // ---- 4. cyclostationary lines
        {
            std::vector<float> e(n);
            for (int i = 0; i < n; i++) { e[i] = std::norm(xb[i]); }
            F.rEnv = featureRate(e, fs, rmin, rmax, F.sEnv);
        }
        const int NL = std::min(pow2ge(n), 262144);
        const double resL = fs / NL;
        double f2 = 0, f4 = 0, f8 = 0;  // centre-line positions in Hz
        std::vector<float> spec2;        // whitened spectrum of x^2 (MSK / GMSK test)
        {
            std::vector<cf> v(n);
            auto powerLine = [&](int M, float& strength, double& pos, double& pairHz, float& pairDb) {
                for (int i = 0; i < n; i++) {
                    const float a = std::abs(xb[i]);
                    v[i] = a > 1e-9f ? std::pow(xb[i] / a, (float)M) * a : cf(0, 0);
                }
                std::vector<float> s = whiten(powerSpectrum(v, NL));
                if (M == 2) { spec2 = s; }
                const int cc = NL / 2;
                const int span = std::min(NL / 2 - 4, (int)(1.3 * B / resL));
                const int cw = (int)(0.03 * B * M / resL) + 3;
                Peak pc = findPeak(s, cc - cw, cc + cw, 1.0f);
                strength = pc.db;
                pos = (pc.bin - cc) * resL;
                // two lines symmetric about a centre near 0: OQPSK / MSK (x^2),
                // pi/4-DQPSK (x^4); the weaker of the two counts
                // coarse on a max-pooled spectrum, then fine around the coarse hit
                const int g = std::max(1, span / 2048);
                std::vector<float> pool((2 * span) / g + 2, 0);
                for (int i = cc - span; i <= cc + span; i++) {
                    float& pv = pool[(i - (cc - span)) / g];
                    pv = std::max(pv, s[i]);
                }
                auto pAt = [&](int i) { return pool[std::clamp((i - (cc - span)) / g, 0, (int)pool.size() - 1)]; };
                float best = 0;
                int bd = 0, bc = cc;
                const int dmin = std::max(4, (int)(rmin / 2 / resL));
                for (int ctr = cc - cw; ctr <= cc + cw; ctr += g) {
                    for (int d = dmin; d < span - g; d += g) {
                        const float v2 = std::min(pAt(ctr - d), pAt(ctr + d));
                        if (v2 > best) { best = v2; bd = d; bc = ctr; }
                    }
                }
                if (g > 1 && bd > 0) {
                    const int c0 = bc, d0 = bd;
                    best = 0;
                    for (int ctr = c0 - 2 * g; ctr <= c0 + 2 * g; ctr++) {
                        for (int d = std::max(dmin, d0 - 2 * g); d <= std::min(span - 1, d0 + 2 * g); d++) {
                            const float v2 = std::min(s[ctr - d], s[ctr + d]);
                            if (v2 > best) { best = v2; bd = d; }
                        }
                    }
                }
                if (bd > 0) {
                    pairHz = 2 * bd * resL;
                    pairDb = 10.0f * log10f(best);
                }
            };
            double dummy;
            float dummyDb;
            powerLine(2, F.l2, f2, F.pair2, F.pair2Db);
            powerLine(4, F.l4, f4, F.pair4, F.pair4Db);
            powerLine(8, F.l8, f8, dummy, dummyDb);
        }
        const float LINE = 16.0f;

        // ---- 5. FM discriminator
        std::vector<float> fi(n, 0);
        for (int i = 1; i < n; i++) { fi[i] = std::arg(xb[i] * std::conj(xb[i - 1])) * (float)(fs / (2 * M_PI)); }
        fi[0] = fi[1];
        const int L = std::max(1, (int)lround(fs / (2.5 * B)));
        std::vector<float> fis(n, 0);
        {
            double acc = 0;
            for (int i = 0; i < n + L / 2; i++) {
                if (i < n) { acc += fi[i]; }
                if (i - L >= 0) { acc -= fi[i - L]; }
                const int o = i - L / 2;
                if (o >= 0 && o < n) { fis[o] = (float)(acc / L); }
            }
        }
        {
            std::vector<float> d(n, 0);
            for (int i = 1; i < n; i++) { d[i] = fabsf(fis[i] - fis[i - 1]); }
            F.rFsk = featureRate(d, fs, rmin, rmax, F.sFsk);
        }
        // spread of the frequency where the signal is strong
        std::vector<float> fiStrong;
        for (int i = 0; i < n; i += 2) { if (std::norm(xb[i]) > 0.3 * m2) { fiStrong.push_back(fis[i]); } }
        {
            const float a = percentile(fiStrong, 0.05), b = percentile(fiStrong, 0.95);
            F.fiSpread = (b - a) / (float)B;
        }

        // chirp: the frequency keeps moving one way through most of the band
        {
            const int W = std::max(8, (int)(fs / B * 4));
            int up = 0, down = 0;
            float prev = 0;
            bool have = false;
            for (int i = 0; i + W <= n; i += W) {
                double a = 0;
                for (int k = 0; k < W; k++) { a += fi[i + k]; }
                const float cur = (float)(a / W);
                if (have) {
                    const float d = cur - prev;
                    if (fabsf(d) < B * 0.3f) { if (d > 0) { up++; } else if (d < 0) { down++; } }
                }
                prev = cur;
                have = true;
            }
            F.sweep = (float)std::max(up, down) / std::max(1, up + down);
            const int HB = 32;
            std::vector<float> h(HB, 0);
            for (float v : fiStrong) {
                const int b = (int)((v + 0.6 * B) / (1.2 * B) * HB);
                if (b >= 0 && b < HB) { h[b] += 1; }
            }
            const float hm = *std::max_element(h.begin(), h.end());
            F.flat = hm / std::max(1e-9f, (float)fiStrong.size() / HB);
        }

        // AFSK (Bell 202): the discriminator carries 1200 / 2200 Hz tones
        if (fs >= 6000) {
            const int na = std::clamp(pow2le((int)(fs / 25)), 256, 8192);
            if (n >= 2 * na) {
                std::vector<cf> fc(n);
                for (int i = 0; i < n; i++) { fc[i] = cf(fi[i], 0); }
                std::vector<float> s = welch(fc, na);
                const double ra = fs / na;
                double t1 = 0, t2 = 0, all = 0;
                for (int i = na / 2; i < na; i++) {
                    const double f = (i - na / 2) * ra;
                    if (f < 300 || f > 3500) { continue; }
                    all += s[i];
                    if (fabs(f - 1200) < 120) { t1 += s[i]; }
                    if (fabs(f - 2200) < 120) { t2 += s[i]; }
                }
                // both tones, each with a fair share
                F.afsk = (float)(all > 0 && std::min(t1, t2) > 0.12 * all ? (t1 + t2) / all : 0);
            }
        }

        // ---- 6. linear modulation: symbols
        auto rrc = [&](double rate, double alpha) {
            return [rate, alpha](double f) {
                const double a = fabs(f) / rate;
                if (a <= (1 - alpha) / 2) { return 1.0; }
                if (a >= (1 + alpha) / 2) { return 0.0; }
                return sqrt(0.5 * (1 + cos(M_PI / alpha * (a - (1 - alpha) / 2))));
            };
        };
        // fine carrier from the lowest power with a centre line
        double fc = 0;
        int fcM = 0;
        if (F.l2 > LINE) { fc = f2 / 2; fcM = 2; }
        else if (F.l4 > LINE) { fc = f4 / 4; fcM = 4; }
        else if (F.l8 > LINE) { fc = f8 / 8; fcM = 8; }

        // rate candidates: the |x|^2 line, half the x^2 line pair (BPSK: lines at
        // +-Rs), the x^4 pair (pi/4-DQPSK: lines Rs apart); the one giving the
        // cleanest symbols wins
        std::vector<cf> symLin;
        {
            std::vector<std::pair<double, float>> cand;  // rate, line strength
            if (F.rEnv > 0 && F.sEnv > 10) { cand.push_back({ F.rEnv, F.sEnv }); }
            if (F.l2 > LINE && F.pair2Db > LINE && F.pair2 / 2 >= rmin) { cand.push_back({ F.pair2 / 2, F.pair2Db }); }
            if (F.pair4Db > LINE && F.pair4 >= rmin) { cand.push_back({ F.pair4, F.pair4Db }); }
            float bestQ = -1;
            for (auto& cr : cand) {
                bool dup = false;
                for (auto& o : cand) { if (&o < &cr && fabs(o.first - cr.first) < 0.01 * cr.first) { dup = true; } }
                if (dup) { continue; }
                double rate = cr.first;
                std::vector<cf> y = filtered(rrc(rate, 0.35));
                if (fcM) {
                    const double om = -2 * M_PI * fc / fs;
                    for (int i = 0; i < n; i++) { y[i] *= std::polar(1.0f, (float)fmod(om * i, 2 * M_PI)); }
                }
                std::vector<float> g(n);
                for (int i = 0; i < n; i++) { g[i] = std::norm(y[i]); }
                double ph;
                float mag;
                omTiming(g, fs, rate, ph, mag);
                std::vector<cf> sym = sampleAt(y, fs, rate, ph);
                normalise(sym);
                if (sym.size() < 32) { continue; }
                const float d2 = std::abs(diffMoment(sym, 2));
                const cf d4 = diffMoment(sym, 4);
                const float d8 = std::abs(diffMoment(sym, 8));
                // coherent 4th power with the residual carrier searched (+-0.1 cycles/symbol)
                auto coh = [&](int M) {
                    const int NS = pow2ge((int)sym.size() * 4);
                    Fft f(NS);
                    cf* b = f.data();
                    double m = 0;
                    for (int k = 0; k < NS; k++) {
                        if (k < (int)sym.size()) {
                            b[k] = std::pow(sym[k], (float)M);
                            m += pow(std::abs(sym[k]), M);
                        }
                        else { b[k] = 0; }
                    }
                    f.run();
                    float best = 0;
                    const int w = NS / 10;
                    for (int k = -w; k <= w; k++) { best = std::max(best, std::abs(b[(k + NS) % NS])); }
                    return (float)(best / std::max(m, 1e-12));
                };
                const float rho4 = coh(4);
                const float q = std::max({ d2, fabsf(d4.real()), d8 * 1.5f, rho4 * 0.6f });
                if (q > bestQ) {
                    bestQ = q;
                    symLin = sym;
                    F.rateLin = rate;
                    F.omMag = mag;
                    F.d2 = d2;
                    F.d4 = std::abs(d4);
                    F.d4re = d4.real();
                    F.d8 = d8;
                    F.rho4 = rho4;
                    F.sLin = cr.second;
                }
            }
        }

        // OQPSK: I and Q half a symbol apart. Needs the x^4 centre line (carrier)
        std::vector<cf> symOq;
        if (F.l4 > LINE) {
            // carrier phase from the x^4 line; then the rate from the line of Re(x^2)
            const double fcar = f4 / 4;
            std::complex<double> c4 = 0;
            for (int i = 0; i < n; i++) {
                const float a = std::abs(xb[i]);
                if (a < 1e-9f) { continue; }
                c4 += std::complex<double>(std::pow(xb[i] / a, 4.0f) * a) * std::polar(1.0, -2 * M_PI * 4 * fcar * i / fs);
            }
            const double ph0 = (std::arg(c4) - M_PI) / 4;
            auto derot = [&](std::vector<cf>& y) {
                for (int i = 0; i < n; i++) { y[i] *= std::polar(1.0f, (float)(-fmod(2 * M_PI * fcar * i / fs, 2 * M_PI) - ph0)); }
            };
            std::vector<cf> xd = xb;
            derot(xd);
            std::vector<float> g(n);
            for (int i = 0; i < n; i++) { g[i] = xd[i].real() * xd[i].real() - xd[i].imag() * xd[i].imag(); }
            float s;
            double rate = featureRate(g, fs, rmin, rmax, s);
            if (rate > 0 && s > 12) {
                std::vector<cf> y = filtered(rrc(rate, 0.5));
                derot(y);
                for (int i = 0; i < n; i++) { g[i] = y[i].real() * y[i].real() - y[i].imag() * y[i].imag(); }
                double ph;
                float mag;
                omTiming(g, fs, rate, ph, mag);
                F.rateOq = rate;
                std::vector<cf> a = sampleAt(y, fs, rate, ph), b = sampleAt(y, fs, rate, ph, 0.5);
                const size_t m = std::min(a.size(), b.size());
                for (size_t k = 0; k < m; k++) { symOq.push_back(cf(a[k].real(), b[k].imag())); }
                normalise(symOq);
                // the same symbols taken together (as plain QPSK would be)
                std::vector<cf> al;
                for (size_t k = 0; k < m; k++) { al.push_back(a[k]); }
                normalise(al);
                F.d4oq = diffMoment(symOq, 4).real();
                F.d4al = diffMoment(al, 4).real();
            }
        }

        // ---- 7. FSK levels at the symbol centres
        // Rate hypotheses: the discriminator's strongest transition lines, the x^2
        // line pair (GMSK) and the known rates in range. For each, the RRC-filtered
        // discriminator is sampled at the symbol centres; the right rate gives the
        // tightest levels (sub-multiples are tight as well: the highest tight one wins).
        std::vector<float> lev;
        double fskCentre = 0, fskRate = 0;
        {
            std::vector<double> cand;
            {
                const int N = std::min(pow2ge(n), 262144);
                std::vector<float> d(n, 0);
                for (int i = 1; i < n; i++) { d[i] = fabsf(fis[i] - fis[i - 1]); }
                std::vector<float> s = whiten(realSpectrum(d, N));
                const double rs = fs / N;
                const int lo = std::max(4, (int)(rmin / rs)), hi = std::min((int)s.size() - 2, (int)(rmax / rs));
                for (int k = 0; k < 3 && hi > lo; k++) {
                    Peak p = findPeak(s, lo, hi, 1.0f);
                    if (p.bin < 0 || p.db < 8) { break; }
                    if (k == 0) { F.rTrans = p.bin * rs; F.sTrans = p.db; }
                    cand.push_back(p.bin * rs);
                    for (int i = std::max(lo, (int)p.bin - 6); i <= std::min(hi, (int)p.bin + 6); i++) { s[i] = 0; }
                }
            }
            if (F.pair2Db > LINE) { cand.push_back(F.pair2); }
            for (double kr : system_table::knownRates()) { if (kr >= rmin && kr <= rmax && kr >= B / 12) { cand.push_back(kr); } }
            std::vector<float> d(n, 0);
            for (int i = 1; i < n; i++) { d[i] = fabsf(fis[i] - fis[i - 1]); }
            std::vector<cf> Fi(N2);
            {
                Fft fw(N2);
                cf* a = fw.data();
                for (int i = 0; i < N2; i++) { a[i] = i < n ? cf(fi[i], 0) : cf(0, 0); }
                fw.run();
                std::copy(a, a + N2, Fi.begin());
            }
            struct Hyp { double rate; float tight, tightHalf; std::vector<float> lev; };
            std::vector<Hyp> hyps;
            Fft iv(N2, true);
            std::vector<float> fr(n), g(n);
            for (double rate0 : cand) {
                if (fs / rate0 < 1.5) { continue; }
                cf* b = iv.data();
                auto H = rrc(rate0, 0.3);
                for (int k = 0; k < N2; k++) { b[k] = Fi[k] * (float)H(binHz(k)); }
                iv.run();
                double mu = 0;
                for (int i = 0; i < n; i++) { fr[i] = b[i].real() / (float)N2; mu += fr[i]; }
                mu /= n;
                // the eye is open widest at the symbol centres: Oerder-Meyr on the square
                for (int i = 0; i < n; i++) { g[i] = (float)((fr[i] - mu) * (fr[i] - mu)); }
                double rate = rate0, ph;
                float mag;
                omTiming(g, fs, rate, ph, mag);
                if (fabs(rate - rate0) > 0.01 * rate0) { rate = rate0; }
                const double sps = fs / rate;
                double t0 = fmod(-ph / (2 * M_PI) * sps, sps);
                if (t0 < 0) { t0 += sps; }
                Hyp h{ rate, 1, 1, {} };
                std::vector<float> half;
                for (double t = t0 + 2 * sps; t < n - 2 * sps; t += sps) {
                    const int ci = (int)lround(t);
                    if (std::norm(xb[ci]) < 0.15 * m2) { continue; }
                    h.lev.push_back(fr[ci]);
                    half.push_back(fr[std::min(n - 1, (int)lround(t + sps / 2))]);
                }
                if (h.lev.size() < 24) { continue; }
                auto tightness = [&](const std::vector<float>& v, bool twoOnly) {
                    double mean = 0, var = 0;
                    for (float x : v) { mean += x; }
                    mean /= v.size();
                    for (float x : v) { var += (x - mean) * (x - mean); }
                    var /= v.size();
                    std::vector<double> c;
                    std::vector<int> cn;
                    const float w2 = (float)(kmeans1d(v, 2, c, cn) / std::max(var, 1e-12));
                    const float w4 = (float)(kmeans1d(v, 4, c, cn) / std::max(var, 1e-12));
                    // 4 levels only count when clearly better than 2
                    return twoOnly ? w2 : std::min(w2, w4 < 0.35f * w2 ? w4 * 2.0f : 1.0f);
                };
                h.tight = tightness(h.lev, false);
                h.tightHalf = tightness(half, true);
                hyps.push_back(h);
            }
            // MSK / GMSK: x^2 carries tones at 2*offset +-R/2 (R = bit rate); a
            // candidate rate counts by the weaker of the two lines (in dB over the
            // local background), searched over a small range of carrier offsets
            if (!spec2.empty()) {
                const int cc = NL / 2;
                const int cw = (int)(0.06 * B / resL) + 3;
                for (double rate0 : cand) {
                    const int h = (int)lround(rate0 / 2 / resL);
                    if (h < 4 || cc + cw + h + 2 >= NL || cc - cw - h - 2 < 0) { continue; }
                    float best = 0;
                    for (int c0 = cc - cw; c0 <= cc + cw; c0++) {
                        float a1 = 0, a2 = 0;
                        for (int k = -1; k <= 1; k++) { a1 = std::max(a1, spec2[c0 - h + k]); a2 = std::max(a2, spec2[c0 + h + k]); }
                        best = std::max(best, std::min(a1, a2));
                    }
                    const float db = 10 * log10f(std::max(best, 1e-6f));
                    if (db > F.msk) { F.msk = db; F.mskRate = rate0; }
                }
            }
            if (!hyps.empty()) {
                // tight at the centres and open between them (an eye); too high a
                // rate is tight in between as well, sub-multiples are lower
                float best = 1;
                for (auto& h : hyps) { best = std::min(best, h.tight); }
                // the widest eye (tight centres, spread in between); a rate three
                // times too high or too low opens a smaller or equal one: equal ones
                // go to the higher rate
                auto eye = [](const Hyp& h) { return h.tightHalf / std::max(h.tight, 1e-3f); };
                float bestEye = 0;
                for (auto& h : hyps) { if (h.tight <= std::max(best * 2.0f, best + 0.05f)) { bestEye = std::max(bestEye, eye(h)); } }
                const Hyp* pick = nullptr;
                for (auto& h : hyps) {
                    if (h.tight > std::max(best * 2.0f, best + 0.05f)) { continue; }
                    if (!pick || eye(h) > eye(*pick)) { pick = &h; }
                }
                // a clear transition line in the discriminator decides among similar eyes
                if (pick && F.sTrans > 14) {
                    for (auto& h : hyps) {
                        if (fabs(h.rate - F.rTrans) < 0.01 * F.rTrans && eye(h) >= 0.7f * eye(*pick) && h.tight <= std::max(best * 2.0f, best + 0.05f)) { pick = &h; }
                    }
                }
                if (pick && !(F.sTrans > 14 && fabs(pick->rate - F.rTrans) < 0.01 * F.rTrans)) {
                    // a third of the rate (rectangular NRZ) looks the same: the higher one
                    const Hyp* p0 = pick;
                    for (auto& h : hyps) {
                        if (eye(h) >= 0.8f * eye(*p0) && h.tight <= p0->tight * 1.15f + 0.005f && h.rate > pick->rate * 1.03) { pick = &h; }
                    }
                }
                if (!pick) {
                    for (auto& h : hyps) { if (!pick || h.tight < pick->tight) { pick = &h; } }
                }
                fskRate = pick->rate;
                lev = pick->lev;
                // a rate k times too high (rectangular NRZ keeps its eye there):
                // the decisions then only change at every k-th position
                for (int k : { 2, 3 }) {
                    const float thr = median(lev);
                    std::vector<int> at(k, 0);
                    int changes = 0;
                    for (size_t i = 1; i < lev.size(); i++) {
                        if ((lev[i] > thr) != (lev[i - 1] > thr)) { at[i % k]++; changes++; }
                    }
                    if (changes >= 20 && *std::max_element(at.begin(), at.end()) > 0.93 * changes) {
                        const int j = (int)(std::max_element(at.begin(), at.end()) - at.begin());
                        std::vector<float> l2;
                        for (size_t i = 0; i < lev.size(); i++) { if ((int)(i % k) == (j + k / 2) % k) { l2.push_back(lev[i]); } }
                        lev = l2;
                        fskRate /= k;
                        break;
                    }
                }
                F.rFsk = fskRate;
                F.sFsk = 10 * log10f(pick->tightHalf / std::max(pick->tight, 1e-3f));  // eye contrast in dB
            }
        }
        if (lev.size() >= 16) {
            const double rate = fskRate;
            double mean = 0, var = 0;
            for (float v : lev) { mean += v; }
            mean /= lev.size();
            for (float v : lev) { var += (v - mean) * (v - mean); }
            var /= lev.size();
            std::vector<double> c2, c4;
            std::vector<int> n2, n4;
            F.w2 = (float)(kmeans1d(lev, 2, c2, n2) / std::max(var, 1e-12));
            F.w4 = (float)(kmeans1d(lev, 4, c4, n4) / std::max(var, 1e-12));
            const double outer = (c4[3] - c4[0]) / 2, inner = (c4[2] - c4[1]) / 2;
            F.innerRatio = (float)(outer > 0 ? inner / outer : 0);
            F.minPop = (float)*std::min_element(n4.begin(), n4.end()) / lev.size();
            const bool four = F.w4 < 0.07f && F.w4 < 0.35f * F.w2 && F.innerRatio > 0.2f && F.innerRatio < 0.5f && F.minPop > 0.1f &&
                              2 * outer / rate > 0.6;
            F.fskK = four ? 4 : 2;
            if (four) {
                F.fskDev = outer;
                fskCentre = (c4[3] + c4[0]) / 2;
                for (double v : c4) { r.fskLevels.push_back((float)(v - fskCentre)); }
            }
            else {
                // outer levels (long runs reach the full deviation with Gaussian shaping)
                const double pl = percentile(lev, 0.03), ph_ = percentile(lev, 0.97);
                F.fskDev = (ph_ - pl) / 2;
                fskCentre = (c2[1] + c2[0]) / 2;
                for (double v : c2) { r.fskLevels.push_back((float)(v - fskCentre)); }
            }
            F.h = (float)(2 * F.fskDev / rate);
        }
        else { lev.clear(); }

        // ---- 8. OFDM: correlation of the cyclic prefix
        double cpLag = 0;
        {
            const int NA = std::min(pow2ge(2 * n), 1 << 20);
            Fft fw(NA), bw_(NA, true);
            cf* a = fw.data();
            for (int i = 0; i < NA; i++) { a[i] = i < n ? xb[i] : cf(0, 0); }
            fw.run();
            cf* b = bw_.data();
            for (int i = 0; i < NA; i++) { b[i] = cf(std::norm(a[i]), 0); }
            bw_.run();
            const float r0 = std::abs(b[0]);
            const int tmin = std::max(8, (int)(8 * fs / B)), tmax = n / 3;
            if (tmax > tmin + 8 && r0 > 0) {
                std::vector<float> mags;
                int best = -1;
                float bv = 0;
                for (int t = tmin; t < tmax; t++) {
                    const float m = std::abs(b[t]) / r0 * n / (n - t);
                    mags.push_back(m);
                    if (m > bv) { bv = m; best = t; }
                }
                F.cpCorr = bv;
                F.cpRel = bv / std::max(1e-6f, median(mags));
                cpLag = best;
            }
        }

        // ---- 9. decide
        const bool ce = F.kSig < 1.15;
        struct Cand { std::string mod; float score; };
        std::vector<Cand> cands;
        auto add = [&](const char* m, float s) { if (s > 0.02f) { cands.push_back({ m, std::min(1.0f, s) }); } };

        // linear: rate line + the differential moments
        const float linRate = ramp(F.sLin, 10, 18) * ramp(F.omMag, 0.02, 0.08);
        const float notCe = ramp(F.kSig, 1.08, 1.25);
        if (symLin.size() >= 32) {
            // QPSK / 16QAM grids need the phase: from the 4th power, per block of 64
            // symbols (the carrier may still drift slowly)
            std::vector<cf> q = symLin;
            for (size_t b0 = 0; b0 < q.size(); b0 += 64) {
                std::complex<double> c = 0;
                const size_t e = std::min(q.size(), b0 + 64);
                for (size_t k = b0; k < e; k++) { c += std::pow(std::complex<double>(q[k]), 4); }
                const float rot = (float)((std::arg(c) - M_PI) / 4);
                for (size_t k = b0; k < e; k++) { q[k] *= std::polar(1.0f, -rot); }
            }
            F.evmBpsk = ddEvm(symLin, pskPoints(2, 0));
            F.evmQpsk = ddEvm(q, pskPoints(4, M_PI / 4));
            F.evm8 = ddEvm(symLin, pskPoints(8, 0));
            F.evmQam = ddEvm(q, qam16Points());
        }
        if (symLin.size() >= 32) {
            // symbol kurtosis with the noise share removed: PSK 1, 16QAM 1.32
            double a2 = 0, a4 = 0;
            for (auto& v : symLin) { a2 += std::norm(v); a4 += std::norm(v) * std::norm(v); }
            a2 /= symLin.size();
            a4 /= symLin.size();
            const double g = std::max(0.3, F.snrBand * B / std::max(F.rateLin, 1.0));
            const double S = a2 * g / (1 + g), Nn = a2 - S;
            F.kSym = (float)((a4 - 4 * S * Nn - 2 * Nn * Nn) / (S * S));
        }
        {
            const float lin = linRate * notCe;
            const float sq = sqrtf((float)symLin.size());
            const float notB = 1 - ramp(F.d2, 0.15, 0.45);
            add("BPSK", lin * ramp(F.d2, 0.15, 0.45));
            // QPSK: +D4 and a coherent 4th power; 16QAM: the 4th power line with a
            // weak D4 (about 0.13 for 16QAM) and its grid fitting better
            const float qamPref = (F.evmQpsk > 0 ? ramp(F.evmQam / F.evmQpsk, 0.95, 0.75) : 0) * ramp(F.kSym, 1.2, 1.28);
            add("QPSK", lin * ramp(F.d4re, 0.1, 0.35) * notB * (1 - qamPref));
            add("16QAM", lin * ramp(F.rho4, 0.2, 0.32) * notB * qamPref * ramp(F.kSig, 1.25, 1.4) * (1 - ramp(F.d4re, 0.35, 0.6)));
            add("pi/4-DQPSK", lin * ramp(-F.d4re, 0.1, 0.35) * notB);
            add("8PSK", lin * ramp(F.d8 * sq, 2.5, 4.5) * ramp(F.l8, LINE - 2, LINE + 4) * (1 - ramp(F.d4 * sq, 3, 6)) * (1 - ramp(F.rho4, 0.25, 0.4)) * notB);
        }
        // OQPSK: staggered sampling much cleaner than taking I and Q together
        if (!symOq.empty()) {
            const float s = ramp(F.d4oq, 0.15, 0.4) * ramp(F.d4oq - std::max(0.0f, F.d4al), 0.05, 0.25) * ramp(F.kSig, 1.04, 1.15);
            add("OQPSK", s);
        }
        // FSK family: a rate, tight levels, constant envelope
        if (!lev.empty() && F.fskK) {
            const bool msk = F.pair2Db > LINE && fabs(F.pair2 - fskRate) < 0.03 * fskRate;
            // Gaussian ISI (GMSK) leaves looser 2-level clusters than NRZ 2FSK
            const bool gaussLike = F.h > 0.3f && F.h < 0.7f;
            const float line = F.fskK == 4 ? 1.0f : std::max(gaussLike ? ramp(F.w2, 0.33, 0.22) : ramp(F.w2, 0.3, 0.15), msk ? 0.8f : 0.0f);
            const float fsk = line * (1 - notCe) * (F.afsk > 0.55f ? 0.2f : 1.0f) * std::max(ramp(F.sFsk, 2, 4), msk ? 0.8f : 0.0f);
            if (F.fskK == 4) { add("4FSK", fsk * ramp(F.w4, 0.07, 0.04)); }
            else {
                const float clean = gaussLike ? ramp(F.w2, 0.4, 0.26) : ramp(F.w2, 0.4, 0.2);
                const float hh = F.h;
                add("GFSK", fsk * clean * ramp(hh, 0.15, 0.2) * ramp(hh, 0.4, 0.34));
                add("GMSK", fsk * std::max(clean, msk ? 0.8f : 0.0f) * ramp(hh, 0.34, 0.4) * ramp(hh, 0.72, 0.62));
                add("2FSK", fsk * clean * ramp(hh, 0.62, 0.72));
            }
        }
        add("OOK/ASK", F.ook ? 0.9f : 0.0f);
        add("AFSK", (1 - notCe) * ramp(F.afsk, 0.5, 0.7));
        add("Chirp", (1 - notCe) * ramp(F.sweep, 0.75, 0.85) * ramp(F.flat, 3.0, 2.0) * (B > 50e3 ? 1.0f : 0.0f));
        // OFDM: Gaussian-like envelope, a cyclic-prefix lag, no symbol-rate line
        add("OFDM", ramp(F.kSig, 1.5, 1.8) * ramp(F.cpCorr, 0.04, 0.1) * ramp(F.cpRel, 6, 12) * (1 - linRate));
        // analog fallback
        add("AM (analog)", ramp(F.carrierDb, 12, 20) * notCe * 0.6f);
        add("FM (analog)", (1 - notCe) * ramp(F.fiSpread, 0.05, 0.15) * 0.5f * (1 - 0.7f * ramp(F.sFsk, 3.5, 6)));

        std::stable_sort(cands.begin(), cands.end(), [](const Cand& a, const Cand& b) { return a.score > b.score; });
        if (!cands.empty() && cands[0].score >= 0.35f) {
            r.modulation = cands[0].mod;
            const float s2 = cands.size() > 1 ? cands[1].score : 0;
            r.confidence = cands[0].score * (1 - 0.6f * s2 / cands[0].score);
            if (cands.size() > 1) {
                r.runnerUp = cands[1].mod;
                r.runnerUpConf = s2 * (1 - 0.6f * cands[0].score / std::max(1e-3f, cands[0].score + s2));
            }
        }
        else if (!cands.empty()) {
            r.runnerUp = cands[0].mod;
            r.runnerUpConf = cands[0].score;
        }

        // ---- 10. rate, carrier, constellation for the winner
        const std::string& m = r.modulation;
        r.carrierOffset = f0;
        r.snrDb = (float)(10 * log10(F.snrBand));
        auto finishLinear = [&](std::vector<cf> s, int M, bool pi4, const std::vector<cf>& pts) {
            // carrier: per-symbol rotation from the differential moment, then the phase
            cf d = diffMoment(s, M);
            if (pi4) { d = -d; }
            const double w = std::arg(d) / M;
            for (size_t k = 0; k < s.size(); k++) { s[k] *= std::polar(1.0f, (float)(-w * k)); }
            std::complex<double> a = 0;
            for (size_t k = 0; k < s.size(); k++) {
                cf v = pi4 ? s[k] * std::polar(1.0f, (float)(-M_PI / 4 * k)) : s[k];
                a += std::pow(std::complex<double>(v), M == 8 && !pi4 ? 8 : (M == 2 ? 2 : 4));
            }
            const int Mp = M == 8 && !pi4 ? 8 : (M == 2 ? 2 : 4);
            const double target = (Mp == 4) ? M_PI : 0;
            const double rot = (std::arg(a) - target) / Mp;
            for (auto& v : s) { v *= std::polar(1.0f, (float)-rot); }
            r.carrierOffset = f0 + fc + w * r.symbolRate / (2 * M_PI);
            const float evm = ddEvm(s, pts);
            r.evmPct = 100 * evm;
            r.snrDb = (float)(-20 * log10(std::max(evm, 1e-3f)));
            const size_t step = std::max<size_t>(1, s.size() / 1024);
            for (size_t k = 0; k < s.size() && r.constellation.size() < 1024; k += step) { r.constellation.push_back(s[k]); }
        };
        if (m == "BPSK" || m == "QPSK" || m == "16QAM" || m == "8PSK" || m == "pi/4-DQPSK") {
            r.symbolRate = F.rateLin;
            if (m == "BPSK") { finishLinear(symLin, 2, false, pskPoints(2, 0)); }
            else if (m == "QPSK") { finishLinear(symLin, 4, false, pskPoints(4, M_PI / 4)); }
            else if (m == "16QAM") { finishLinear(symLin, 4, false, qam16Points()); }
            else if (m == "8PSK") { finishLinear(symLin, 8, false, pskPoints(8, 0)); }
            else { finishLinear(symLin, 4, true, pskPoints(8, 0)); }
        }
        else if (m == "OQPSK") {
            r.symbolRate = F.rateOq;
            finishLinear(symOq, 4, false, pskPoints(4, M_PI / 4));
            r.carrierOffset = f0 + f4 / 4;
        }
        else if (m == "2FSK" || m == "4FSK" || m == "GFSK" || m == "GMSK") {
            if (!lev.empty()) {
                r.symbolRate = fskRate;
                r.deviation = F.fskDev;
                r.carrierOffset = f0 + fskCentre;
            }
            else {
                r.symbolRate = F.pair2;  // GMSK from the x^2 line pair
                r.carrierOffset = f0 + f2 / 2;
            }
        }
        else if (m == "OOK/ASK") {
            r.symbolRate = F.ookRate;
        }
        else if (m == "AFSK") {
            r.symbolRate = 1200;
        }
        else if (m == "OFDM" && cpLag > 0) {
            r.ofdmSpacing = fs / cpLag;
            // symbol period: line of the prefix correlation along the signal
            const int lag = (int)cpLag;
            std::vector<float> p(n - lag);
            std::complex<double> ref = 0;
            for (int i = 0; i + lag < n; i++) { ref += std::complex<double>(xb[i] * std::conj(xb[i + lag])); }
            const double ra = std::arg(ref);
            for (int i = 0; i + lag < n; i++) { p[i] = (xb[i] * std::conj(xb[i + lag]) * std::polar(1.0f, (float)-ra)).real(); }
            float s;
            const double sr = featureRate(p, fs, fs / (2.0 * lag), fs / (1.02 * lag), s);
            if (sr > 0 && s > 10) { r.ofdmGuard = 1.0 / sr - cpLag / fs; }
        }
        r.rateMeasured = r.symbolRate;
        if (r.symbolRate > 0) { r.symbolRate = system_table::snapRate(r.symbolRate); }

        // the FM discriminator histogram (symbol centres for FSK, else all strong samples)
        {
            const std::vector<float>& src = !lev.empty() && m.find("FSK") != std::string::npos ? lev : fiStrong;
            if (!src.empty()) {
                const double ctr = m.find("FSK") != std::string::npos || m == "GMSK" ? fskCentre : 0;
                const double span = std::max(1.0, 1.3 * std::max(fabs(percentile(src, 0.02) - ctr), fabs(percentile(src, 0.98) - ctr)));
                const int HB = 64;
                r.fskHist.assign(HB, 0);
                for (float v : src) {
                    const int b = (int)((v - ctr + span) / (2 * span) * HB);
                    if (b >= 0 && b < HB) { r.fskHist[b] += 1; }
                }
                const float mx = *std::max_element(r.fskHist.begin(), r.fskHist.end());
                if (mx > 0) { for (auto& v : r.fskHist) { v /= mx; } }
                r.fskSpan = span;
            }
        }

        r.digital = !m.empty() && m.find("analog") == std::string::npos;
        if (!m.empty()) {
            const double key = m == "OFDM" ? r.ofdmSpacing : r.symbolRate;
            std::vector<std::string> sys = system_table::match(m, key, B, freq);
            for (size_t i = 0; i < sys.size(); i++) { r.systems += (i ? ", " : "") + sys[i]; }
        }

        // ---- 11. the evidence, in words (English / German)
        if (!m.empty()) {
            char e[400], g[400];
            const double rs = r.symbolRate;
            if (m == "pi/4-DQPSK") {
                snprintf(e, sizeof(e), "Symbol-rate line at %.0f Bd; consecutive symbols turn by +-45/+-135 deg (D4 %.2f): pi/4-DQPSK.", rs, F.d4re);
                snprintf(g, sizeof(g), "Symbolratenlinie bei %.0f Baud; aufeinanderfolgende Symbole drehen um +-45/+-135 Grad (D4 %.2f): pi/4-DQPSK.", rs, F.d4re);
            }
            else if (m == "QPSK" || m == "16QAM") {
                snprintf(e, sizeof(e), "Symbol-rate line at %.0f Bd; symbols turn by multiples of 90 deg (D4 %.2f); %s (EVM QPSK %.0f %% vs 16QAM %.0f %%).", rs, F.d4re, m.c_str(), 100 * F.evmQpsk, 100 * F.evmQam);
                snprintf(g, sizeof(g), "Symbolratenlinie bei %.0f Baud; Symbole drehen um Vielfache von 90 Grad (D4 %.2f); %s (EVM QPSK %.0f %% gegen 16QAM %.0f %%).", rs, F.d4re, m.c_str(), 100 * F.evmQpsk, 100 * F.evmQam);
            }
            else if (m == "BPSK") {
                snprintf(e, sizeof(e), "Symbol-rate line at %.0f Bd; symbols differ by 0 or 180 deg (D2 %.2f): BPSK.", rs, F.d2);
                snprintf(g, sizeof(g), "Symbolratenlinie bei %.0f Baud; Symbole unterscheiden sich um 0 oder 180 Grad (D2 %.2f): BPSK.", rs, F.d2);
            }
            else if (m == "8PSK") {
                snprintf(e, sizeof(e), "Symbol-rate line at %.0f Bd; phase steps of 45 deg only (D8 %.2f, D4 %.2f): 8PSK.", rs, F.d8, F.d4);
                snprintf(g, sizeof(g), "Symbolratenlinie bei %.0f Baud; nur Phasenschritte von 45 Grad (D8 %.2f, D4 %.2f): 8PSK.", rs, F.d8, F.d4);
            }
            else if (m == "OQPSK") {
                snprintf(e, sizeof(e), "x4 line, and QPSK appears only when Q is sampled half a symbol after I (%.2f vs %.2f): OQPSK, %.0f Bd.", F.d4oq, F.d4al, rs);
                snprintf(g, sizeof(g), "x4-Linie, und QPSK erscheint nur, wenn Q eine halbe Symboldauer nach I abgetastet wird (%.2f gegen %.2f): OQPSK, %.0f Baud.", F.d4oq, F.d4al, rs);
            }
            else if (m == "GMSK" || m == "GFSK" || m == "2FSK" || m == "4FSK") {
                snprintf(e, sizeof(e), "Constant envelope, %d frequency levels (outer +-%.1f kHz), %.0f Bd, modulation index %.2f: %s.", F.fskK ? F.fskK : 2, r.deviation / 1000, rs, F.h, m.c_str());
                snprintf(g, sizeof(g), "Konstante Hüllkurve, %d Frequenzstufen (außen +-%.1f kHz), %.0f Baud, Modulationsindex %.2f: %s.", F.fskK ? F.fskK : 2, r.deviation / 1000, rs, F.h, m.c_str());
            }
            else if (m == "OFDM") {
                snprintf(e, sizeof(e), "Noise-like envelope, flat spectrum, the signal repeats itself after %.0f us (cyclic prefix): OFDM, subcarriers %.0f Hz apart.", cpLag / fs * 1e6, r.ofdmSpacing);
                snprintf(g, sizeof(g), "Rauschartige Hüllkurve, flaches Spektrum, das Signal wiederholt sich nach %.0f us (zyklisches Präfix): OFDM, Unterträger im Abstand von %.0f Hz.", cpLag / fs * 1e6, r.ofdmSpacing);
            }
            else if (m == "Chirp") {
                snprintf(e, sizeof(e), "The frequency sweeps through the whole band again and again: chirp spread spectrum.");
                snprintf(g, sizeof(g), "Die Frequenz läuft immer wieder durch das ganze Band: Chirp-Spreizspektrum.");
            }
            else if (m == "OOK/ASK") {
                snprintf(e, sizeof(e), "The carrier is switched on and off (%.0f dB steps): OOK/ASK.", 10 * log10(F.ookContrast));
                snprintf(g, sizeof(g), "Der Träger wird ein- und ausgeschaltet (%.0f dB Stufen): OOK/ASK.", 10 * log10(F.ookContrast));
            }
            else if (m == "AFSK") {
                snprintf(e, sizeof(e), "FM carrying 1200 / 2200 Hz tones: AFSK 1200 Bd (Bell 202).");
                snprintf(g, sizeof(g), "FM mit 1200/2200-Hz-Tönen: AFSK 1200 Baud (Bell 202).");
            }
            else if (m == "AM (analog)") {
                snprintf(e, sizeof(e), "Carrier %.0f dB over the sidebands, varying envelope, no symbol structure: analog AM.", F.carrierDb);
                snprintf(g, sizeof(g), "Träger %.0f dB über den Seitenbändern, schwankende Hüllkurve, keine Symbolstruktur: analoges AM.", F.carrierDb);
            }
            else {
                snprintf(e, sizeof(e), "Constant envelope, the frequency moves continuously, no symbol structure: analog FM.");
                snprintf(g, sizeof(g), "Konstante Hüllkurve, die Frequenz bewegt sich stetig, keine Symbolstruktur: analoges FM.");
            }
            r.whyEn = e;
            r.whyDe = g;
            if (!r.systems.empty()) {
                const std::string first = r.systems.substr(0, r.systems.find(", "));
                const bool more = r.systems.find(", ") != std::string::npos;
                r.whyEn += " That fits " + first + (more ? " (or another listed system)." : ".");
                r.whyDe += " Das passt zu " + first + (more ? " (oder einem anderen genannten System)." : ".");
            }
        }
        else {
            r.whyEn = "No clear modulation pattern: unknown.";
            r.whyDe = "Kein klares Modulationsmuster: unbekannt.";
        }

        char d[520];
        snprintf(d, sizeof(d),
                 "B %.1f kHz snr %.0f dB | env k %.2f (sig %.2f) | rate env %.0f (%.0f dB) fsk %.0f (%.0f dB) | x2 %.0f x4 %.0f x8 %.0f dB, pairs %.0f/%.0f Hz | "
                 "D2 %.2f D4 %.2f D8 %.2f oq %.2f/%.2f | FSK %d lev w2 %.2f w4 %.2f in %.2f pop %.2f h %.2f | msk %.2f@%.0f ksym %.2f rho4 %.2f evm %.2f/%.2f | ook %.1f/%.2f cp %.2f",
                 B / 1000, 10 * log10(F.snrBand), F.kRaw, F.kSig, F.rEnv, F.sEnv, F.rFsk, F.sFsk, F.l2, F.l4, F.l8, F.pair2, F.pair4,
                 F.d2, F.d4re, F.d8, F.d4oq, F.d4al, F.fskK, F.w2, F.w4, F.innerRatio, F.minPop, F.h, F.msk, F.mskRate, F.kSym, F.rho4, F.evmQpsk, F.evmQam, F.ookContrast, F.ookEta, F.cpCorr);
        r.details = d;
        if (featOut) { *featOut = F; }
        return r;
    }
}
