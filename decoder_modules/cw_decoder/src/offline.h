#pragma once
// Offline Morse code (CW) decoder for Signal Analysis. Standard library only, thread-safe (no shared state).
// Uses the same DSP as the live module (cw_dsp.h). The recording is decimated to ~12 kHz, then decoded twice:
// as on/off keyed carrier (CW) and as AM-modulated keyed tone (MCW: VOR/NDB idents); the plausible result wins.
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdio>
#include <string>
#include <vector>
#include "cw_dsp.h"

namespace cw_decoder_offline {
    struct Result {
        bool synced = false;
        int framesOk = 0, framesBad = 0;
        std::string system;
        std::string label;
        std::string text;
    };

    namespace detail {
        using cf = std::complex<float>;

        // fs -> fs2 in [12, 24) kHz: two cascaded moving averages (length D1, to 48..96 kHz), then a 4.5 kHz
        // Blackman low-pass evaluated only at the output rate (decimation D2).
        inline std::vector<cf> decimate(const cf* iq, size_t n, double fs, double& fsOut) {
            std::vector<cf> x;
            double fs1 = fs;
            const int D1 = (fs >= 96000.0) ? (int)(fs / 48000.0) : 1;
            if (D1 >= 2) {
                std::vector<std::complex<double>> ring(D1, 0.0);
                std::complex<double> run = 0.0, run2 = 0.0;
                const double norm = 1.0 / ((double)D1 * (double)D1);
                x.reserve(n / D1 + 1);
                size_t ri = 0;
                int ph = 0;
                for (size_t i = 0; i < n; i++) {
                    run += std::complex<double>(iq[i]);
                    if (i >= (size_t)D1) { run -= std::complex<double>(iq[i - D1]); }
                    run2 += run - ring[ri];
                    ring[ri] = run;
                    if (++ri == (size_t)D1) { ri = 0; }
                    if (++ph == D1) {
                        ph = 0;
                        x.push_back(cf(run2 * norm));
                    }
                }
                fs1 = fs / D1;
            }
            else { x.assign(iq, iq + n); }

            const int D2 = std::max(1, (int)(fs1 / 12000.0));
            fsOut = fs1 / D2;
            if (D2 == 1) { return x; }
            int taps = ((int)std::ceil(5.5 * fs1 / 2500.0)) | 1;
            auto t = cwdsp::lowpassTaps(taps, 4500.0, fs1);
            std::vector<cf> y;
            y.reserve(x.size() / D2 + 1);
            for (size_t i = (size_t)taps; i <= x.size(); i += (size_t)D2) {
                const cf* p = &x[i - taps];
                float re = 0.0f, im = 0.0f;
                for (int k = 0; k < taps; k++) {
                    re += t[k] * p[k].real();
                    im += t[k] * p[k].imag();
                }
                y.push_back(cf(re, im));
            }
            return y;
        }

        struct Run {
            cwdsp::Stats st;
            std::string text;
            double wpm = 0.0, freq = 0.0;
            bool ok = false;
        };

        inline Run runOnce(const std::vector<cf>& y, double fs, bool am, double wpmHint, bool& speedLocked) {
            Run r;
            cwdsp::Options o;
            o.amTone = am;
            o.searchHz = std::min(4000.0, 0.4 * fs);
            o.wpmHint = wpmHint;
            o.lookahead = 0.0; // carrier preset from the whole recording
            cwdsp::Decoder d;
            d.init(fs, o);
            d.onText = [&r](const std::string& s) {
                if (s == " " && (r.text.empty() || r.text.back() == ' ')) { return; }
                r.text += s;
            };
            d.onIdle = [&r]() {
                if (!r.text.empty() && r.text.back() != ' ') { r.text += ' '; }
            };
            d.preset(y.data(), y.size());
            // pre-roll: learn noise floor and signal level, then decode from the start
            auto onText = d.onText;
            d.onText = nullptr;
            d.process(y.data(), std::min(y.size(), (size_t)(1.5 * fs)));
            d.rewind();
            d.onText = onText;
            d.process(y.data(), y.size());
            d.flush();
            while (!r.text.empty() && r.text.back() == ' ') { r.text.pop_back(); }
            r.st = d.stats();
            r.ok = cwdsp::plausible(r.st);
            r.wpm = d.wpm();
            r.freq = d.freq();
            speedLocked = d.speedLocked();
            return r;
        }

        inline int score(const Run& r) { return r.st.chars - 2 * r.st.bad; }

        // Two passes: the first measures the speed, the second decodes again with the narrow filter for that
        // speed from the start (the live decoder starts wide and narrows once the speed is known).
        inline Run run(const std::vector<cf>& y, double fs, bool am) {
            bool locked = false;
            Run r1 = runOnce(y, fs, am, 0.0, locked);
            if (!locked || r1.st.chars < 2) { return r1; }
            bool l2 = false;
            Run r2 = runOnce(y, fs, am, r1.wpm, l2);
            if (r2.ok && (!r1.ok || score(r2) >= score(r1))) { return r2; }
            return r1;
        }

        // AM-tone (MCW) needs a steady carrier: envelope in 10 ms blocks, 20th percentile >= 50 % of the 90th.
        // Rejects OOK bursts, whose envelope keying would otherwise look like a keyed tone.
        inline bool steadyCarrier(const std::vector<cf>& y, double fs) {
            const size_t B = std::max<size_t>(1, (size_t)(0.01 * fs));
            std::vector<float> e;
            for (size_t i = 0; i + B <= y.size(); i += B) {
                double s = 0.0;
                for (size_t k = 0; k < B; k++) { s += std::abs(y[i + k]); }
                e.push_back((float)(s / B));
            }
            if (e.size() < 20) { return false; }
            std::vector<float> t(e);
            std::nth_element(t.begin(), t.begin() + t.size() / 5, t.end());
            const float p20 = t[t.size() / 5];
            std::nth_element(t.begin(), t.begin() + t.size() * 9 / 10, t.end());
            const float p90 = t[t.size() * 9 / 10];
            return p20 >= 0.5f * p90;
        }

        // Cut to at most n bytes without splitting a UTF-8 sequence
        inline void cutUtf8(std::string& s, size_t n) {
            if (s.size() <= n) { return; }
            size_t k = n;
            while (k > 0 && ((unsigned char)s[k] & 0xC0) == 0x80) { k--; }
            s.resize(k);
        }
    }

    // iq: complex baseband centred on the signal, any sample rate.
    inline Result decode(const std::complex<float>* iq, size_t n, double fs) {
        Result res;
        res.system = "Morse code (CW)";
        if (!iq || n < 64 || fs <= 0.0) { return res; }

        double fs2 = fs;
        std::vector<detail::cf> y = detail::decimate(iq, n, fs, fs2);
        if (y.size() < (size_t)(0.5 * fs2)) { return res; }

        detail::Run cw = detail::run(y, fs2, false);
        detail::Run am;
        if (detail::steadyCarrier(y, fs2)) { am = detail::run(y, fs2, true); }

        const detail::Run* best = nullptr;
        bool isAm = false;
        using detail::score;
        if (cw.ok && (!am.ok || score(cw) >= score(am))) { best = &cw; }
        else if (am.ok) {
            best = &am;
            isAm = true;
        }
        if (!best) {
            // not synced: report the counts of the better attempt, no text
            const detail::Run& b = score(cw) >= score(am) ? cw : am;
            res.framesOk = b.st.chars;
            res.framesBad = b.st.bad;
            return res;
        }

        res.synced = true;
        res.framesOk = best->st.chars;
        res.framesBad = best->st.bad;
        res.text = best->text;
        char pre[32];
        snprintf(pre, sizeof(pre), "%s %d WPM: ", isAm ? "MCW" : "CW", (int)std::lround(best->wpm));
        res.label = pre + best->text;
        detail::cutUtf8(res.label, 40);
        return res;
    }
}
