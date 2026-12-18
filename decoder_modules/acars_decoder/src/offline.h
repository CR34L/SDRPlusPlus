#pragma once
// Offline ACARS decoder for Signal Analysis: standard library only, thread safe.
#include <algorithm>
#include <complex>
#include <cmath>
#include <string>
#include <vector>
#include "acars_dsp.h"

namespace acars_decoder_offline {
    struct Result {
        bool synced = false;
        int framesOk = 0, framesBad = 0;
        std::string system;
        std::string label;
        std::string text;
    };

    namespace detail {
        // windowed sinc low pass, cutoff fc (fraction of fs)
        inline std::vector<float> lowpass(int n, double fc) {
            std::vector<float> h(n);
            double sum = 0;
            for (int i = 0; i < n; i++) {
                double x = i - (n - 1) / 2.0;
                double s = x == 0 ? 2 * fc : std::sin(2 * M_PI * fc * x) / (M_PI * x);
                double w = 0.42 - 0.5 * std::cos(2 * M_PI * i / (n - 1)) + 0.08 * std::cos(4 * M_PI * i / (n - 1));
                h[i] = (float)(s * w);
                sum += s * w;
            }
            for (auto& v : h) { v = (float)(v / sum); }
            return h;
        }

        // complex baseband at any rate -> 24 kHz, AM carrier moved to 0 Hz, channel +-5 kHz
        inline std::vector<std::complex<float>> toAcarsRate(const std::complex<float>* iq, size_t n, double fs) {
            // 1) boxcar decimation to >= 48 kHz
            int d = std::max(1, (int)std::floor(fs / 48000.0));
            double fs1 = fs / d;
            std::vector<std::complex<float>> x;
            x.reserve(n / d + 1);
            for (size_t i = 0; i + d <= n; i += d) {
                std::complex<float> acc(0, 0);
                for (int k = 0; k < d; k++) { acc += iq[i + k]; }
                x.push_back(acc / (float)d);
            }
            if (x.size() < 64) { return {}; }

            // 2) pre-filter +-12 kHz, then estimate the carrier (power weighted mean frequency)
            if (fs1 > 30000.0) {
                auto h = lowpass(31, 12000.0 / fs1);
                std::vector<std::complex<float>> y(x.size());
                for (size_t i = 0; i < x.size(); i++) {
                    std::complex<float> acc(0, 0);
                    for (int k = 0; k < 31; k++) {
                        if (i >= (size_t)k) { acc += x[i - k] * h[k]; }
                    }
                    y[i] = acc;
                }
                x.swap(y);
            }
            std::complex<double> r(0, 0);
            for (size_t i = 1; i < x.size(); i++) { r += std::complex<double>(x[i] * std::conj(x[i - 1])); }
            double fOff = std::arg(r) * fs1 / (2 * M_PI);
            if (std::fabs(fOff) > 6000.0) { fOff = 0; }

            // 3) shift, channel filter +-5 kHz
            std::complex<double> rot = std::polar(1.0, -2 * M_PI * fOff / fs1), lo(1, 0);
            for (size_t i = 0; i < x.size(); i++) {
                x[i] *= std::complex<float>(lo);
                lo *= rot;
                if ((i & 1023) == 0) { lo /= std::abs(lo); }
            }
            const int NT = 63;
            auto h = lowpass(NT, 5000.0 / fs1);

            // 4) filter + linear interpolation to 24 kHz (only at the output points)
            auto filt = [&](size_t i) {
                std::complex<float> acc(0, 0);
                for (int k = 0; k < NT; k++) {
                    if (i >= (size_t)k) { acc += x[i - k] * h[k]; }
                }
                return acc;
            };
            std::vector<std::complex<float>> out;
            double step = fs1 / acars::ACARS_RATE;
            out.reserve((size_t)(x.size() / step) + 1);
            for (double t = 0; t + 1 < (double)x.size(); t += step) {
                size_t i = (size_t)t;
                float fr = (float)(t - i);
                out.push_back(filt(i) * (1 - fr) + filt(i + 1) * fr);
            }
            return out;
        }
    }

    inline Result decode(const std::complex<float>* iq, size_t n, double fs) {
        Result res;
        res.system = "ACARS";
        if (!iq || n == 0 || fs <= 0) { return res; }
        auto x = detail::toAcarsRate(iq, n, fs);
        if (x.empty()) { return res; }

        acars::Receiver rx;
        std::string lastLabel;
        rx.onMessage = [&](const acars::Message& m) {
            if (m.crcOk) {
                res.framesOk++;
                lastLabel = "ACARS " + m.addr + " " + acars::printableLabel(m.label);
            }
            else { res.framesBad++; }
            if (!res.text.empty()) { res.text += "\n"; }
            res.text += acars::formatMessage(m);
        };
        rx.process(x.data(), x.size());
        // let streams finish a message cut at the end of the recording
        std::vector<std::complex<float>> tail(acars::SPB * 40, std::complex<float>(0, 0));
        rx.process(tail.data(), tail.size());
        rx.flush();

        res.synced = res.framesOk > 0;
        if (res.synced) {
            res.label = lastLabel.substr(0, 40);
        }
        return res;
    }
}
