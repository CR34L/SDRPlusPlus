#pragma once
// Offline packet radio / APRS (AX.25) decoder for Signal Analysis. Self-contained (std only), thread-safe.
// Runs the same receiver as the live module (aprs::Receiver) with AFSK1200, 9600 Bd G3RUH and 300 Bd HF
// demodulators in parallel on a recording resampled to 48 kHz.
#include <complex>
#include <cstddef>
#include <string>
#include <vector>
#include "aprs_dsp.h"
#include "aprs_parser.h"
#include "ax25.h"

namespace aprs_decoder_offline {
    struct Result {
        bool synced = false;
        int framesOk = 0, framesBad = 0;
        std::string system;
        std::string label;
        std::string text;
    };

    namespace detail {
        // Resample complex baseband from fs to 48 kHz: integrate-and-dump decimation (two stages, CIC-like),
        // channel low-pass, linear interpolation to exactly 48 kHz. Output is interleaved I/Q.
        inline std::vector<float> to48k(const std::complex<float>* iq, size_t n, double fs) {
            const double fo = 48000.0;
            std::vector<std::complex<float>> x;
            double fs1 = fs;
            int D = (fs >= 2.0 * fo) ? (int)(fs / fo) : 1;
            if (D >= 2) {
                // Two cascaded moving averages of length D, evaluated every D-th sample
                std::vector<std::complex<double>> ring(D, 0.0); // last D outputs of the first stage
                std::complex<double> run = 0.0, run2 = 0.0;
                x.reserve(n / D + 1);
                double norm = 1.0 / ((double)D * (double)D);
                size_t ri = 0;
                for (size_t i = 0; i < n; i++) {
                    run += std::complex<double>(iq[i]);
                    if (i >= (size_t)D) { run -= std::complex<double>(iq[i - D]); }
                    run2 += run - ring[ri];
                    ring[ri] = run;
                    if (++ri == (size_t)D) { ri = 0; }
                    if ((i % D) == (size_t)D - 1) { x.push_back(std::complex<float>(run2 * norm)); }
                }
                fs1 = fs / D;
            }
            else {
                x.assign(iq, iq + n);
            }
            // Channel filter at fs1 (keeps +/-12.5 kHz, removes what would alias at 48 kHz)
            if (fs1 > fo * 1.01) {
                double cut = 14000.0;
                int taps = ((int)std::lround(fs1 / 3000.0)) | 1; // transition 14 .. ~35 kHz
                auto t = aprs::lowpassTaps(taps, cut, fs1);
                aprs::RealFir fi, fq;
                fi.init(t);
                fq.init(t);
                for (auto& v : x) { v = std::complex<float>(fi.process(v.real()), fq.process(v.imag())); }
            }
            // Linear interpolation to 48 kHz
            std::vector<float> out;
            if (x.size() < 2) { return out; }
            double step = fs1 / fo;
            size_t nout = (size_t)((double)(x.size() - 1) / step);
            out.resize(nout * 2);
            double p = 0.0;
            for (size_t i = 0; i < nout; i++, p += step) {
                size_t k = (size_t)p;
                float fr = (float)(p - (double)k);
                std::complex<float> v = x[k] * (1.0f - fr) + x[k + 1] * fr;
                out[2 * i] = v.real();
                out[2 * i + 1] = v.imag();
            }
            return out;
        }
    }

    inline Result decode(const std::complex<float>* iq, size_t n, double fs) {
        Result r;
        r.system = "Packet radio / APRS (AX.25)";
        if (!iq || n < 16 || fs <= 0.0) { return r; }

        std::vector<float> s = detail::to48k(iq, n, fs);
        aprs::Receiver rx(48000.0);
        rx.setMode(aprs::RX_MODE_ALL);

        std::string firstAprs, firstAx25;
        rx.onPacket = [&](const std::vector<uint8_t>& f, int baud) {
            ax25::Frame fr;
            if (!ax25::parse(f.data(), (int)f.size(), fr)) { return; }
            std::string line = "[" + std::to_string(baud) + "] " + fr.src + ">" + fr.via() + " " + fr.typeString();
            if (fr.pid >= 0) { line += " PID " + ax25::pidName(fr.pid); }
            if (fr.isAprs()) {
                aprs::Packet p;
                if (aprs::parseAx25(f.data(), (int)f.size(), p)) {
                    line += ": " + ax25::escapeText(fr.info) + "  [" + p.type + "] " + p.summary;
                    // Text beacons (UI, PID F0, no APRS data type) are labelled as plain AX.25
                    if (p.type != "Raw" && p.type != "Empty") {
                        if (firstAprs.empty()) { firstAprs = p.name.empty() ? p.src : p.name; }
                    }
                    else if (firstAx25.empty()) { firstAx25 = fr.src + ">" + fr.dst; }
                }
            }
            else {
                if (!fr.info.empty()) { line += ": " + ax25::escapeText(fr.info, 200); }
                if (firstAx25.empty()) { firstAx25 = fr.src + ">" + fr.dst; }
            }
            r.text += line + "\n";
        };

        const int block = 4096;
        for (size_t i = 0; i < s.size() / 2; i += block) {
            int cnt = (int)std::min<size_t>(block, s.size() / 2 - i);
            rx.processIQ(&s[2 * i], cnt);
        }

        r.framesOk = (int)rx.framesOk();
        r.framesBad = (int)rx.crcErrors();
        r.synced = r.framesOk > 0;
        if (!firstAprs.empty()) { r.label = "APRS " + firstAprs; }
        else if (!firstAx25.empty()) { r.label = "AX.25 " + firstAx25; }
        if (r.label.size() > 40) { r.label.resize(40); }
        return r;
    }
}
