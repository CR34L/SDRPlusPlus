#pragma once
// CR34L: offline M17 detector/decoder for Signal Analysis (standard library only).
//
// Chain: lowpass + decimate to ~38-48 kHz -> FM discriminator -> RRC matched filter ->
// DC (frequency offset) removal -> 4FSK symbol sampling at 8 timing phases ->
// sync word search (LSF/STF/PKF) -> deinterleave + descramble -> LICH Golay(24,12) check.
// The LSF (callsigns, CAN, type) is reassembled from the 6 LICH chunks of stream frames
// and verified with its CRC16. Shares the M17 tables, Golay and CRC code with the live
// decoder (m17_tables.h, golay24.h, crc16.h).
//
// Not done here: Viterbi decoding of LSF frames and stream payloads (no frame numbers,
// no audio), packet mode frames are not verified (they have no LICH).
#include <complex>
#include <vector>
#include <string>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <algorithm>
#include "m17_tables.h"
#include "golay24.h"
#include "crc16.h"

namespace m17_decoder_offline {
    struct Result {
        bool synced = false;
        int framesOk = 0, framesBad = 0;
        std::string system;
        std::string label;
        std::string text;
    };

    namespace detail {
        // 4FSK symbol values of the outer-symbol sync words (dibit 01 -> +3, 11 -> -3), normalised to +-1
        inline void syncSymbols(const uint8_t* bits, int* sym) {
            for (int i = 0; i < 8; i++) {
                int b0 = bits[2 * i], b1 = bits[2 * i + 1];
                sym[i] = (b0 ? -1 : 1) * (b1 ? 3 : 1);
            }
        }

        inline std::string base40(uint64_t v) {
            if (v == 0) { return "Invalid"; }
            if (v == 0xFFFFFFFFFFFFull) { return "ALL"; }
            if (v >= 262144000000000ull) {
                char buf[24];
                snprintf(buf, sizeof(buf), "%012llX", (unsigned long long)v);
                return buf;
            }
            std::string s;
            while (v) { s += " ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789-/."[v % 40]; v /= 40; }
            return s;
        }

        struct Lsf {
            bool valid = false;
            std::string src, dst;
            int can = 0, dataType = 0, encType = 0;
        };

        inline Lsf parseLsf(const uint8_t* b) { // 30 bytes
            Lsf l;
            mobilinkd::CRC16<> crc;
            crc.reset();
            for (int i = 0; i < 28; i++) { crc(b[i]); }
            uint16_t rx = ((uint16_t)b[28] << 8) | b[29];
            if (crc.get() != rx) { return l; }
            uint64_t dst = 0, src = 0;
            for (int i = 0; i < 6; i++) { dst = (dst << 8) | b[i]; src = (src << 8) | b[6 + i]; }
            uint16_t type = ((uint16_t)b[12] << 8) | b[13];
            l.valid = true;
            l.dst = base40(dst);
            l.src = base40(src);
            l.dataType = (type >> 1) & 3;
            l.encType = (type >> 3) & 3;
            l.can = (type >> 7) & 0xF;
            return l;
        }

        struct PhaseResult {
            int ok = 0, bad = 0;
            std::vector<std::string> lines;
            Lsf lastLsf;
        };

        // Decode one timing phase. sym: sampled, DC-free symbols; thr: per-symbol slicer threshold
        inline PhaseResult decodeSymbols(const std::vector<float>& sym, const std::vector<float>& thr) {
            static const char* types[4] = { "?", "data", "voice", "voice+data" };
            PhaseResult r;
            int lsfSync[8], stfSync[8], pkfSync[8];
            syncSymbols(M17_LSF_SYNC, lsfSync);
            syncSymbols(M17_STF_SYNC, stfSync);
            syncSymbols(M17_PKF_SYNC, pkfSync);

            const int n = (int)sym.size();
            const int frameSyms = M17_RAW_FRAME_SIZE / 2; // 192
            std::vector<uint8_t> bits(M17_RAW_FRAME_SIZE);
            uint8_t deint[M17_CUT_FRAME_SIZE];
            uint8_t lsf[30];
            int lastPart = -1;
            int lastOkSym = -1000000;

            auto slice = [&](int k, uint8_t* out) {
                float v = sym[k], t = thr[k];
                out[0] = (v < 0.0f);
                out[1] = (std::fabs(v) > t);
            };

            for (int k = 0; k + frameSyms <= n;) {
                // Hard-decision sync match, at most one wrong symbol
                int eL = 0, eS = 0, eP = 0;
                for (int i = 0; i < 8; i++) {
                    float v = sym[k + i], t = thr[k + i];
                    int s = (v >= 0.0f ? 1 : -1) * (std::fabs(v) > t ? 3 : 1);
                    eL += (s != lsfSync[i]);
                    eS += (s != stfSync[i]);
                    eP += (s != pkfSync[i]);
                }
                bool nearLast = (k - lastOkSym) < 5 * frameSyms; // within ~200 ms of a good frame
                if (eS <= 1) {
                    for (int i = 0; i < frameSyms; i++) { slice(k + i, &bits[2 * i]); }
                    for (int j = 0; j < M17_CUT_FRAME_SIZE; j++) {
                        deint[M17_INTERLEAVER[j]] = bits[M17_SYNC_SIZE + j] ^ M17_SCRAMBLER[j];
                    }
                    // LICH: 4 Golay(24,12) blocks
                    uint8_t chunk[6] = { 0 };
                    int corrected = 0;
                    bool good = true;
                    for (int b = 0; b < 4 && good; b++) {
                        uint32_t enc = 0, dec = 0;
                        for (int i = 0; i < 24; i++) { enc |= (uint32_t)deint[b * 24 + i] << (23 - i); }
                        if (!mobilinkd::Golay24::decode(enc, dec)) { good = false; break; }
                        corrected += mobilinkd::Golay24::popcount(enc ^ dec);
                        for (int i = 0; i < 12; i++) {
                            int id = b * 12 + i;
                            chunk[id / 8] |= ((dec >> (23 - i)) & 1) << (7 - (id % 8));
                        }
                    }
                    if (good && corrected <= 3) {
                        r.ok++;
                        lastOkSym = k;
                        int part = chunk[5] >> 5;
                        char line[64];
                        snprintf(line, sizeof(line), "STF LICH %d/6 corr %d", part + 1, corrected);
                        r.lines.push_back(line);
                        if (part <= 5) {
                            if (part == 0) { lastPart = 0; memcpy(lsf, chunk, 5); }
                            else if (lastPart == part - 1) {
                                memcpy(&lsf[part * 5], chunk, 5);
                                lastPart = part;
                                if (part == 5) {
                                    Lsf l = parseLsf(lsf);
                                    if (l.valid) {
                                        char ll[128];
                                        snprintf(ll, sizeof(ll), "LSF %s > %s CAN %d %s%s", l.src.c_str(), l.dst.c_str(), l.can,
                                                 types[l.dataType], l.encType ? " encrypted" : "");
                                        r.lines.push_back(ll);
                                        r.lastLsf = l;
                                    }
                                    lastPart = -1;
                                }
                            }
                            else { lastPart = -1; }
                        }
                        k += frameSyms;
                        continue;
                    }
                    if (eS == 0 && nearLast) { r.bad++; k += frameSyms; continue; }
                }
                else if (eL == 0 && nearLast) {
                    // LSF frame (convolutionally coded, not verified here)
                    k += frameSyms;
                    continue;
                }
                else if (eP == 0 && nearLast) {
                    k += frameSyms;
                    continue;
                }
                k++;
            }
            return r;
        }
    }

    inline Result decode(const std::complex<float>* iq, size_t n, double fs) {
        Result res;
        res.system = "M17";
        if (!iq || n < 1000 || fs < 19200.0) { return res; }

        // 1. Lowpass (+-7 kHz) and decimate to >= 38.4 kHz
        const int D = std::max(1, (int)std::floor(fs / 38400.0));
        const double fs2 = fs / D;
        const int ntaps = std::max(31, 6 * D + 1) | 1;
        std::vector<float> taps(ntaps);
        {
            const double fc = 7000.0 / fs;
            const int M = ntaps - 1;
            double sum = 0;
            for (int i = 0; i < ntaps; i++) {
                double x = i - M / 2.0;
                double sinc = (x == 0.0) ? 2.0 * fc : std::sin(2.0 * M_PI * fc * x) / (M_PI * x);
                double w = 0.42 - 0.5 * std::cos(2.0 * M_PI * i / M) + 0.08 * std::cos(4.0 * M_PI * i / M); // Blackman
                taps[i] = (float)(sinc * w);
                sum += taps[i];
            }
            for (auto& t : taps) { t = (float)(t / sum); }
        }
        const size_t n2 = (n >= (size_t)ntaps) ? (n - ntaps) / D + 1 : 0;
        if (n2 < 4800) { return res; } // < ~0.1 s
        std::vector<std::complex<float>> bb(n2);
        for (size_t o = 0; o < n2; o++) {
            const std::complex<float>* p = iq + o * D;
            float re = 0, im = 0;
            for (int i = 0; i < ntaps; i++) { re += p[i].real() * taps[i]; im += p[i].imag() * taps[i]; }
            bb[o] = { re, im };
        }

        // 2. FM discriminator, normalised so that +-2400 Hz -> +-1
        std::vector<float> fm(n2, 0.0f);
        const float k = (float)(fs2 / (2.0 * M_PI * M17_DEVIATION));
        for (size_t i = 1; i < n2; i++) { fm[i] = std::arg(bb[i] * std::conj(bb[i - 1])) * k; }

        // 3. RRC matched filter (alpha 0.5, 8 symbols)
        const double sps = fs2 / M17_BAUDRATE;
        std::vector<float> rrc;
        {
            int half = (int)std::ceil(4.0 * sps);
            const double a = M17_RRC_ALPHA;
            double sum = 0;
            for (int i = -half; i <= half; i++) {
                double t = i / sps, h;
                if (std::fabs(t) < 1e-9) { h = 1.0 - a + 4.0 * a / M_PI; }
                else if (std::fabs(std::fabs(4.0 * a * t) - 1.0) < 1e-9) {
                    h = (a / std::sqrt(2.0)) * ((1 + 2 / M_PI) * std::sin(M_PI / (4 * a)) + (1 - 2 / M_PI) * std::cos(M_PI / (4 * a)));
                }
                else {
                    h = (std::sin(M_PI * t * (1 - a)) + 4 * a * t * std::cos(M_PI * t * (1 + a))) / (M_PI * t * (1 - (4 * a * t) * (4 * a * t)));
                }
                rrc.push_back((float)h);
                sum += h;
            }
            for (auto& t : rrc) { t = (float)(t / sum); }
        }
        std::vector<float> mf(n2, 0.0f);
        {
            const int L = (int)rrc.size(), h = L / 2;
            for (size_t i = h; i + h < n2; i++) {
                float acc = 0;
                const float* p = &fm[i - h];
                for (int j = 0; j < L; j++) { acc += p[j] * rrc[j]; }
                mf[i] = acc;
            }
        }

        // 4. Remove DC (frequency offset): centred moving average over ~100 ms
        {
            std::vector<double> cs(n2 + 1, 0.0);
            for (size_t i = 0; i < n2; i++) { cs[i + 1] = cs[i] + mf[i]; }
            const size_t w = (size_t)(0.05 * fs2);
            std::vector<float> out(n2);
            for (size_t i = 0; i < n2; i++) {
                size_t a = (i > w) ? i - w : 0, b = std::min(n2, i + w + 1);
                out[i] = mf[i] - (float)((cs[b] - cs[a]) / (double)(b - a));
            }
            mf.swap(out);
        }

        // 5. Sample symbols at 8 timing phases, slice with an adaptive threshold and decode
        detail::PhaseResult best;
        const int nsym = (int)((n2 - 2) / sps) - 1;
        if (nsym < 400) { return res; }
        std::vector<float> sym(nsym), thr(nsym);
        std::vector<double> cs(nsym + 1);
        for (int ph = 0; ph < 8; ph++) {
            double t0 = ph * sps / 8.0;
            for (int s = 0; s < nsym; s++) {
                double t = t0 + s * sps;
                size_t i = (size_t)t;
                float f = (float)(t - i);
                sym[s] = (i + 1 < n2) ? mf[i] * (1.0f - f) + mf[i + 1] * f : 0.0f;
            }
            // mean |symbol| over +-48 symbols = threshold between inner and outer levels (2/3 of outer)
            cs[0] = 0;
            for (int s = 0; s < nsym; s++) { cs[s + 1] = cs[s] + std::fabs(sym[s]); }
            for (int s = 0; s < nsym; s++) {
                int a = std::max(0, s - 48), b = std::min(nsym, s + 49);
                thr[s] = (float)((cs[b] - cs[a]) / (double)(b - a));
            }
            detail::PhaseResult r = detail::decodeSymbols(sym, thr);
            if (r.ok > best.ok || (r.ok == best.ok && r.ok && r.bad < best.bad)) { best = std::move(r); }
        }

        res.framesOk = best.ok;
        res.framesBad = best.bad;
        res.synced = best.ok >= 2;
        for (auto& l : best.lines) { res.text += l + "\n"; }
        if (best.lastLsf.valid) {
            res.label = "M17 " + best.lastLsf.src + ">" + best.lastLsf.dst;
        }
        else if (res.synced) {
            res.label = "M17 " + std::to_string(best.ok) + " frames";
        }
        if (res.label.size() > 40) { res.label.resize(40); }
        return res;
    }
}
