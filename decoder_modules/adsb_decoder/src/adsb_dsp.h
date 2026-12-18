#pragma once
// CR34L: ADS-B / Mode S receiver (1090 MHz, PPM 1 Mbit/s), header-only, standard library only.
// Shared by the live module (main.cpp) and the offline decoder (offline.h).
//
// Signal chain: |IQ| -> boxcar (if fs > 8 MHz) -> linear interpolation to 8 MS/s (4 samples per half bit)
// -> preamble correlation on 0.5 us window sums -> bit decisions by comparing the two half-bit energies
// -> CRC-24 (poly 0xFFF409), 1-bit correction for DF17/18 -> message decoding -> aircraft tracking.
#include <complex>
#include <vector>
#include <map>
#include <set>
#include <string>
#include <functional>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <cstdio>
#include <algorithm>

namespace adsb {
    // ---------------------------------------------------------------- CRC
    namespace detail {
        inline const uint32_t* crcTable() {
            static const std::vector<uint32_t> table = [] {
                std::vector<uint32_t> t(256);
                for (int i = 0; i < 256; i++) {
                    uint32_t c = (uint32_t)i << 16;
                    for (int j = 0; j < 8; j++) { c = (c & 0x800000) ? ((c << 1) ^ 0xFFF409) : (c << 1); }
                    t[i] = c & 0xFFFFFF;
                }
                return t;
            }();
            return table.data();
        }

        // Remainder over the data part xor the parity field: 0 = valid (for DF11/17/18 with zero IID)
        inline uint32_t crcResidual(const uint8_t* msg, int bits) {
            const uint32_t* t = crcTable();
            int bytes = bits / 8;
            uint32_t crc = 0;
            for (int i = 0; i < bytes - 3; i++) { crc = ((crc << 8) ^ t[((crc >> 16) ^ msg[i]) & 0xFF]) & 0xFFFFFF; }
            uint32_t parity = ((uint32_t)msg[bytes - 3] << 16) | ((uint32_t)msg[bytes - 2] << 8) | msg[bytes - 1];
            return crc ^ parity;
        }

        // Syndromes of single bit errors in a 112 bit message (index = bit number 0..111)
        inline const uint32_t* syndromes112() {
            static const std::vector<uint32_t> tab = [] {
                std::vector<uint32_t> s(112);
                for (int i = 0; i < 112; i++) {
                    uint8_t m[14] = { 0 };
                    m[i / 8] = (uint8_t)(0x80 >> (i % 8));
                    s[i] = crcResidual(m, 112);
                }
                return s;
            }();
            return tab.data();
        }

        // bits numbered 1-based from the start of the message, inclusive
        inline uint32_t getBits(const uint8_t* m, int first, int last) {
            uint32_t v = 0;
            for (int b = first; b <= last; b++) { v = (v << 1) | ((m[(b - 1) / 8] >> (7 - ((b - 1) % 8))) & 1); }
            return v;
        }

        inline double fmod360(double a, double b) { double r = std::fmod(a, b); return r < 0 ? r + b : r; }

        // Number of longitude zones for a latitude (CPR)
        inline int cprNL(double lat) {
            lat = std::fabs(lat);
            if (lat < 1e-9) { return 59; }
            if (std::fabs(lat - 87.0) < 1e-9) { return 2; }
            if (lat > 87.0) { return 1; }
            const double nz = 15.0;
            double a = 1.0 - std::cos(M_PI / (2.0 * nz));
            double b = std::cos(M_PI / 180.0 * lat);
            double nl = 2.0 * M_PI / std::acos(1.0 - a / (b * b));
            return (int)std::floor(nl);
        }

        // Gillham (Mode C) altitude in 100 ft units from the 13 bit field, INT32_MIN when invalid
        inline int gillham(uint32_t f) {
            auto b = [&](int pos) { return (int)((f >> pos) & 1); };
            int C1 = b(12), A1 = b(11), C2 = b(10), A2 = b(9), C4 = b(8), A4 = b(7);
            int B1 = b(5), D1 = b(4), B2 = b(3), D2 = b(2), B4 = b(1), D4 = b(0);
            if (D1 || (!C1 && !C2 && !C4)) { return INT32_MIN; }
            int hundreds = 0, fiveHundreds = 0;
            if (C1) { hundreds ^= 7; }
            if (C2) { hundreds ^= 3; }
            if (C4) { hundreds ^= 1; }
            if ((hundreds & 5) == 5) { hundreds ^= 2; }
            if (hundreds > 5) { return INT32_MIN; }
            if (D2) { fiveHundreds ^= 0xFF; }
            if (D4) { fiveHundreds ^= 0x7F; }
            if (A1) { fiveHundreds ^= 0x3F; }
            if (A2) { fiveHundreds ^= 0x1F; }
            if (A4) { fiveHundreds ^= 0x0F; }
            if (B1) { fiveHundreds ^= 0x07; }
            if (B2) { fiveHundreds ^= 0x03; }
            if (B4) { fiveHundreds ^= 0x01; }
            if (fiveHundreds & 1) { hundreds = 6 - hundreds; }
            return fiveHundreds * 5 + hundreds - 13;
        }

        // 13 bit AC field (DF0/4/16/20) -> feet, INT32_MIN when invalid / metric
        inline int decodeAC13(uint32_t ac) {
            if (ac == 0) { return INT32_MIN; }
            if (ac & 0x40) { return INT32_MIN; } // M bit: metric, rare, not handled
            if (ac & 0x10) {
                int n = (int)(((ac & 0x1F80) >> 2) | ((ac & 0x20) >> 1) | (ac & 0x0F));
                return n * 25 - 1000;
            }
            int h = gillham(ac);
            return h == INT32_MIN ? INT32_MIN : h * 100;
        }

        // 12 bit altitude of airborne position messages -> feet
        inline int decodeAC12(uint32_t ac) {
            if (ac == 0) { return INT32_MIN; }
            if (ac & 0x10) {
                int n = (int)(((ac & 0x0FE0) >> 1) | (ac & 0x0F));
                return n * 25 - 1000;
            }
            uint32_t ac13 = ((ac & 0x0FC0) << 1) | (ac & 0x3F);
            int h = gillham(ac13);
            return h == INT32_MIN ? INT32_MIN : h * 100;
        }

        // 13 bit identity field (DF5/21) -> squawk as 4 octal digits in a decimal int (e.g. 7700)
        inline int decodeID13(uint32_t f) {
            auto b = [&](int pos) { return (int)((f >> pos) & 1); };
            int C1 = b(12), A1 = b(11), C2 = b(10), A2 = b(9), C4 = b(8), A4 = b(7);
            int B1 = b(5), D1 = b(4), B2 = b(3), D2 = b(2), B4 = b(1), D4 = b(0);
            int a = A4 * 4 + A2 * 2 + A1, bb = B4 * 4 + B2 * 2 + B1, c = C4 * 4 + C2 * 2 + C1, d = D4 * 4 + D2 * 2 + D1;
            return a * 1000 + bb * 100 + c * 10 + d;
        }

        inline double surfaceSpeed(int m) {
            if (m == 1) { return 0; }
            if (m >= 2 && m <= 8) { return 0.125 * (m - 1); }
            if (m >= 9 && m <= 12) { return 1.0 + (m - 8) * 0.25; }
            if (m >= 13 && m <= 38) { return 2.0 + (m - 12) * 0.5; }
            if (m >= 39 && m <= 93) { return 15.0 + (m - 38); }
            if (m >= 94 && m <= 108) { return 70.0 + (m - 93) * 2.0; }
            if (m >= 109 && m <= 123) { return 100.0 + (m - 108) * 5.0; }
            if (m == 124) { return 175.0; }
            return -1;
        }
    }

    // CPR local decoding relative to a reference (airborne: span 360, surface: span 90)
    inline bool cprLocal(double refLat, double refLon, int latCpr, int lonCpr, bool odd, bool surface, double& lat, double& lon) {
        const double span = surface ? 90.0 : 360.0;
        double yz = latCpr / 131072.0, xz = lonCpr / 131072.0;
        double dLat = span / (odd ? 59.0 : 60.0);
        double j = std::floor(refLat / dLat) + std::floor(0.5 + detail::fmod360(refLat, dLat) / dLat - yz);
        lat = dLat * (j + yz);
        if (lat < -90 || lat > 90) { return false; }
        int ni = std::max(detail::cprNL(lat) - (odd ? 1 : 0), 1);
        double dLon = span / ni;
        double m = std::floor(refLon / dLon) + std::floor(0.5 + detail::fmod360(refLon, dLon) / dLon - xz);
        lon = dLon * (m + xz);
        if (lon >= 180) { lon -= 360; }
        if (lon < -180) { lon += 360; }
        return true;
    }

    // CPR global airborne decoding from an even/odd pair, using the newer one for the result
    inline bool cprGlobal(int latE, int lonE, int latO, int lonO, bool oddNewer, double& lat, double& lon) {
        const double dLat0 = 360.0 / 60.0, dLat1 = 360.0 / 59.0;
        double yE = latE / 131072.0, yO = latO / 131072.0, xE = lonE / 131072.0, xO = lonO / 131072.0;
        double j = std::floor(59.0 * yE - 60.0 * yO + 0.5);
        double rlat0 = dLat0 * (detail::fmod360(j, 60.0) + yE);
        double rlat1 = dLat1 * (detail::fmod360(j, 59.0) + yO);
        if (rlat0 >= 270) { rlat0 -= 360; }
        if (rlat1 >= 270) { rlat1 -= 360; }
        if (rlat0 < -90 || rlat0 > 90 || rlat1 < -90 || rlat1 > 90) { return false; }
        int nl = detail::cprNL(rlat0);
        if (nl != detail::cprNL(rlat1)) { return false; }
        if (oddNewer) {
            int ni = std::max(nl - 1, 1);
            double m = std::floor(xE * (nl - 1) - xO * nl + 0.5);
            lon = (360.0 / ni) * (detail::fmod360(m, ni) + xO);
            lat = rlat1;
        }
        else {
            int ni = std::max(nl, 1);
            double m = std::floor(xE * (nl - 1) - xO * nl + 0.5);
            lon = (360.0 / ni) * (detail::fmod360(m, ni) + xE);
            lat = rlat0;
        }
        if (lon >= 180) { lon -= 360; }
        return true;
    }

    // ---------------------------------------------------------------- messages
    struct Message {
        uint8_t raw[14];
        int bits = 0;
        int df = 0;
        uint32_t icao = 0;
        bool corrected = false; // one bit fixed by CRC syndrome
        float signal = 0;       // relative pulse level
        // decoded content
        int tc = -1;            // DF17/18 type code
        bool hasAlt = false; int altitude = 0;          // ft
        bool hasSquawk = false; int squawk = 0;
        std::string callsign;
        bool hasCpr = false, cprOdd = false, surface = false; int cprLat = 0, cprLon = 0;
        bool hasVel = false; double gs = 0, track = 0; bool hasVr = false; int vr = 0; bool airspeed = false;
        bool hasTrack = false;
        bool onGround = false;

        std::string hex() const {
            std::string s;
            char b[3];
            for (int i = 0; i < bits / 8; i++) { snprintf(b, sizeof(b), "%02X", raw[i]); s += b; }
            return s;
        }
    };

    struct Aircraft {
        uint32_t icao = 0;
        std::string callsign;
        bool hasAlt = false; int altitude = 0;
        bool hasSquawk = false; int squawk = 0;
        bool hasVel = false; double gs = 0, track = 0; bool hasVr = false; int vr = 0;
        bool hasPos = false; double lat = 0, lon = 0; double posTime = -1e9; bool posGlobal = false;
        bool onGround = false;
        int msgs = 0;
        double lastSeen = 0;      // receiver time, s
        // last CPR frames
        int evenLat = 0, evenLon = 0, oddLat = 0, oddLon = 0;
        double evenTime = -1e9, oddTime = -1e9;
        bool evenSurface = false, oddSurface = false;
    };

    // Decodes the content of a CRC-checked frame (fields only, no state)
    inline void decodeFields(Message& m) {
        using detail::getBits;
        const uint8_t* r = m.raw;
        if (m.df == 0 || m.df == 4 || m.df == 16 || m.df == 20) {
            int a = detail::decodeAC13(getBits(r, 20, 32));
            if (a != INT32_MIN) { m.hasAlt = true; m.altitude = a; }
        }
        if (m.df == 5 || m.df == 21) {
            m.hasSquawk = true;
            m.squawk = detail::decodeID13(getBits(r, 20, 32));
        }
        if (m.df == 4 || m.df == 5 || m.df == 20 || m.df == 21) {
            int fs = r[0] & 7;
            m.onGround = (fs == 1 || fs == 3);
        }
        bool es = (m.df == 17) || (m.df == 18 && ((r[0] & 7) == 0 || (r[0] & 7) == 1 || (r[0] & 7) == 6));
        if (!es) { return; }
        int tc = (int)getBits(r, 33, 37);
        m.tc = tc;
        if (tc >= 1 && tc <= 4) {
            static const char* cs = "#ABCDEFGHIJKLMNOPQRSTUVWXYZ##### ###############0123456789######";
            std::string s;
            for (int i = 0; i < 8; i++) { s += cs[getBits(r, 41 + i * 6, 46 + i * 6)]; }
            while (!s.empty() && s.back() == ' ') { s.pop_back(); }
            bool ok = !s.empty() && s.find('#') == std::string::npos;
            if (ok) { m.callsign = s; }
        }
        else if (tc >= 5 && tc <= 8) {
            m.onGround = true;
            m.surface = true;
            m.hasCpr = true;
            m.cprOdd = getBits(r, 54, 54);
            m.cprLat = (int)getBits(r, 55, 71);
            m.cprLon = (int)getBits(r, 72, 88);
            double gs = detail::surfaceSpeed((int)getBits(r, 38, 44));
            if (gs >= 0) { m.hasVel = true; m.gs = gs; }
            if (getBits(r, 45, 45)) { m.hasTrack = true; m.track = getBits(r, 46, 52) * 360.0 / 128.0; }
        }
        else if ((tc >= 9 && tc <= 18) || (tc >= 20 && tc <= 22)) {
            uint32_t ac = getBits(r, 41, 52);
            if (tc <= 18) {
                int a = detail::decodeAC12(ac);
                if (a != INT32_MIN) { m.hasAlt = true; m.altitude = a; }
            }
            else if (ac) { m.hasAlt = true; m.altitude = (int)std::lround(ac * 3.28084); } // GNSS height, m
            m.hasCpr = true;
            m.cprOdd = getBits(r, 54, 54);
            m.cprLat = (int)getBits(r, 55, 71);
            m.cprLon = (int)getBits(r, 72, 88);
        }
        else if (tc == 19) {
            int st = (int)getBits(r, 38, 40);
            if (st == 1 || st == 2) {
                int ewv = (int)getBits(r, 47, 56), nsv = (int)getBits(r, 58, 67);
                if (ewv && nsv) {
                    double mul = st == 2 ? 4.0 : 1.0;
                    double ew = (ewv - 1) * mul * (getBits(r, 46, 46) ? -1 : 1);
                    double ns = (nsv - 1) * mul * (getBits(r, 57, 57) ? -1 : 1);
                    m.hasVel = true;
                    m.gs = std::sqrt(ew * ew + ns * ns);
                    double trk = std::atan2(ew, ns) * 180.0 / M_PI;
                    m.track = trk < 0 ? trk + 360 : trk;
                    m.hasTrack = true;
                }
            }
            else if (st == 3 || st == 4) {
                int asv = (int)getBits(r, 58, 67);
                if (asv) { m.hasVel = true; m.airspeed = true; m.gs = (asv - 1) * (st == 4 ? 4.0 : 1.0); }
                if (getBits(r, 46, 46)) { m.hasTrack = true; m.track = getBits(r, 47, 56) * 360.0 / 1024.0; }
            }
            int vrv = (int)getBits(r, 70, 78);
            if (vrv) { m.hasVr = true; m.vr = (vrv - 1) * 64 * (getBits(r, 69, 69) ? -1 : 1); }
        }
    }

    inline std::string icaoHex(uint32_t icao) {
        char b[8];
        snprintf(b, sizeof(b), "%06X", icao & 0xFFFFFF);
        return b;
    }

    // Short one-line description of a message (for offline text / logs)
    inline std::string describe(const Message& m, const Aircraft* ac) {
        char b[160];
        std::string s = icaoHex(m.icao) + " DF" + std::to_string(m.df);
        if (!m.callsign.empty()) { s += " ident " + m.callsign; }
        if (m.hasAlt) { snprintf(b, sizeof(b), " alt %d ft", m.altitude); s += b; }
        if (m.hasSquawk) { snprintf(b, sizeof(b), " squawk %04d", m.squawk); s += b; }
        if (m.hasVel) { snprintf(b, sizeof(b), " %s %.0f kt", m.airspeed ? "as" : "gs", m.gs); s += b; }
        if (m.hasTrack) { snprintf(b, sizeof(b), " trk %.1f", m.track); s += b; }
        if (m.hasVr) { snprintf(b, sizeof(b), " vr %d fpm", m.vr); s += b; }
        if (m.hasCpr) {
            s += m.surface ? " surface" : "";
            s += m.cprOdd ? " cpr odd" : " cpr even";
            if (ac && ac->hasPos && ac->posTime == ac->lastSeen) { snprintf(b, sizeof(b), " pos %.5f %.5f", ac->lat, ac->lon); s += b; }
        }
        if (m.corrected) { s += " (1-bit fixed)"; }
        return s;
    }

    // ---------------------------------------------------------------- receiver
    class Receiver {
    public:
        static constexpr double RATE = 8e6;  // internal magnitude rate
        static constexpr int H = 4;          // samples per half bit
        static constexpr int B = 8;          // samples per bit
        static constexpr int PRE = 64;       // preamble length (8 us)
        static constexpr int MAXLEN = PRE + 112 * B;

        std::function<void(const Message&, const Aircraft&)> onMessage;

        Receiver(double fs = 2.4e6) { setSampleRate(fs); }

        void setSampleRate(double fs) {
            _fs = fs;
            step = fs / RATE; // input samples per output sample
            box = std::max(1, (int)std::lround(fs / RATE));
            boxBuf.assign(box, 0.0f);
            boxIdx = 0; boxSum = 0;
            frac = 0; prev = 0;
            mag.clear();
            inCount = 0;
        }
        double sampleRate() const { return _fs; }

        void setReference(bool enable, double lat, double lon) { hasRef = enable; refLat = lat; refLon = lon; }

        // receiver time in seconds (from the number of processed samples)
        double time() const { return _fs > 0 ? (double)inCount / _fs : 0; }

        uint64_t framesOk = 0, framesBad = 0, framesFixed = 0;
        std::map<uint32_t, Aircraft> aircraft;

        void clear() {
            framesOk = framesBad = framesFixed = 0;
            aircraft.clear();
            known.clear();
        }

        void process(const std::complex<float>* iq, size_t n) {
            // magnitude, optional boxcar, linear interpolation to RATE
            for (size_t i = 0; i < n; i++) {
                float v = std::abs(iq[i]);
                if (box > 1) {
                    boxSum += v - boxBuf[boxIdx];
                    boxBuf[boxIdx] = v;
                    boxIdx = (boxIdx + 1) % box;
                    v = boxSum / box;
                }
                // emit output samples at times t in (prev, cur]: frac counts from prev sample
                while (frac <= 1.0) {
                    mag.push_back(frac < 0.5 ? prev : v); // nearest neighbour: keeps chips sharp at low rates
                    frac += step;
                }
                frac -= 1.0;
                prev = v;
                inCount++;
            }
            demod();
        }

    private:
        void demod() {
            const int N = (int)mag.size();
            if (N < MAXLEN + 8) { return; }
            // 0.5 us window sums
            win.resize(N);
            float s = 0;
            for (int i = 0; i < N; i++) {
                s += mag[i];
                if (i >= H) { s -= mag[i - H]; }
                win[i] = s; // window ending at i
            }
            // W(t) = sum mag[t..t+H-1] = win[t+H-1]
            const float* W = win.data() + (H - 1);
            const int last = N - (H - 1) - MAXLEN - 4;
            int p = 0;
            for (; p < last; p++) {
                float a = W[p], b = W[p + 8], c = W[p + 28], d = W[p + 36];
                // quick reject: pulses must be above their neighbouring gaps
                if (!(a > W[p + 4] && b > W[p + 4] && c > W[p + 32] && d > W[p + 32] && b > W[p + 16])) { continue; }
                float hi = std::min(std::min(a, b), std::min(c, d));
                // noise level from the long quiet parts (2.0-3.0 us, 5.5-7.5 us); the 0.5 us gaps are smeared at low sample rates
                float lo = (W[p + 16] + W[p + 20] + W[p + 44] + W[p + 48] + W[p + 52] + W[p + 56]) / 6.0f;
                if (hi < lo * 1.6f || a + b + c + d < lo * 8.8f || hi <= 0) { continue; }
                // refine the timing: best score in p .. p+3
                int best = p;
                float bestScore = -1;
                for (int q = p; q <= p + 3; q++) {
                    float sc = W[q] + W[q + 8] + W[q + 28] + W[q + 36] - 2.0f * (W[q + 4] + W[q + 32]);
                    if (sc > bestScore) { bestScore = sc; best = q; }
                }
                int used = tryDecode(W, best, lo);
                if (used == 0 && best > 0) { used = tryDecode(W, best - 1, lo); }
                if (used == 0) { used = tryDecode(W, best + 1, lo); }
                if (used > 0) { p = best + used - 1; }
            }
            // keep the unprocessed tail
            mag.erase(mag.begin(), mag.begin() + p);
        }

        // returns the number of samples consumed (frame length) on success, 0 otherwise
        int tryDecode(const float* W, int q, float noise) {
            float sig = (W[q] + W[q + 8] + W[q + 28] + W[q + 36]) / 4.0f;
            uint8_t msg[14] = { 0 };
            int weak = 0;
            const float weakThr = 0.15f * sig;
            auto bitAt = [&](int i) {
                float x = W[q + PRE + i * B], y = W[q + PRE + i * B + H];
                if (std::fabs(x - y) < weakThr) { weak++; }
                return x > y;
            };
            for (int i = 0; i < 5; i++) { if (bitAt(i)) { msg[0] |= (uint8_t)(0x80 >> i); } }
            int df = msg[0] >> 3;
            int bits = df >= 16 ? 112 : 56;
            for (int i = 5; i < bits; i++) { if (bitAt(i)) { msg[i / 8] |= (uint8_t)(0x80 >> (i % 8)); } }
            if (weak > bits / 4) { return 0; }

            Message m;
            memcpy(m.raw, msg, sizeof(msg));
            m.bits = bits;
            m.df = df;
            m.signal = noise > 0 ? sig / noise : sig;
            uint32_t res = detail::crcResidual(msg, bits);
            uint32_t aa = ((uint32_t)msg[1] << 16) | ((uint32_t)msg[2] << 8) | msg[3];
            bool ok = false;
            if (df == 17 || df == 18) {
                if (res == 0) { ok = true; }
                else {
                    const uint32_t* syn = detail::syndromes112();
                    for (int i = 5; i < 112; i++) {
                        if (syn[i] == res) {
                            m.raw[i / 8] ^= (uint8_t)(0x80 >> (i % 8));
                            m.corrected = true;
                            ok = true;
                            break;
                        }
                    }
                }
                if (ok) {
                    m.icao = ((uint32_t)m.raw[1] << 16) | ((uint32_t)m.raw[2] << 8) | m.raw[3];
                    // corrected frames of unknown aircraft only with clean bit decisions (noise has many weak bits)
                    if (m.corrected && !known.count(m.icao) && weak > 8) { ok = false; }
                }
                if (!ok && weak <= 4 && sig > noise * 4) { framesBad++; }
            }
            else if (df == 11) {
                if ((res & 0xFFFF80) == 0 && (res == 0 || known.count(aa))) { ok = true; m.icao = aa; }
            }
            else if (df == 0 || df == 4 || df == 5 || df == 16 || df == 20 || df == 21) {
                // address/parity: the residual is the aircraft address
                if (known.count(res)) { ok = true; m.icao = res; }
            }
            if (!ok) { return 0; }
            if (!m.corrected && (df == 17 || df == 11 || (df == 18 && (msg[0] & 7) == 0))) { known.insert(m.icao); }
            framesOk++;
            if (m.corrected) { framesFixed++; }
            decodeFields(m);
            Aircraft& ac = update(m);
            if (onMessage) { onMessage(m, ac); }
            return PRE + bits * B;
        }

        Aircraft& update(const Message& m) {
            double now = time();
            Aircraft& ac = aircraft[m.icao];
            ac.icao = m.icao;
            ac.msgs++;
            ac.lastSeen = now;
            if (!m.callsign.empty()) { ac.callsign = m.callsign; }
            if (m.hasAlt) { ac.hasAlt = true; ac.altitude = m.altitude; }
            if (m.hasSquawk) { ac.hasSquawk = true; ac.squawk = m.squawk; }
            if (m.df == 17 || m.df == 18 || m.df == 4 || m.df == 5 || m.df == 20 || m.df == 21) { ac.onGround = m.onGround; }
            if (m.hasVel) { ac.hasVel = true; ac.gs = m.gs; }
            if (m.hasTrack) { ac.track = m.track; }
            if (m.hasVr) { ac.hasVr = true; ac.vr = m.vr; }
            if (m.hasCpr) {
                if (m.cprOdd) { ac.oddLat = m.cprLat; ac.oddLon = m.cprLon; ac.oddTime = now; ac.oddSurface = m.surface; }
                else { ac.evenLat = m.cprLat; ac.evenLon = m.cprLon; ac.evenTime = now; ac.evenSurface = m.surface; }
                double lat, lon;
                bool got = false, global = false;
                // global decoding of an airborne even/odd pair received within 10 s
                if (!m.surface && !ac.evenSurface && !ac.oddSurface && std::fabs(ac.evenTime - ac.oddTime) <= 10.0) {
                    if (cprGlobal(ac.evenLat, ac.evenLon, ac.oddLat, ac.oddLon, m.cprOdd, lat, lon)) {
                        got = true; global = true;
                        // reject jumps against a recent position (> ~100 NM)
                        if (ac.hasPos && now - ac.posTime < 60 && (std::fabs(lat - ac.lat) > 1.7 || std::fabs(lon - ac.lon) > 1.7 / std::max(0.05, std::cos(lat * M_PI / 180)))) { got = false; }
                    }
                }
                // local decoding relative to the aircraft's own recent position, or to the reference
                if (!got && ac.hasPos && ac.posGlobal && now - ac.posTime < 600) {
                    got = cprLocal(ac.lat, ac.lon, m.cprLat, m.cprLon, m.cprOdd, m.surface, lat, lon);
                    global = got;
                }
                if (!got && hasRef) {
                    if (cprLocal(refLat, refLon, m.cprLat, m.cprLon, m.cprOdd, m.surface, lat, lon)) {
                        // valid within 180 NM (airborne) / 45 NM (surface) of the reference
                        double lim = m.surface ? 0.75 : 3.0;
                        double dLon = std::fabs(lon - refLon) * std::cos(refLat * M_PI / 180);
                        got = std::fabs(lat - refLat) < lim && dLon < lim;
                    }
                }
                if (got) {
                    ac.hasPos = true; ac.lat = lat; ac.lon = lon; ac.posTime = now;
                    ac.posGlobal = ac.posGlobal || global;
                }
            }
            return ac;
        }

        double _fs = 0, step = 1;
        int box = 1, boxIdx = 0;
        float boxSum = 0;
        std::vector<float> boxBuf;
        double frac = 0;
        float prev = 0;
        uint64_t inCount = 0;
        std::vector<float> mag, win;
        std::set<uint32_t> known;
        bool hasRef = false;
        double refLat = 0, refLon = 0;
    };
}
