#pragma once
// ACARS (ARINC 618) receiver DSP, GUI independent, standard library only.
//
// Input: complex baseband at ACARS_RATE (24 kHz) with the AM carrier near 0 Hz.
// Chain: AM envelope -> DC removal -> mix 1800 Hz to 0 -> low pass -> one bit
// differential phase detector (2400 Hz tone = +pi/2 per bit, 1200 Hz = -pi/2) ->
// tone decisions at all 10 sample phases in parallel (no clock loop needed for
// bursts of < 1 s) -> differential decoding (MSK: data bit unchanged = 2400 Hz) ->
// SYN SYN SOH search (both polarities) -> characters (7 bit + odd parity, LSB first)
// -> ETX/ETB -> BCS (CRC-16, reflected 0x8408, init 0) with single byte correction
// via the parity check. Every phase/mapping stream may find the same message;
// candidates are collected and the best one per burst is reported once.
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <algorithm>
#include <functional>
#include <string>
#include <vector>

namespace acars {
    constexpr double ACARS_RATE = 24000.0;
    constexpr int SPB = 10; // samples per bit at 24 kHz / 2400 Bd

    struct Message {
        bool crcOk = false;
        int corrected = 0; // bits fixed via parity + CRC
        char mode = 0;
        std::string addr;   // 7 chars as sent, e.g. ".D-AIBC"
        char ack = 0;
        std::string label;  // 2 chars
        char blockId = 0;
        bool downlink = false;
        std::string msgNo;  // downlink only
        std::string flight; // downlink only
        std::string text;   // printable text
        int64_t endSample = 0;
    };

    // CRC-16/KERMIT step (ACARS BCS)
    inline uint16_t crcUpdate(uint16_t crc, uint8_t c) {
        crc ^= c;
        for (int b = 0; b < 8; b++) { crc = (crc & 1) ? (uint16_t)((crc >> 1) ^ 0x8408) : (uint16_t)(crc >> 1); }
        return crc;
    }
    inline uint16_t crc(const uint8_t* d, size_t n) {
        uint16_t c = 0;
        for (size_t i = 0; i < n; i++) { c = crcUpdate(c, d[i]); }
        return c;
    }
    inline bool oddParity(uint8_t b) {
        int n = 0;
        for (int i = 0; i < 8; i++) { n += (b >> i) & 1; }
        return n & 1;
    }
    inline uint8_t withParity(uint8_t c) {
        c &= 0x7F;
        return oddParity(c) ? c : (uint8_t)(c | 0x80);
    }

    // Registration without the leading padding dots
    inline std::string registration(const std::string& addr) {
        size_t p = addr.find_first_not_of('.');
        return p == std::string::npos ? std::string() : addr.substr(p);
    }

    inline std::string printableLabel(const std::string& l) {
        std::string s;
        for (char c : l) {
            if (c == 0x7F) { s += "DEL"; }
            else if ((unsigned char)c < 0x20) { s += '?'; }
            else { s += c; }
        }
        return s;
    }

    // Short meaning of common labels (ARINC 620, incomplete)
    inline const char* labelMeaning(const std::string& l) {
        struct E { const char* l; const char* m; };
        static const E tab[] = {
            { "_\x7f", "General response / no info (ack)" },
            { "H1", "Message to/from onboard terminal" },
            { "SA", "Media advisory" },
            { "Q0", "Link test" },
            { "QA", "OOOI: out / fuel" },
            { "QB", "OOOI: off" },
            { "QC", "OOOI: on" },
            { "QD", "OOOI: in / fuel" },
            { "QE", "OOOI: out / fuel / destination" },
            { "QF", "OOOI: off / destination" },
            { "5Z", "Airline designated downlink" },
            { "80", "Airline defined (position / OOOI)" },
            { "B6", "ADS-C (FANS)" },
            { "AA", "ATC communications (CPDLC, FANS)" },
            { "A6", "ADS-C request" },
            { "C1", "Uplink to cockpit printer" },
            { "RA", "Uplink to terminal / printer" },
            { "10", "Out of gate / departure" },
            { "SQ", "Squitter (ground station beacon)" },
            { "QQ", "Ack / free text" },
        };
        for (const E& e : tab) {
            if (l == e.l) { return e.m; }
        }
        return "";
    }

    // Parse the received characters (mode .. ETX/ETB, 7 bit) into a message
    inline void parseBody(const uint8_t* raw, size_t n, Message& m) {
        std::string d;
        for (size_t i = 0; i < n; i++) { d += (char)(raw[i] & 0x7F); }
        if (d.size() < 13) { return; }
        m.mode = d[0];
        m.addr = d.substr(1, 7);
        m.ack = d[8];
        m.label = d.substr(9, 2);
        m.blockId = d[11];
        std::string body;
        if (d[12] == 0x02 && d.size() > 14) { body = d.substr(13, d.size() - 14); }
        m.downlink = (m.blockId >= '0' && m.blockId <= '9');
        if (m.downlink && body.size() >= 10) {
            m.msgNo = body.substr(0, 4);
            m.flight = body.substr(4, 6);
            body = body.substr(10);
        }
        std::string t;
        for (char c : body) {
            if (c == '\r' || c == '\n') {
                if (!t.empty() && t.back() != ' ') { t += ' '; }
            }
            else if ((unsigned char)c < 0x20 || c == 0x7F) { t += '.'; }
            else { t += c; }
        }
        m.text = t;
        auto clean = [](std::string& s) {
            for (char& c : s) {
                if ((unsigned char)c < 0x20 || c == 0x7F) { c = '.'; }
            }
        };
        clean(m.addr);
        clean(m.msgNo);
        clean(m.flight);
        while (!m.flight.empty() && m.flight.back() == ' ') { m.flight.pop_back(); }
    }

    // Build the on-air bytes of a message (used by tests / synthesis)
    inline std::vector<uint8_t> buildFrame(char mode, const std::string& addr7, char ack, const std::string& label,
                                           char bid, const std::string& text, int preKeyBits = 128) {
        std::vector<uint8_t> body;
        body.push_back(withParity((uint8_t)mode));
        for (int i = 0; i < 7; i++) { body.push_back(withParity(i < (int)addr7.size() ? (uint8_t)addr7[i] : '.')); }
        body.push_back(withParity((uint8_t)ack));
        body.push_back(withParity((uint8_t)label[0]));
        body.push_back(withParity((uint8_t)label[1]));
        body.push_back(withParity((uint8_t)bid));
        if (!text.empty()) {
            body.push_back(withParity(0x02));
            for (char c : text) { body.push_back(withParity((uint8_t)c)); }
        }
        body.push_back(withParity(0x03));
        uint16_t c = crc(body.data(), body.size());
        std::vector<uint8_t> out;
        for (int i = 0; i < preKeyBits / 8; i++) { out.push_back(0xFF); }
        out.push_back(withParity('+'));
        out.push_back(withParity('*'));
        out.push_back(0x16);
        out.push_back(0x16);
        out.push_back(0x01);
        out.insert(out.end(), body.begin(), body.end());
        out.push_back((uint8_t)(c & 0xFF));
        out.push_back((uint8_t)(c >> 8));
        out.push_back(0x7F);
        return out;
    }

    // Data bytes (LSB first) -> MSK audio (1800 +- 600 Hz, continuous phase) at rate fs.
    // A data bit equal to the previous one is sent as 2400 Hz, a change as 1200 Hz.
    inline std::vector<float> mskAudio(const std::vector<uint8_t>& bytes, double fs) {
        std::vector<float> a;
        double phase = 0, t = 0, tb = 1.0 / 2400.0;
        int prev = 1;
        size_t nb = bytes.size() * 8;
        size_t nsamp = (size_t)(nb * tb * fs);
        a.reserve(nsamp);
        for (size_t i = 0; i < nsamp; i++) {
            size_t k = (size_t)(t / tb);
            if (k >= nb) { break; }
            int bit = (bytes[k / 8] >> (k % 8)) & 1;
            int pb = k ? ((bytes[(k - 1) / 8] >> ((k - 1) % 8)) & 1) : prev;
            double f = (bit == pb) ? 2400.0 : 1200.0;
            phase += 2.0 * M_PI * f / fs;
            a.push_back((float)std::sin(phase));
            t += 1.0 / fs;
        }
        return a;
    }

    // Character level state machine fed with tone decisions of one sample phase
    class BitStream {
    public:
        std::function<void(const std::vector<uint8_t>&, int64_t)> onFrame; // raw bytes mode..BCS, end sample

        void pushTone(int tone, int64_t sampleIdx) {
            // differential decoding: 2400 Hz (tone 1) = same bit as before
            int bit = tone ? prevBit : !prevBit;
            prevBit = bit;
            if (state == HUNT) {
                reg = (reg >> 1) | ((uint32_t)bit << 23);
                if (reg == 0x011616u) { start(false); }
                else if (reg == 0xFEE9E9u) { start(true); }
                return;
            }
            cur |= (uint8_t)((bit ^ (invert ? 1 : 0)) << nbits);
            if (++nbits < 8) { return; }
            uint8_t b = cur;
            cur = 0;
            nbits = 0;
            bytes.push_back(b);
            if (state == DATA) {
                uint8_t c = b & 0x7F;
                if (!oddParity(b)) { parityErr++; }
                if (bytes.size() <= 12 && parityErr > 1) { reset(); return; }
                if (parityErr > 4 || bytes.size() > 250) { emit(sampleIdx); return; }
                if (bytes.size() >= 13 && (c == 0x03 || c == 0x17)) {
                    state = BCS;
                    bcsLeft = 2;
                }
            }
            else if (state == BCS) {
                if (--bcsLeft == 0) { emit(sampleIdx); }
            }
        }

    private:
        enum State { HUNT, DATA, BCS };
        void start(bool inv) {
            state = DATA;
            invert = inv;
            bytes.clear();
            cur = 0;
            nbits = 0;
            parityErr = 0;
        }
        void reset() {
            state = HUNT;
            reg = 0;
            bytes.clear();
        }
        void emit(int64_t idx) {
            if (onFrame && bytes.size() >= 13) { onFrame(bytes, idx); }
            reset();
        }

        int prevBit = 0;
        uint32_t reg = 0;
        State state = HUNT;
        bool invert = false;
        std::vector<uint8_t> bytes;
        uint8_t cur = 0;
        int nbits = 0;
        int parityErr = 0;
        int bcsLeft = 0;
    };

    // Turn a raw frame (mode..ETX + 2 BCS bytes, possibly truncated) into a message.
    // Returns quality: 2 = CRC ok, 1 = corrected, 0 = bad
    inline Message evaluateFrame(std::vector<uint8_t> f) {
        Message m;
        if (f.size() >= 15) {
            size_t n = f.size();
            bool ended = ((f[n - 3] & 0x7F) == 0x03 || (f[n - 3] & 0x7F) == 0x17);
            if (ended) {
                if (crc(f.data(), n) == 0) { m.crcOk = true; }
                else {
                    // single byte error: the byte with bad parity
                    int bad = -1, cnt = 0;
                    for (size_t i = 0; i < n - 2; i++) {
                        if (!oddParity(f[i])) { bad = (int)i; cnt++; }
                    }
                    if (cnt == 1) {
                        for (int b = 0; b < 8 && !m.crcOk; b++) {
                            f[bad] ^= (uint8_t)(1 << b);
                            if (crc(f.data(), n) == 0) { m.crcOk = true; m.corrected = 1; }
                            else { f[bad] ^= (uint8_t)(1 << b); }
                        }
                    }
                }
                parseBody(f.data(), n - 2, m);
                return m;
            }
        }
        parseBody(f.data(), f.size(), m);
        return m;
    }

    // AM + MSK demodulator, complex input at 24 kHz
    class Receiver {
    public:
        std::function<void(const Message&)> onMessage;

        Receiver() {
            // low pass for the 1800 Hz mixed baseband: cutoff 1500 Hz, 63 taps, Blackman
            const int N = 63;
            lpf.resize(N);
            double fc = 1500.0 / ACARS_RATE, sum = 0;
            for (int i = 0; i < N; i++) {
                double x = i - (N - 1) / 2.0;
                double s = x == 0 ? 2 * fc : std::sin(2 * M_PI * fc * x) / (M_PI * x);
                double w = 0.42 - 0.5 * std::cos(2 * M_PI * i / (N - 1)) + 0.08 * std::cos(4 * M_PI * i / (N - 1));
                lpf[i] = (float)(s * w);
                sum += s * w;
            }
            for (auto& v : lpf) { v = (float)(v / sum); }
            hist.assign(2 * N, std::complex<float>(0, 0));
            delay.assign(SPB, std::complex<float>(0, 0));
            for (int p = 0; p < 2 * SPB; p++) {
                streams[p].onFrame = [this](const std::vector<uint8_t>& f, int64_t idx) { candidate(f, idx); };
            }
        }

        void process(const std::complex<float>* in, size_t n) {
            const int N = (int)lpf.size();
            const std::complex<float> rot = std::polar(1.0f, (float)(-2.0 * M_PI * 1800.0 / ACARS_RATE));
            for (size_t i = 0; i < n; i++) {
                float env = std::abs(in[i]);
                dc += (env - dc) * 0.002f;
                float a = env - dc;
                std::complex<float> z = a * lo;
                lo *= rot;
                if ((sampleCount & 1023) == 0) { lo /= std::abs(lo); }
                // FIR via doubled history buffer
                hist[hpos] = z;
                hist[hpos + N] = z;
                hpos = (hpos + 1) % N;
                std::complex<float> y(0, 0);
                const std::complex<float>* h = &hist[hpos];
                for (int k = 0; k < N; k++) { y += h[k] * lpf[N - 1 - k]; }
                // one bit differential phase
                std::complex<float> w = y * std::conj(delay[dpos]);
                delay[dpos] = y;
                dpos = (dpos + 1) % SPB;
                int tone = w.imag() > 0 ? 1 : 0;
                int ph = (int)(sampleCount % SPB);
                streams[ph].pushTone(tone, sampleCount);
                streams[SPB + ph].pushTone(!tone, sampleCount); // mapping hedge
                sampleCount++;
                if (!groups.empty() && sampleCount > groups.front().deadline) { finishGroup(); }
            }
        }

        // report everything still pending (end of a recording)
        void flush() {
            while (!groups.empty()) { finishGroup(); }
        }

        uint64_t framesOk() const { return ok; }
        uint64_t framesBad() const { return bad; }
        void resetStats() { ok = 0; bad = 0; }

    private:
        struct Group {
            int64_t start, deadline;
            bool emitted = false;
            Message best;
            int bestQ = -1;
        };

        void deliver(const Message& m) {
            if (m.crcOk) { ok++; }
            else { bad++; }
            if (onMessage) { onMessage(m); }
        }

        void candidate(const std::vector<uint8_t>& f, int64_t idx) {
            Message m = evaluateFrame(f);
            m.endSample = idx;
            // all streams that see a burst sync on the same SYN SYN SOH (+-1 bit)
            int64_t start = idx - (int64_t)f.size() * 8 * SPB;
            Group* g = nullptr;
            for (auto& gr : groups) {
                if (std::llabs(gr.start - start) <= 3 * SPB) { g = &gr; break; }
            }
            if (!g) {
                Group ng;
                ng.start = start;
                ng.deadline = start + 260 * 8 * SPB; // every stream has finished by then
                groups.push_back(ng);
                g = &groups.back();
            }
            if (g->emitted) { return; }
            if (m.crcOk) {
                g->emitted = true;
                deliver(m);
                return;
            }
            int q = (int)m.text.size() + (m.addr.empty() ? 0 : 20);
            if (q > g->bestQ) {
                g->bestQ = q;
                g->best = m;
            }
        }

        void finishGroup() {
            Group g = groups.front();
            groups.erase(groups.begin());
            if (!g.emitted && g.bestQ >= 0) { deliver(g.best); }
        }

        std::vector<float> lpf;
        std::vector<std::complex<float>> hist;
        int hpos = 0;
        std::vector<std::complex<float>> delay;
        int dpos = 0;
        std::complex<float> lo{ 1.0f, 0.0f };
        float dc = 0;
        int64_t sampleCount = 0;
        BitStream streams[2 * SPB];
        std::vector<Group> groups;
        uint64_t ok = 0, bad = 0;
    };

    // One line summary of a message
    inline std::string formatMessage(const Message& m) {
        std::string s = m.crcOk ? (m.corrected ? "[CRC fixed] " : "[CRC ok] ") : "[CRC bad] ";
        s += m.addr + " " + printableLabel(m.label);
        s += " blk ";
        s += (m.blockId >= 0x20 && m.blockId < 0x7F) ? m.blockId : '?';
        if (!m.flight.empty()) { s += " flt " + m.flight; }
        if (!m.msgNo.empty()) { s += " msg " + m.msgNo; }
        if (!m.text.empty()) { s += ": " + m.text; }
        return s;
    }
}
