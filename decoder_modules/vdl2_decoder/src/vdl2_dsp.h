#pragma once
// VDL Mode 2 receiver: D8PSK demodulator, burst decoder (header FEC, descrambler,
// Reed-Solomon (255,249), deinterleaver), HDLC/AVLC framing and ACARS-over-AVLC parsing.
// Only the C++ standard library is used, so the same code runs in the SDR++ module and
// in the offline decoder (offline.h).
//
// Protocol parameters follow ICAO Annex 10 Vol. III / ETSI EN 301 841-1; constants
// (preamble phases, header parity matrix, RS field/generator, interleaver layout, scrambler seed)
// were checked against dumpvdl2 by Tomasz Lemiech (GPLv3). The code itself is written from scratch.

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstring>
#include <functional>
#include <string>
#include <vector>

namespace vdl2 {

static constexpr double SYMBOL_RATE = 10500.0;
static constexpr int SPS = 10;                         // samples per symbol in the receiver
static constexpr double SAMPLE_RATE = SYMBOL_RATE * SPS; // 105 kS/s
static constexpr int PREAMBLE_SYMS = 16;
static constexpr int HEADER_BITS = 25;                 // 3 reserved + 17 length + 5 FEC
static constexpr int RS_N = 255, RS_K = 249, RS_P = 6;
static constexpr uint16_t SCRAMBLER_SEED = 0x6959;
static constexpr uint32_t MAX_LEN_BITS = 0x3FFF;       // reject longer transmissions
static constexpr uint32_t MAX_LEN_BITS_CORRECTED = 0x1FFF;

// Absolute phase of each preamble (synchronisation) symbol in units of pi/4, relative to the first one
static const int PREAMBLE_PHASE[PREAMBLE_SYMS] = { 0, 3, 5, 1, 1, 2, 0, 4, 5, 4, 6, 3, 1, 6, 5, 0 };
// phase change (in pi/4) -> 3 bits (first transmitted bit is the MSB)
static const uint8_t GRAY[8] = { 0, 1, 3, 2, 6, 7, 5, 4 };

namespace detail {

inline uint32_t reverseBits(uint32_t v, int n) {
    uint32_t r = 0;
    for (int i = 0; i < n; i++) { r = (r << 1) | ((v >> i) & 1u); }
    return r;
}

inline int parity32(uint32_t v) {
    v ^= v >> 16; v ^= v >> 8; v ^= v >> 4; v ^= v >> 2; v ^= v >> 1;
    return (int)(v & 1u);
}

// ---------------------------------------------------------------- header (25,20) block code
// Rows of the parity check matrix, bit 24 = first transmitted header bit.
static const uint32_t HDR_H[5] = {
    0b0000000011111111111110000u,
    0b0011111100001111111101000u,
    0b1100011100110000111100100u,
    0b1101101101010011001100010u,
    0b0110100111100101010100001u
};

inline uint32_t headerSyndrome(uint32_t w) {
    uint32_t s = 0;
    for (int i = 0; i < 5; i++) { s = (s << 1) | (uint32_t)parity32(w & HDR_H[i]); }
    return s;
}

// Builds the 25 bit header word for a transmission length in bits
inline uint32_t headerEncode(uint32_t lenBits) {
    uint32_t w = (reverseBits(lenBits & 0x1FFFF, 17) << 5);
    for (int i = 0; i < 5; i++) {
        if (parity32(w & HDR_H[i])) { w |= 1u << (4 - i); }
    }
    return w;
}

// Corrects a single bit error among the 22 non-reserved bits. Returns false when uncorrectable.
inline bool headerDecode(uint32_t w, uint32_t& lenBits, bool& corrected) {
    w &= (1u << 22) - 1; // the reserved symbol is always 0, ignore what was received
    uint32_t s = headerSyndrome(w);
    corrected = false;
    if (s != 0) {
        int pos = -1;
        for (int b = 0; b < 22; b++) {
            if (headerSyndrome(1u << b) == s) { pos = b; break; }
        }
        if (pos < 0) { return false; }
        w ^= 1u << pos;
        corrected = true;
    }
    lenBits = reverseBits((w >> 5) & 0x1FFFF, 17);
    return true;
}

// ---------------------------------------------------------------- scrambler x^15 + x + 1
struct Scrambler {
    uint16_t lfsr = SCRAMBLER_SEED;
    uint8_t next() {
        uint8_t b = (uint8_t)((lfsr ^ (lfsr >> 14)) & 1u);
        lfsr = (uint16_t)((lfsr >> 1) | (b << 14));
        return b;
    }
};

// ---------------------------------------------------------------- Reed-Solomon (255,249) GF(256)
// Field polynomial x^8+x^7+x^2+x+1 (0x187), generator roots alpha^120 .. alpha^125.
// Codeword layout: c[0] is the highest power coefficient, c[249..254] are the parity octets.
class RS {
public:
    static const RS& get() {
        static const RS rs;
        return rs;
    }

    uint8_t mul(uint8_t a, uint8_t b) const {
        if (!a || !b) { return 0; }
        return exp_[log_[a] + log_[b]];
    }
    uint8_t div(uint8_t a, uint8_t b) const {
        if (!a) { return 0; }
        return exp_[(log_[a] + 255 - log_[b]) % 255];
    }
    uint8_t pow(int e) const { return exp_[((e % 255) + 255) % 255]; }

    // Computes the 6 parity octets of block[0..248] into block[249..254]
    void encode(uint8_t* block) const {
        uint8_t rem[RS_P] = { 0 };
        for (int i = 0; i < RS_K; i++) {
            uint8_t fb = block[i] ^ rem[0];
            for (int j = 0; j < RS_P - 1; j++) { rem[j] = rem[j + 1] ^ mul(fb, gen_[j + 1]); }
            rem[RS_P - 1] = mul(fb, gen_[RS_P]);
        }
        memcpy(block + RS_K, rem, RS_P);
    }

    // Errors-and-erasures decoder. Returns number of corrected symbols (erasures included), -1 if uncorrectable.
    int decode(uint8_t* c, const int* erasures, int nEras) const {
        uint8_t S[RS_P];
        bool allZero = true;
        for (int j = 0; j < RS_P; j++) {
            uint8_t root = pow(FCR + j), s = 0;
            for (int i = 0; i < RS_N; i++) { s = mul(s, root) ^ c[i]; }
            S[j] = s;
            if (s) { allZero = false; }
        }
        if (allZero) { return 0; }
        if (nEras > RS_P) { return -1; }

        // Erasure locator, then Berlekamp-Massey continued from it
        uint8_t lambda[RS_P + 1] = { 1 }, B[RS_P + 1], T[RS_P + 1];
        for (int k = 0; k < nEras; k++) {
            uint8_t X = pow(RS_N - 1 - erasures[k]);
            for (int i = RS_P; i > 0; i--) { lambda[i] ^= mul(X, lambda[i - 1]); }
        }
        memcpy(B, lambda, sizeof(B));
        int L = nEras;
        for (int r = nEras + 1; r <= RS_P; r++) {
            uint8_t d = 0;
            for (int i = 0; i < r; i++) { d ^= mul(lambda[i], S[r - 1 - i]); }
            // B <- x * B
            for (int i = RS_P; i > 0; i--) { B[i] = B[i - 1]; }
            B[0] = 0;
            if (d) {
                for (int i = 0; i <= RS_P; i++) { T[i] = lambda[i] ^ mul(d, B[i]); }
                if (2 * L <= r + nEras - 1) {
                    L = r + nEras - L;
                    for (int i = 0; i <= RS_P; i++) { B[i] = div(lambda[i], d); }
                }
                memcpy(lambda, T, sizeof(T));
            }
        }
        int deg = 0;
        for (int i = 0; i <= RS_P; i++) { if (lambda[i]) { deg = i; } }
        if (deg == 0 || 2 * (deg - nEras) + nEras > RS_P) { return -1; }

        // Chien search
        int pos[RS_P], nRoots = 0;
        for (int i = 0; i < RS_N && nRoots <= deg; i++) {
            uint8_t xinv = pow(-(RS_N - 1 - i)), v = 0;
            for (int k = deg; k >= 0; k--) { v = mul(v, xinv) ^ lambda[k]; }
            if (!v) {
                if (nRoots == RS_P) { return -1; }
                pos[nRoots++] = i;
            }
        }
        if (nRoots != deg) { return -1; }

        // Omega = S * lambda mod x^6
        uint8_t omega[RS_P] = { 0 };
        for (int i = 0; i < RS_P; i++) {
            for (int k = 0; k <= i; k++) { omega[i] ^= mul(lambda[k], S[i - k]); }
        }
        // Forney: e = X^(1-FCR) * Omega(X^-1) / Lambda'(X^-1)
        for (int n = 0; n < nRoots; n++) {
            int e = RS_N - 1 - pos[n];
            uint8_t xinv = pow(-e), num = 0, den = 0;
            for (int k = RS_P - 1; k >= 0; k--) { num = mul(num, xinv) ^ omega[k]; }
            for (int k = 1; k <= deg; k += 2) { den ^= mul(lambda[k], pow(-e * (k - 1))); }
            if (!den) { return -1; }
            c[pos[n]] ^= mul(div(num, den), pow(e * (1 - FCR)));
        }
        return nRoots;
    }

private:
    static constexpr int FCR = 120;
    RS() {
        int x = 1;
        for (int i = 0; i < 255; i++) {
            exp_[i] = exp_[i + 255] = (uint8_t)x;
            log_[x] = i;
            x <<= 1;
            if (x & 0x100) { x ^= 0x187; }
        }
        log_[0] = 0;
        // g(x) = prod (x - alpha^(FCR+i)), gen_[0] is the x^6 coefficient
        uint8_t g[RS_P + 1] = { 1 };
        int deg = 0;
        for (int i = 0; i < RS_P; i++) {
            uint8_t r = pow(FCR + i);
            uint8_t ng[RS_P + 1] = { 0 };
            for (int k = 0; k <= deg; k++) {
                ng[k] ^= g[k];
                ng[k + 1] ^= mul(g[k], r);
            }
            deg++;
            memcpy(g, ng, sizeof(g));
        }
        memcpy(gen_, g, sizeof(g));
    }
    uint8_t exp_[512];
    int log_[256];
    uint8_t gen_[RS_P + 1];
};

// ---------------------------------------------------------------- interleaver layout
// Octets are written column by column into `rows` RS blocks starting at column `offset`;
// the last row holds only (len % width) columns when the length is not a multiple of width.
// Returns the (row, column) of every octet in transmission order, empty if the layout is impossible.
inline std::vector<std::pair<int, int>> interleaveOrder(int len, int rows, int width, int offset) {
    std::vector<std::pair<int, int>> out;
    if (len <= 0 || rows <= 0 || width <= 0) { return out; }
    int lastRow = len % width;
    if (lastRow == 0) { lastRow = width; }
    if (len > rows * width || len - lastRow != (rows - 1) * width) { return out; }
    out.reserve(len);
    int row = 0, col = 0;
    for (int i = 0; i < len; i++) {
        if (row == rows - 1 && col >= lastRow) { row = 0; col++; }
        out.push_back({ row, offset + col });
        if (++row == rows) { row = 0; col++; }
    }
    return out;
}

inline int fecOctets(int lastBlockLen) {
    if (lastBlockLen < 3) { return 0; }
    if (lastBlockLen < 31) { return 2; }
    if (lastBlockLen < 68) { return 4; }
    return 6;
}

struct BlockLayout {
    int dataOctets = 0, blocks = 0, lastLen = 0, fecTotal = 0, fecRows = 0, lastFec = 0;
};

inline BlockLayout blockLayout(uint32_t lenBits) {
    BlockLayout l;
    l.dataOctets = (int)((lenBits + 7) / 8);
    l.blocks = l.dataOctets / RS_K;
    l.fecTotal = l.blocks * RS_P;
    l.lastLen = l.dataOctets % RS_K;
    if (l.lastLen) { l.blocks++; }
    l.fecTotal += fecOctets(l.lastLen);
    if (!l.lastLen) { l.lastLen = RS_K; }
    l.lastFec = fecOctets(l.lastLen);
    l.fecRows = l.lastFec ? l.blocks : l.blocks - 1;
    return l;
}

// ---------------------------------------------------------------- CRC-16 (HDLC FCS)
inline uint16_t crc16(const uint8_t* d, size_t n, uint16_t crc = 0xFFFF) {
    for (size_t i = 0; i < n; i++) {
        crc ^= d[i];
        for (int b = 0; b < 8; b++) { crc = (crc & 1) ? (uint16_t)((crc >> 1) ^ 0x8408) : (uint16_t)(crc >> 1); }
    }
    return crc;
}
static constexpr uint16_t GOOD_FCS = 0xF0B8;

// ---------------------------------------------------------------- AVLC addresses
inline uint32_t parseAddr(const uint8_t* b) {
    uint32_t v = 0;
    for (int i = 0; i < 4; i++) { v |= (uint32_t)((b[i] >> 1) & 0x7F) << (7 * i); }
    return reverseBits(v, 28);
}

inline void buildAddr(uint32_t addr28, bool last, uint8_t* b) {
    uint32_t v = reverseBits(addr28 & 0x0FFFFFFF, 28);
    for (int i = 0; i < 4; i++) { b[i] = (uint8_t)(((v >> (7 * i)) & 0x7F) << 1); }
    if (last) { b[3] |= 1; }
}

inline std::string printable(const std::string& s) {
    std::string o;
    for (char c : s) {
        unsigned char u = (unsigned char)c & 0x7F;
        if (u == '\r' || u == '\n') { o += ' '; }
        else if (u >= 0x20 && u < 0x7F) { o += (char)u; }
    }
    // collapse multiple blanks
    std::string r;
    for (char c : o) { if (!(c == ' ' && !r.empty() && r.back() == ' ')) { r += c; } }
    while (!r.empty() && r.back() == ' ') { r.pop_back(); }
    return r;
}

} // namespace detail

// Address types (3 bit field of the 28 bit AVLC address)
enum AddrType { ADDR_AIRCRAFT = 1, ADDR_GS_ADM = 4, ADDR_GS_DEL = 5, ADDR_ALL = 7 };

struct Frame {
    uint32_t src = 0, dst = 0;   // 24 bit addresses
    int srcType = 0, dstType = 0;
    bool onGround = false;        // A/G bit (destination status)
    bool response = false;        // C/R bit (source status)
    uint8_t ctrl = 0;
    std::string type;             // "I", "S RR", "U XID" ...
    std::string payloadType;      // "ACARS", "X.25", "XID", ""
    // ACARS fields (payloadType == "ACARS")
    char mode = 0;
    std::string reg, label, blockId, msgNo, flight, text;
    std::vector<uint8_t> raw;     // complete frame incl. FCS
    int rsCorrected = 0;          // octets corrected in the burst this frame came from
    bool headerCorrected = false;

    bool srcIsGround() const { return srcType == ADDR_GS_ADM || srcType == ADDR_GS_DEL; }
    bool dstIsGround() const { return dstType == ADDR_GS_ADM || dstType == ADDR_GS_DEL; }
};

inline std::string addrString(uint32_t a, int type) {
    char buf[24];
    if (type == ADDR_ALL && a == 0xFFFFFF) { return "ALL"; }
    if (type == ADDR_GS_ADM || type == ADDR_GS_DEL) { snprintf(buf, sizeof(buf), "GS %06X", a); }
    else { snprintf(buf, sizeof(buf), "%06X", a); }
    return buf;
}

// Parses an AVLC frame (unstuffed octets including FCS). Returns false on bad FCS / too short.
inline bool parseAvlc(const uint8_t* buf, size_t len, Frame& f) {
    if (len < 11) { return false; }
    if (detail::crc16(buf, len) != detail::GOOD_FCS) { return false; }
    f.raw.assign(buf, buf + len);
    len -= 2;
    uint32_t d = detail::parseAddr(buf), s = detail::parseAddr(buf + 4);
    f.dst = d & 0xFFFFFF; f.dstType = (d >> 24) & 7; f.onGround = (d >> 27) & 1;
    f.src = s & 0xFFFFFF; f.srcType = (s >> 24) & 7; f.response = (s >> 27) & 1;
    f.ctrl = buf[8];
    const uint8_t* p = buf + 9;
    size_t n = len - 9;
    if ((f.ctrl & 1) == 0) {
        f.type = "I";
        if (n > 3 && p[0] == 0xFF && p[1] == 0xFF && p[2] == 0x01) {
            f.payloadType = "ACARS";
            const uint8_t* a = p + 3;
            size_t an = n - 3;
            std::string s7;
            for (size_t i = 0; i < an; i++) { s7 += (char)(a[i] & 0x7F); }
            size_t k = 0;
            if (k < s7.size() && s7[k] == 0x01) { k++; } // SOH
            if (s7.size() >= k + 12) {
                f.mode = s7[k];
                f.reg = detail::printable(s7.substr(k + 1, 7));
                while (!f.reg.empty() && f.reg[0] == '.') { f.reg.erase(0, 1); }
                f.label = detail::printable(s7.substr(k + 9, 2));
                f.blockId = detail::printable(s7.substr(k + 11, 1));
                size_t t = k + 12;
                if (t < s7.size() && s7[t] == 0x02) {
                    t++;
                    size_t end = s7.find_first_of("\x03\x17", t);
                    std::string body = s7.substr(t, end == std::string::npos ? std::string::npos : end - t);
                    // downlinks (aircraft source) start with message number (4) and flight id (6)
                    if (f.srcType == ADDR_AIRCRAFT && body.size() >= 10) {
                        f.msgNo = detail::printable(body.substr(0, 4));
                        f.flight = detail::printable(body.substr(4, 6));
                        body = body.substr(10);
                    }
                    f.text = detail::printable(body);
                }
            }
        }
        else {
            f.payloadType = "X.25";
        }
    }
    else if ((f.ctrl & 3) == 1) {
        static const char* sn[4] = { "S RR", "S RNR", "S REJ", "S SREJ" };
        f.type = sn[(f.ctrl >> 2) & 3];
    }
    else {
        int m = (f.ctrl >> 2) & 0x3B;
        switch (m) {
        case 0x00: f.type = "U UI"; break;
        case 0x03: f.type = "U DM"; break;
        case 0x10: f.type = "U DISC"; break;
        case 0x18: f.type = "U UA"; break;
        case 0x21: f.type = "U FRMR"; break;
        case 0x2B: f.type = "U XID"; f.payloadType = "XID"; break;
        case 0x38: f.type = "U TEST"; break;
        default: {
            char b[16];
            snprintf(b, sizeof(b), "U 0x%02X", m);
            f.type = b;
        }
        }
    }
    return true;
}

// Splits a bit stream (HDLC, flags 0x7E, zero insertion, octets LSB first) into frames
inline std::vector<std::vector<uint8_t>> hdlcFrames(const std::vector<uint8_t>& bits) {
    std::vector<std::vector<uint8_t>> frames;
    std::vector<uint8_t> fb;
    int ones = 0;
    bool inFrame = false;
    for (uint8_t b : bits) {
        if (b) {
            if (++ones > 6) { inFrame = false; fb.clear(); continue; } // abort
            fb.push_back(1);
            continue;
        }
        if (ones == 6) { // flag 01111110
            if (inFrame && fb.size() >= 7) {
                fb.resize(fb.size() - 7);
                if (fb.size() >= 8 * 11 && fb.size() % 8 == 0) {
                    std::vector<uint8_t> f(fb.size() / 8, 0);
                    for (size_t i = 0; i < fb.size(); i++) { f[i / 8] |= (uint8_t)(fb[i] << (i % 8)); }
                    frames.push_back(std::move(f));
                }
            }
            inFrame = true;
            fb.clear();
        }
        else if (ones != 5) { // else: stuffed zero, drop it
            fb.push_back(0);
        }
        ones = 0;
    }
    return frames;
}

// ---------------------------------------------------------------- burst decoding
struct BurstResult {
    bool headerOk = false, headerCorrected = false, rsOk = false;
    uint32_t lenBits = 0;
    int rsCorrected = 0;
    std::vector<std::vector<uint8_t>> frames; // HDLC frames (CRC not checked yet)
};

// Decodes the payload bits (descrambled, after the 25 header bits) of a burst
inline bool decodePayload(const uint8_t* bits, size_t nbits, uint32_t lenBits, BurstResult& res) {
    detail::BlockLayout L = detail::blockLayout(lenBits);
    if (L.fecTotal == 0) { return false; }
    size_t need = 8 * (size_t)(L.dataOctets + L.fecTotal);
    if (nbits < need) { return false; }
    std::vector<uint8_t> data(L.dataOctets + L.fecTotal, 0);
    for (size_t i = 0; i < need; i++) { data[i / 8] |= (uint8_t)((bits[i] & 1) << (i % 8)); }

    std::vector<uint8_t> tab((size_t)L.blocks * RS_N, 0);
    auto ord = detail::interleaveOrder(L.dataOctets, L.blocks, RS_K, 0);
    if (ord.empty()) { return false; }
    for (int i = 0; i < L.dataOctets; i++) { tab[ord[i].first * RS_N + ord[i].second] = data[i]; }
    if (L.fecRows > 0) {
        auto ford = detail::interleaveOrder(L.fecTotal, L.fecRows, RS_P, RS_K);
        if (ford.empty()) { return false; }
        for (int i = 0; i < L.fecTotal; i++) { tab[ford[i].first * RS_N + ford[i].second] = data[L.dataOctets + i]; }
    }

    const detail::RS& rs = detail::RS::get();
    std::vector<uint8_t> out;
    out.reserve(L.dataOctets);
    for (int r = 0; r < L.blocks; r++) {
        uint8_t* blk = &tab[(size_t)r * RS_N];
        int nf = (r == L.blocks - 1) ? L.lastFec : RS_P;
        if (nf > 0) {
            int er[RS_P], ne = 0;
            for (int k = RS_K + nf; k < RS_N; k++) { er[ne++] = k; }
            int c = rs.decode(blk, er, ne);
            if (c < 0) { return false; }
            res.rsCorrected += c - ne > 0 ? c - ne : 0;
        }
        int dl = (r == L.blocks - 1) ? L.lastLen : RS_K;
        out.insert(out.end(), blk, blk + dl);
    }
    res.rsOk = true;
    std::vector<uint8_t> hb;
    hb.reserve(lenBits);
    for (uint32_t i = 0; i < lenBits; i++) { hb.push_back((out[i / 8] >> (i % 8)) & 1); }
    res.frames = hdlcFrames(hb);
    return true;
}

// ---------------------------------------------------------------- transmitter (tests / self check)
namespace tx {

inline std::vector<uint8_t> avlcFrame(uint32_t dst28, uint32_t src28, uint8_t ctrl, const std::vector<uint8_t>& info) {
    std::vector<uint8_t> f(9);
    detail::buildAddr(dst28, false, &f[0]);
    detail::buildAddr(src28, true, &f[4]);
    f[8] = ctrl;
    f.insert(f.end(), info.begin(), info.end());
    uint16_t c = (uint16_t)~detail::crc16(f.data(), f.size());
    f.push_back((uint8_t)(c & 0xFF));
    f.push_back((uint8_t)(c >> 8));
    return f;
}

// Returns the transmitted symbol phases (units of pi/4, absolute) of a complete burst
inline std::vector<int> burstPhases(const std::vector<std::vector<uint8_t>>& frames, int rampSyms = 3) {
    // HDLC bit stream
    std::vector<uint8_t> hb;
    auto flag = [&]() { for (int i = 0; i < 8; i++) { hb.push_back((0x7E >> i) & 1); } };
    flag();
    for (auto& f : frames) {
        int ones = 0;
        for (uint8_t byte : f) {
            for (int i = 0; i < 8; i++) {
                uint8_t b = (byte >> i) & 1;
                hb.push_back(b);
                if (b) {
                    if (++ones == 5) { hb.push_back(0); ones = 0; }
                }
                else { ones = 0; }
            }
        }
        flag();
    }
    uint32_t lenBits = (uint32_t)hb.size();
    detail::BlockLayout L = detail::blockLayout(lenBits);
    std::vector<uint8_t> data(L.dataOctets, 0);
    for (size_t i = 0; i < hb.size(); i++) { data[i / 8] |= (uint8_t)(hb[i] << (i % 8)); }

    // RS blocks hold consecutive octets; transmission order is column-wise (interleaved)
    std::vector<uint8_t> tab((size_t)L.blocks * RS_N, 0);
    for (int i = 0; i < L.dataOctets; i++) { tab[(i / RS_K) * RS_N + i % RS_K] = data[i]; }
    for (int r = 0; r < L.blocks; r++) { detail::RS::get().encode(&tab[(size_t)r * RS_N]); }
    auto ord = detail::interleaveOrder(L.dataOctets, L.blocks, RS_K, 0);
    std::vector<uint8_t> txData;
    for (auto& p : ord) { txData.push_back(tab[p.first * RS_N + p.second]); }
    data.swap(txData);
    std::vector<uint8_t> fec;
    if (L.fecRows > 0) {
        auto ford = detail::interleaveOrder(L.fecTotal, L.fecRows, RS_P, RS_K);
        for (auto& p : ford) { fec.push_back(tab[p.first * RS_N + p.second]); }
    }

    std::vector<uint8_t> bits;
    uint32_t hw = detail::headerEncode(lenBits);
    for (int i = HEADER_BITS - 1; i >= 0; i--) { bits.push_back((hw >> i) & 1); }
    for (uint8_t o : data) { for (int i = 0; i < 8; i++) { bits.push_back((o >> i) & 1); } }
    for (uint8_t o : fec) { for (int i = 0; i < 8; i++) { bits.push_back((o >> i) & 1); } }
    detail::Scrambler sc;
    for (auto& b : bits) { b ^= sc.next(); }
    while (bits.size() % 3) { bits.push_back(0); }

    std::vector<int> ph;
    for (int i = 0; i < rampSyms; i++) { ph.push_back(0); }
    for (int i = 0; i < PREAMBLE_SYMS; i++) { ph.push_back(PREAMBLE_PHASE[i]); }
    int cur = PREAMBLE_PHASE[PREAMBLE_SYMS - 1];
    for (size_t i = 0; i < bits.size(); i += 3) {
        int v = (bits[i] << 2) | (bits[i + 1] << 1) | bits[i + 2];
        int idx = 0;
        while (GRAY[idx] != v) { idx++; }
        cur = (cur + idx) & 7;
        ph.push_back(cur);
    }
    for (int i = 0; i < 2; i++) { ph.push_back(cur); } // ramp down
    return ph;
}

} // namespace tx

// ---------------------------------------------------------------- receiver
// Input: complex baseband at SAMPLE_RATE (105 kS/s), signal centred.
class Receiver {
public:
    std::function<void(const Frame&)> onFrame;

    // statistics (monotonic)
    uint64_t syncs = 0, headersOk = 0, burstsOk = 0, burstsBad = 0, framesOk = 0, framesBad = 0, rsCorrected = 0;

    Receiver() {
        // 33 tap Hamming windowed low pass, cutoff 9 kHz
        const int N = 33;
        double fc = 9000.0 / SAMPLE_RATE, sum = 0;
        for (int i = 0; i < N; i++) {
            double m = i - (N - 1) / 2.0;
            double h = (m == 0) ? 2 * fc : sin(2 * M_PI * fc * m) / (M_PI * m);
            h *= 0.54 - 0.46 * cos(2 * M_PI * i / (N - 1));
            taps.push_back((float)h);
            sum += h;
        }
        for (auto& t : taps) { t = (float)(t / sum); }
        hist.assign(2 * N, 0);
        double mx = (PREAMBLE_SYMS - 1) / 2.0;
        lrDen = 0;
        for (int i = 0; i < PREAMBLE_SYMS; i++) { lrX[i] = (float)(i - mx); lrDen += lrX[i] * lrX[i]; }
        for (int i = 0; i < PREAMBLE_SYMS; i++) { prPhase[i] = (float)(wrap(PREAMBLE_PHASE[i] * M_PI / 4)); }
        ring.assign(RING, 0.0f);
    }

    void reset() {
        std::fill(hist.begin(), hist.end(), std::complex<float>(0));
        std::fill(ring.begin(), ring.end(), 0.0f);
        bursts.clear();
        m1 = m2 = 1e9f;
        sampleNo = 0;
        lastSync = -1000000;
    }

    void resetStats() { syncs = headersOk = burstsOk = burstsBad = framesOk = framesBad = rsCorrected = 0; }

    void process(const std::complex<float>* x, size_t n) {
        const int N = (int)taps.size();
        for (size_t k = 0; k < n; k++) {
            // FIR low pass via doubled history buffer
            hist[hpos] = hist[hpos + N] = x[k];
            hpos = (hpos + 1) % N;
            std::complex<float> y = 0;
            const std::complex<float>* h = &hist[hpos];
            for (int i = 0; i < N; i++) { y += h[i] * taps[i]; }
            sample(y);
        }
    }

private:
    struct Burst {
        int64_t nextSample;
        float theta;   // carrier phase estimate at the previous symbol (without modulation)
        float w;       // carrier phase advance per symbol (frequency offset)
        int absSym = 0; // absolute modulation phase of the previous symbol, units of pi/4
        uint32_t lenBits = 0;
        size_t needBits = HEADER_BITS;
        bool headerDone = false, headerCorrected = false;
        detail::Scrambler sc;
        std::vector<uint8_t> bits;
    };

    static float wrap(double p) {
        while (p > M_PI) { p -= 2 * M_PI; }
        while (p <= -M_PI) { p += 2 * M_PI; }
        return (float)p;
    }

    void sample(std::complex<float> y) {
        float phi = std::atan2(y.imag(), y.real());
        ringPos = (ringPos + 1) % RING;
        ring[ringPos] = phi;

        // Active bursts
        for (size_t i = 0; i < bursts.size();) {
            Burst& b = bursts[i];
            bool done = false;
            if (sampleNo == b.nextSample) {
                b.nextSample += SPS;
                done = symbol(b, phi);
            }
            if (done) { bursts.erase(bursts.begin() + i); }
            else { i++; }
        }

        // Preamble search: phase errors against the preamble pattern at symbol spacing,
        // with mean (carrier phase) and slope (frequency offset) removed by linear regression.
        float err[PREAMBLE_SYMS];
        float unwrap = 0, prev = 0, mean = 0;
        for (int i = 0; i < PREAMBLE_SYMS; i++) {
            int idx = (ringPos - (PREAMBLE_SYMS - 1 - i) * SPS + RING) % RING;
            float e = ring[idx] - prPhase[i];
            if (i > 0) {
                float d = e - prev;
                if (d > (float)M_PI) { unwrap -= 2 * (float)M_PI; }
                else if (d < -(float)M_PI) { unwrap += 2 * (float)M_PI; }
            }
            prev = e;
            err[i] = e + unwrap;
            mean += err[i];
        }
        mean /= PREAMBLE_SYMS;
        float slope = 0;
        for (int i = 0; i < PREAMBLE_SYMS; i++) { err[i] -= mean; slope += lrX[i] * err[i]; }
        slope /= lrDen;
        float m0 = 0;
        for (int i = 0; i < PREAMBLE_SYMS; i++) {
            float e = err[i] - slope * lrX[i];
            m0 += e * e;
        }
        // Sync at the local minimum of the error metric (previous sample)
        if (m1 < SYNC_THRESHOLD && m0 > m1 && m1 <= m2 && sampleNo - 1 - lastSync > 4 * SPS && bursts.size() < 8) {
            Burst b;
            // carrier phase at the last preamble symbol from the regression fit (its pattern phase is 0)
            b.theta = fit1;
            b.w = slope1;
            b.nextSample = sampleNo - 1 + SPS;
            b.bits.reserve(64);
            bursts.push_back(std::move(b));
            lastSync = sampleNo - 1;
            syncs++;
        }
        m2 = m1;
        m1 = m0;
        slope1 = slope;
        fit1 = wrap(ring[ringPos] - prPhase[PREAMBLE_SYMS - 1] - err[PREAMBLE_SYMS - 1] + slope * lrX[PREAMBLE_SYMS - 1]);
        sampleNo++;
    }

    // Returns true when the burst is finished (decoded or rejected)
    bool symbol(Burst& b, float phi) {
        // decision directed carrier tracking (2nd order loop), then differential decoding of the decisions
        b.theta += b.w;
        float d = wrap(phi - b.theta - b.absSym * (float)(M_PI / 4));
        float q = d / (float)(M_PI / 4);
        int idx = (int)std::lround(q);
        float e = (q - idx) * (float)(M_PI / 4);
        b.theta = wrap(b.theta + 0.25f * e);
        b.w += 0.02f * e;
        b.absSym = (b.absSym + idx + 8) & 7;
        uint8_t v = GRAY[(idx + 8) & 7];
        for (int i = 2; i >= 0; i--) { b.bits.push_back(((v >> i) & 1) ^ b.sc.next()); }
        if (b.bits.size() < b.needBits) { return false; }

        if (!b.headerDone) {
            uint32_t w = 0;
            for (int i = 0; i < HEADER_BITS; i++) { w = (w << 1) | b.bits[i]; }
            uint32_t len;
            bool corr;
            if (!detail::headerDecode(w, len, corr)) { return true; }
            if (len > (corr ? MAX_LEN_BITS_CORRECTED : MAX_LEN_BITS) || len < 8 * 11) { return true; }
            detail::BlockLayout L = detail::blockLayout(len);
            if (L.fecTotal == 0) { return true; }
            b.headerDone = true;
            b.headerCorrected = corr;
            b.lenBits = len;
            b.needBits = HEADER_BITS + 8 * (size_t)(L.dataOctets + L.fecTotal);
            headersOk++;
            return false;
        }

        BurstResult res;
        res.headerOk = true;
        res.headerCorrected = b.headerCorrected;
        if (!decodePayload(b.bits.data() + HEADER_BITS, b.bits.size() - HEADER_BITS, b.lenBits, res)) {
            // a clean header makes a real burst likely; a corrected one on noise is common
            if (!b.headerCorrected) { burstsBad++; }
            return true;
        }
        burstsOk++;
        rsCorrected += res.rsCorrected;
        for (auto& fb : res.frames) {
            Frame f;
            if (!parseAvlc(fb.data(), fb.size(), f)) { framesBad++; continue; }
            f.rsCorrected = res.rsCorrected;
            f.headerCorrected = res.headerCorrected;
            framesOk++;
            if (onFrame) { onFrame(f); }
        }
        return true;
    }

    static constexpr int RING = PREAMBLE_SYMS * SPS + 8;
    static constexpr float SYNC_THRESHOLD = 4.0f;

    std::vector<float> taps;
    std::vector<std::complex<float>> hist;
    int hpos = 0;
    std::vector<float> ring;
    int ringPos = 0;
    float prPhase[PREAMBLE_SYMS];
    float lrX[PREAMBLE_SYMS];
    float lrDen = 1;
    float m1 = 1e9f, m2 = 1e9f, slope1 = 0, fit1 = 0;
    int64_t sampleNo = 0, lastSync = -1000000;
    std::vector<Burst> bursts;
};

// ---------------------------------------------------------------- resampler for arbitrary input rates
// Decimates by 2 while the rate is >= 4x the target, then interpolates to SAMPLE_RATE with a
// windowed sinc kernel (low pass ~14 kHz). Streaming, one instance per stream.
class Resampler {
public:
    explicit Resampler(double fsIn) {
        double fs = fsIn;
        while (fs >= 4 * SAMPLE_RATE) { halfStages++; fs /= 2; }
        fsMid = fs;
        // half band-ish decimation filter: 15 taps, Blackman windowed sinc, cutoff fs/8
        const int N = 15;
        double sum = 0;
        for (int i = 0; i < N; i++) {
            double m = i - (N - 1) / 2.0;
            double h = (m == 0) ? 0.25 : sin(2 * M_PI * 0.125 * m) / (M_PI * m);
            h *= 0.42 - 0.5 * cos(2 * M_PI * i / (N - 1)) + 0.08 * cos(4 * M_PI * i / (N - 1));
            dtaps[i] = (float)h;
            sum += h;
        }
        for (auto& t : dtaps) { t = (float)(t / sum); }
        stages.resize(halfStages);
        // final interpolator
        double fc = std::min(14000.0, 0.45 * std::min(fsMid, SAMPLE_RATE));
        double lobe = fsMid / (2 * fc); // input samples per sinc zero crossing
        half = std::max(6, (int)std::ceil(4 * lobe));
        kernel.resize((size_t)(2 * half + 1) * OVS + 1);
        for (size_t i = 0; i < kernel.size(); i++) {
            double t = (double)i / OVS - half;
            double x = 2 * fc / fsMid * t;
            double s = (std::fabs(x) < 1e-9) ? 1.0 : sin(M_PI * x) / (M_PI * x);
            double w = 0.42 + 0.5 * cos(M_PI * t / half) + 0.08 * cos(2 * M_PI * t / half);
            kernel[i] = (float)(2 * fc / fsMid * s * w);
        }
        step = fsMid / SAMPLE_RATE;
        buf.assign(2 * half + 2, 0);
    }

    // Appends resampled output to `out`
    void process(const std::complex<float>* x, size_t n, std::vector<std::complex<float>>& out) {
        tmpA.assign(x, x + n);
        for (int s = 0; s < halfStages; s++) {
            Stage& st = stages[s];
            tmpB.clear();
            tmpB.reserve(tmpA.size() / 2 + 1);
            for (auto v : tmpA) {
                st.h[st.pos] = st.h[st.pos + 15] = v;
                st.pos = (st.pos + 1) % 15;
                if ((st.phase ^= 1) == 0) {
                    std::complex<float> y = 0;
                    const std::complex<float>* p = &st.h[st.pos];
                    for (int i = 0; i < 15; i++) { y += p[i] * dtaps[i]; }
                    tmpB.push_back(y);
                }
            }
            tmpA.swap(tmpB);
        }
        // interpolation: keep a sliding window in `buf`
        for (auto v : tmpA) {
            buf.push_back(v);
            inCount++;
            // produce all outputs whose kernel window is complete
            while (tNext + half < (double)(inCount - 1)) {
                double base = std::floor(tNext);
                int64_t first = (int64_t)base - half + 1;
                std::complex<float> y = 0;
                int64_t off = first - (inCount - (int64_t)buf.size());
                if (off >= 0) {
                    for (int k = 0; k < 2 * half; k++) {
                        double t = (double)(first + k) - tNext; // in [-half+1-frac, half-frac]
                        double ki = (t + half) * OVS;
                        int i0 = (int)ki;
                        float a = (float)(ki - i0);
                        float kv = kernel[i0] + a * (kernel[i0 + 1] - kernel[i0]);
                        y += buf[(size_t)(off + k)] * kv;
                    }
                }
                out.push_back(y);
                tNext += step;
            }
            // trim buffer
            if (buf.size() > 4096) {
                size_t keep = (size_t)(2 * half + 4);
                int64_t minNeeded = (int64_t)std::floor(tNext) - half - 2;
                int64_t bufStart = inCount - (int64_t)buf.size();
                int64_t drop = std::min<int64_t>((int64_t)buf.size() - (int64_t)keep, minNeeded - bufStart);
                if (drop > 0) { buf.erase(buf.begin(), buf.begin() + drop); }
            }
        }
    }

private:
    struct Stage {
        std::complex<float> h[30] = {};
        int pos = 0, phase = 0;
    };
    static constexpr int OVS = 64;
    int halfStages = 0;
    double fsMid;
    float dtaps[15];
    std::vector<Stage> stages;
    std::vector<float> kernel;
    int half = 6;
    double step = 1, tNext = 0;
    int64_t inCount = 0;
    std::vector<std::complex<float>> buf, tmpA, tmpB;
};

} // namespace vdl2
