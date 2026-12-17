#pragma once
// Forward error correction and helper codes used by DMR, P25 phase 1, NXDN and dPMR.
// Everything in here is self-contained C++ (no SDR++ dependencies) so that it can be
// used from the module as well as from the headless test harness.
//
// Thread safety: all lookup tables are immutable after their (thread-safe, C++11
// function-local static) initialisation. No mutable global state.
//
// Bit convention: bit arrays hold one bit per byte, index 0 = first transmitted bit.
// Packed integers hold the first transmitted bit in the MSB.

#include <cstdint>
#include <cstring>
#include <vector>
#include <array>
#include <algorithm>

namespace dv {

    inline uint64_t bitsToU(const uint8_t* b, int n) {
        uint64_t v = 0;
        for (int i = 0; i < n; i++) { v = (v << 1) | (b[i] & 1); }
        return v;
    }

    inline void uToBits(uint64_t v, int n, uint8_t* out) {
        for (int i = 0; i < n; i++) { out[i] = (v >> (n - 1 - i)) & 1; }
    }

    inline int popcount64(uint64_t v) { return __builtin_popcountll(v); }

    // ------------------------------------------------------------------------------------
    // Systematic binary block code (n <= 32), given by the parity row of every data bit.
    // Codeword layout: [data (k bits, MSB first)][parity (n-k bits)].
    // Decoding: syndrome table with the minimum-weight error pattern for every syndrome
    // reachable with up to t errors; other syndromes are reported as uncorrectable.
    // ------------------------------------------------------------------------------------
    class BlockCode {
    public:
        BlockCode(int n, int k, const std::vector<uint32_t>& parityRows, int t) : n(n), k(k), rows(parityRows) {
            int r = n - k;
            table.assign(1u << r, UINT32_MAX);
            table[0] = 0;
            // enumerate error patterns by weight
            std::vector<uint32_t> cur = { 0 };
            for (int w = 1; w <= t; w++) {
                std::vector<uint32_t> next;
                for (uint32_t e : cur) {
                    int hi = (e == 0) ? n : __builtin_ctz(e);  // only add bits below the lowest set bit
                    for (int b = 0; b < hi; b++) {
                        uint32_t ne = e | (1u << b);
                        next.push_back(ne);
                        uint32_t s = syndrome(ne);
                        if (table[s] == UINT32_MAX) { table[s] = ne; }
                    }
                }
                cur.swap(next);
            }
        }

        uint32_t parity(uint32_t data) const {
            uint32_t p = 0;
            for (int i = 0; i < k; i++) {
                if (data & (1u << (k - 1 - i))) { p ^= rows[i]; }
            }
            return p;
        }

        uint32_t encode(uint32_t data) const { return (data << (n - k)) | parity(data); }

        uint32_t syndrome(uint32_t cw) const {
            uint32_t r = n - k;
            return parity(cw >> r) ^ (cw & ((1u << r) - 1));
        }

        // Returns the corrected codeword, or -1 if uncorrectable. errs = number of flipped bits.
        int64_t decodeWord(uint32_t cw, int* errs = nullptr) const {
            uint32_t e = table[syndrome(cw)];
            if (e == UINT32_MAX) { if (errs) { *errs = -1; } return -1; }
            if (errs) { *errs = __builtin_popcount(e); }
            return (int64_t)(cw ^ e);
        }

        // Returns the corrected data word, or -1 if uncorrectable.
        int64_t decode(uint32_t cw, int* errs = nullptr) const {
            int64_t c = decodeWord(cw, errs);
            if (c < 0) { return -1; }
            return c >> (n - k);
        }

        // Bit-array convenience: corrects bits[0..n-1] in place, returns false if uncorrectable
        bool decodeBits(uint8_t* bits, int* errs = nullptr) const {
            int64_t c = decodeWord((uint32_t)bitsToU(bits, n), errs);
            if (c < 0) { return false; }
            uToBits((uint64_t)c, n, bits);
            return true;
        }

        void encodeBits(const uint8_t* data, uint8_t* out) const {
            uToBits(encode((uint32_t)bitsToU(data, k)), n, out);
        }

        const int n, k;

    private:
        std::vector<uint32_t> rows;
        std::vector<uint32_t> table;
    };

    inline uint32_t rowsFromString(const char* s) {
        uint32_t v = 0;
        for (; *s; s++) { if (*s == '0' || *s == '1') { v = (v << 1) | (*s == '1'); } }
        return v;
    }

    // DMR slot type, ETSI TS 102 361-1 B.3.1 (parity rows as used by DSD/DSDcc)
    inline const BlockCode& golay20_8() {
        static const BlockCode c(20, 8, {
            rowsFromString("001111011010"), rowsFromString("110110011001"), rowsFromString("011011001101"),
            rowsFromString("001101100111"), rowsFromString("110111000110"), rowsFromString("101010010111"),
            rowsFromString("100100111110"), rowsFromString("100011101011") }, 3);
        return c;
    }

    // DMR EMB, quadratic residue (16,7,6), B.3.2
    inline const BlockCode& qr16_7() {
        static const BlockCode c(16, 7, {
            rowsFromString("001001111"), rowsFromString("100011110"), rowsFromString("110110111"),
            rowsFromString("111100010"), rowsFromString("111001001"), rowsFromString("011100101"),
            rowsFromString("001110011") }, 2);
        return c;
    }

    // DMR CACH TACT Hamming (7,4,3)
    inline const BlockCode& hamming7_4() {
        static const BlockCode c(7, 4, { 0b101, 0b111, 0b110, 0b011 }, 1);
        return c;
    }

    // DMR BPTC column code Hamming (13,9,3)
    inline const BlockCode& hamming13_9() {
        static const BlockCode c(13, 9, { 0b1111, 0b1110, 0b0111, 0b1010, 0b0101, 0b1011, 0b1100, 0b0110, 0b0011 }, 1);
        return c;
    }

    // DMR BPTC row code Hamming (15,11,3)
    inline const BlockCode& hamming15_11() {
        static const BlockCode c(15, 11, { 0b1001, 0b1101, 0b1111, 0b1110, 0b0111, 0b1010, 0b0101, 0b1011, 0b1100, 0b0110, 0b0011 }, 1);
        return c;
    }

    // DMR embedded LC row code Hamming (16,11,4)
    inline const BlockCode& hamming16_11() {
        static const BlockCode c(16, 11, { 0b10011, 0b11010, 0b11111, 0b11100, 0b01110, 0b10101, 0b01011, 0b10110, 0b11001, 0b01101, 0b00111 }, 1);
        return c;
    }

    // P25 LDU link control / encryption sync hex words, Hamming (10,6,3)
    inline const BlockCode& hamming10_6() {
        static const BlockCode c(10, 6, { 0b1110, 0b1101, 0b1011, 0b0111, 0b0011, 0b1100 }, 1);
        return c;
    }

    // dPMR CCH Hamming (12,8,3)
    inline const BlockCode& hamming12_8() {
        static const BlockCode c(12, 8, { 0b1110, 0b0111, 0b1010, 0b0101, 0b1011, 0b1100, 0b0110, 0b0011 }, 1);
        return c;
    }

    // Extended Golay (24,12,8): cyclic Golay (23,12) with g(x) = 0xC75 plus an even parity bit.
    // This is the code used by P25 (HDU uses the (18,6,8) shortened form).
    inline uint32_t golay23Remainder(uint32_t v /* 23 bits */) {
        const uint32_t g = 0xC75;
        for (int i = 22; i >= 11; i--) {
            if (v & (1u << i)) { v ^= g << (i - 11); }
        }
        return v & 0x7FF;
    }

    inline const BlockCode& golay24_12() {
        static const BlockCode c = []() {
            std::vector<uint32_t> rows;
            for (int i = 0; i < 12; i++) {
                uint32_t r = golay23Remainder(1u << (22 - i));
                uint32_t p = (1 + __builtin_popcount(r)) & 1;
                rows.push_back((r << 1) | p);
            }
            return BlockCode(24, 12, rows, 3);
        }();
        return c;
    }

    // Shortened Golay (18,6,8): 6 data bits + 12 parity bits; decoded via (24,12) with six leading zeros
    inline int golay18_6Decode(uint32_t cw18, int* errs = nullptr) {
        int64_t d = golay24_12().decode(cw18 & 0x3FFFF, errs);  // upper 6 data bits are zero
        if (d < 0 || (d & 0xFC0)) { if (errs) { *errs = -1; } return -1; }
        return (int)d;
    }
    inline uint32_t golay18_6Encode(uint32_t data6) { return golay24_12().encode(data6 & 0x3F) & 0x3FFFF; }

    // ------------------------------------------------------------------------------------
    // Galois field GF(2^m) and a generic Reed-Solomon codec (narrow sense, roots a^1..a^2t),
    // supports shortened codes. Symbol order: index 0 = first transmitted = highest degree.
    // ------------------------------------------------------------------------------------
    class GF {
    public:
        GF(int m, int prim) : m(m), q((1 << m) - 1) {
            exp.resize(2 * (q + 1));
            log.assign(q + 1, -1);
            int x = 1;
            for (int i = 0; i < q; i++) {
                exp[i] = x;
                log[x] = i;
                x <<= 1;
                if (x & (1 << m)) { x ^= prim; }
            }
            for (int i = q; i < (int)exp.size(); i++) { exp[i] = exp[i - q]; }
        }
        int mul(int a, int b) const { return (a == 0 || b == 0) ? 0 : exp[log[a] + log[b]]; }
        int div(int a, int b) const { return (a == 0) ? 0 : exp[(log[a] - log[b] + q) % q]; }
        int pow(int i) const { i %= q; if (i < 0) { i += q; } return exp[i]; }
        int inv(int a) const { return exp[(q - log[a]) % q]; }
        const int m, q;
        std::vector<int> exp, log;
    };

    class ReedSolomon {
    public:
        ReedSolomon(const GF& gf, int n, int k) : gf(gf), n(n), k(k), r(n - k) {
            gen.assign(1, 1);  // gen[0] = highest degree coefficient
            for (int i = 1; i <= r; i++) {
                // multiply by (x + a^i)
                std::vector<int> ng(gen.size() + 1, 0);
                int root = gf.pow(i);
                for (size_t j = 0; j < gen.size(); j++) {
                    ng[j] ^= gen[j];
                    ng[j + 1] ^= gf.mul(gen[j], root);
                }
                gen.swap(ng);
            }
        }

        // data[k] -> parity[n-k]
        void encode(const int* data, int* parity) const {
            std::vector<int> reg(r, 0);
            for (int i = 0; i < k; i++) {
                int fb = data[i] ^ reg[0];
                for (int j = 0; j < r - 1; j++) { reg[j] = reg[j + 1] ^ gf.mul(fb, gen[j + 1]); }
                reg[r - 1] = gf.mul(fb, gen[r]);
            }
            for (int j = 0; j < r; j++) { parity[j] = reg[j]; }
        }

        // cw[n] corrected in place. Returns number of corrected symbols, or -1 if uncorrectable.
        int decode(int* cw) const {
            std::vector<int> S(r, 0);
            bool err = false;
            for (int i = 0; i < r; i++) {
                int a = gf.pow(i + 1), s = 0;
                for (int j = 0; j < n; j++) { s = gf.mul(s, a) ^ cw[j]; }
                S[i] = s;
                if (s) { err = true; }
            }
            if (!err) { return 0; }

            // Berlekamp-Massey, polynomials in ascending powers
            std::vector<int> L(r + 1, 0), B(r + 1, 0), T;
            L[0] = 1; B[0] = 1;
            int len = 0, mshift = 1, b = 1;
            for (int nn = 0; nn < r; nn++) {
                int d = S[nn];
                for (int i = 1; i <= len; i++) { d ^= gf.mul(L[i], S[nn - i]); }
                if (d == 0) { mshift++; continue; }
                T = L;
                int coef = gf.div(d, b);
                for (int i = 0; i + mshift <= r; i++) { L[i + mshift] ^= gf.mul(coef, B[i]); }
                if (2 * len <= nn) {
                    len = nn + 1 - len;
                    B = T;
                    b = d;
                    mshift = 1;
                }
                else {
                    mshift++;
                }
            }
            if (len > r / 2) { return -1; }

            // Omega = S(x) * Lambda(x) mod x^r, S(x) = S1 + S2 x + ...
            std::vector<int> Om(r, 0);
            for (int i = 0; i < r; i++) {
                for (int j = 0; j <= i && j <= len; j++) { Om[i] ^= gf.mul(L[j], S[i - j]); }
            }

            int found = 0;
            for (int j = 0; j < n; j++) {
                int deg = n - 1 - j;
                int xinv = gf.pow(-deg);
                // Lambda(xinv)
                int v = 0, xp = 1;
                for (int i = 0; i <= len; i++) { v ^= gf.mul(L[i], xp); xp = gf.mul(xp, xinv); }
                if (v != 0) { continue; }
                // Omega(xinv)
                int om = 0; xp = 1;
                for (int i = 0; i < r; i++) { om ^= gf.mul(Om[i], xp); xp = gf.mul(xp, xinv); }
                // Lambda'(xinv): odd terms
                int dl = 0; xp = 1;
                for (int i = 1; i <= len; i += 2) {
                    dl ^= gf.mul(L[i], xp);
                    xp = gf.mul(xp, gf.mul(xinv, xinv));
                }
                if (dl == 0) { return -1; }
                cw[j] ^= gf.div(om, dl);
                found++;
            }
            if (found != len) { return -1; }
            // verify
            for (int i = 0; i < r; i++) {
                int a = gf.pow(i + 1), s = 0;
                for (int j = 0; j < n; j++) { s = gf.mul(s, a) ^ cw[j]; }
                if (s) { return -1; }
            }
            return found;
        }

        const GF& gf;
        const int n, k, r;
        std::vector<int> gen;
    };

    inline const GF& gf64() { static const GF g(6, 0x43); return g; }     // x^6 + x + 1 (P25)
    inline const GF& gf256() { static const GF g(8, 0x11D); return g; }   // x^8+x^4+x^3+x^2+1 (DMR)

    inline const ReedSolomon& rsDmr12_9() { static const ReedSolomon c(gf256(), 12, 9); return c; }
    inline const ReedSolomon& rsP25_24_12() { static const ReedSolomon c(gf64(), 24, 12); return c; }
    inline const ReedSolomon& rsP25_24_16() { static const ReedSolomon c(gf64(), 24, 16); return c; }
    inline const ReedSolomon& rsP25_36_20() { static const ReedSolomon c(gf64(), 36, 20); return c; }

    // ------------------------------------------------------------------------------------
    // P25 NID: BCH (63,16,23), narrow sense over GF(64). Maximum-likelihood decoding by
    // exhaustive search over all 65536 codewords (bounded to 11 errors).
    // ------------------------------------------------------------------------------------
    class Bch63_16 {
    public:
        Bch63_16() {
            const GF& gf = gf64();
            // generator = lcm of minimal polynomials of a^1..a^22
            std::vector<bool> done(64, false);
            uint64_t g = 1;  // binary polynomial, bit i = coefficient of x^i
            for (int i = 1; i <= 22; i++) {
                if (done[i]) { continue; }
                // cyclotomic coset of i
                std::vector<int> coset;
                int c = i;
                do { coset.push_back(c); done[c] = true; c = (c * 2) % 63; } while (c != i);
                // minimal polynomial over GF(64): prod (x + a^c), coefficients end up binary
                std::vector<int> mp(1, 1);  // ascending
                for (int e : coset) {
                    std::vector<int> nm(mp.size() + 1, 0);
                    int root = gf.pow(e);
                    for (size_t j = 0; j < mp.size(); j++) {
                        nm[j + 1] ^= mp[j];
                        nm[j] ^= gf.mul(mp[j], root);
                    }
                    mp.swap(nm);
                }
                uint64_t mpb = 0;
                for (size_t j = 0; j < mp.size(); j++) { if (mp[j]) { mpb |= 1ull << j; } }
                g = clmul(g, mpb);
            }
            genPoly = g;
            degree = 63 - __builtin_clzll(g);
            table.resize(65536);
            for (uint32_t d = 0; d < 65536; d++) { table[d] = encodeSlow(d); }
        }

        uint64_t encode(uint32_t data16) const { return table[data16 & 0xFFFF]; }

        // cw: 63 bits, first transmitted bit = bit 62. Returns data or -1.
        int decode(uint64_t cw, int* errs = nullptr) const {
            int best = 64, bestD = -1;
            for (uint32_t d = 0; d < 65536; d++) {
                int dist = popcount64(table[d] ^ cw);
                if (dist < best) { best = dist; bestD = (int)d; if (dist == 0) { break; } }
            }
            if (errs) { *errs = best; }
            if (best > 11) { return -1; }
            return bestD;
        }

        uint64_t genPoly;
        int degree;

    private:
        static uint64_t clmul(uint64_t a, uint64_t b) {
            uint64_t r = 0;
            for (int i = 0; i < 64; i++) { if (b & (1ull << i)) { r ^= a << i; } }
            return r;
        }
        uint64_t encodeSlow(uint32_t d) const {
            uint64_t v = (uint64_t)d << 47;
            for (int i = 62; i >= 47; i--) {
                if (v & (1ull << i)) { v ^= genPoly << (i - 47); }
            }
            return ((uint64_t)d << 47) | (v & ((1ull << 47) - 1));
        }
        std::vector<uint64_t> table;
    };

    inline const Bch63_16& bch63_16() { static const Bch63_16 c; return c; }

    // ------------------------------------------------------------------------------------
    // DMR BPTC (196,96), ETSI TS 102 361-1 B.1.1
    // ------------------------------------------------------------------------------------
    // in: 196 received (interleaved) bits; out: 96 data bits. Returns true if all row and
    // column checks are satisfied after correction.
    inline bool bptc196Decode(const uint8_t* in, uint8_t* out, int* corrected = nullptr) {
        uint8_t d[196];
        for (int j = 0; j < 196; j++) { d[j] = in[(j * 181) % 196] & 1; }
        uint8_t M[13][15];
        for (int r = 0; r < 13; r++) { for (int c = 0; c < 15; c++) { M[r][c] = d[1 + r * 15 + c]; } }
        // iterative row/column single-error correction, until a pass changes nothing
        int fixes = 0;
        for (int pass = 0; pass < 3; pass++) {
            int passFixes = 0;
            for (int r = 0; r < 13; r++) {
                int e = 0;
                if (hamming15_11().decodeBits(M[r], &e) && e > 0) { passFixes += e; }
            }
            for (int c = 0; c < 15; c++) {
                uint8_t col[13];
                for (int r = 0; r < 13; r++) { col[r] = M[r][c]; }
                int e = 0;
                if (hamming13_9().decodeBits(col, &e) && e > 0) {
                    passFixes += e;
                    for (int r = 0; r < 13; r++) { M[r][c] = col[r]; }
                }
            }
            fixes += passFixes;
            if (passFixes == 0) { break; }
        }
        // final verification
        bool ok = true;
        for (int r = 0; r < 13; r++) { if (hamming15_11().syndrome((uint32_t)bitsToU(M[r], 15))) { ok = false; } }
        for (int c = 0; c < 15; c++) {
            uint8_t col[13];
            for (int r = 0; r < 13; r++) { col[r] = M[r][c]; }
            if (hamming13_9().syndrome((uint32_t)bitsToU(col, 13))) { ok = false; }
        }
        int k = 0;
        for (int c = 3; c < 11; c++) { out[k++] = M[0][c]; }
        for (int r = 1; r < 9; r++) { for (int c = 0; c < 11; c++) { out[k++] = M[r][c]; } }
        if (corrected) { *corrected = fixes; }
        return ok;
    }

    inline void bptc196Encode(const uint8_t* data96, uint8_t* out196) {
        uint8_t M[13][15];
        memset(M, 0, sizeof(M));
        int k = 0;
        for (int c = 3; c < 11; c++) { M[0][c] = data96[k++]; }
        for (int r = 1; r < 9; r++) { for (int c = 0; c < 11; c++) { M[r][c] = data96[k++]; } }
        for (int r = 0; r < 9; r++) { hamming15_11().encodeBits(M[r], M[r]); }
        for (int c = 0; c < 15; c++) {
            uint8_t col[13];
            for (int r = 0; r < 9; r++) { col[r] = M[r][c]; }
            hamming13_9().encodeBits(col, col);
            for (int r = 9; r < 13; r++) { M[r][c] = col[r]; }
        }
        uint8_t d[196];
        d[0] = 0;
        for (int r = 0; r < 13; r++) { for (int c = 0; c < 15; c++) { d[1 + r * 15 + c] = M[r][c]; } }
        for (int j = 0; j < 196; j++) { out196[(j * 181) % 196] = d[j]; }
    }

    // ------------------------------------------------------------------------------------
    // DMR embedded LC BPTC (128,77), B.2.1. in: 128 bits in transmission order (4 fragments
    // of 32 bits), out: 72 LC bits. Returns true if Hamming rows, column parity and the
    // 5-bit checksum all pass.
    // ------------------------------------------------------------------------------------
    inline uint8_t dmrEmbChecksum(const uint8_t* lc72) {
        uint32_t sum = 0;
        for (int i = 0; i < 9; i++) { sum += (uint32_t)bitsToU(&lc72[i * 8], 8); }
        return (uint8_t)(sum % 31);
    }

    inline bool bptc128Decode(const uint8_t* in, uint8_t* lc72) {
        uint8_t M[8][16];
        int k = 0;
        for (int c = 0; c < 16; c++) { for (int r = 0; r < 8; r++) { M[r][c] = in[k++] & 1; } }
        bool ok = true;
        for (int r = 0; r < 7; r++) { if (!hamming16_11().decodeBits(M[r])) { ok = false; } }
        // column parity: a mismatch can also come from an error in the parity row itself,
        // so tolerate a few; the 5-bit checksum below is the final arbiter
        int parityErrors = 0;
        for (int c = 0; c < 16; c++) {
            int p = 0;
            for (int r = 0; r < 7; r++) { p ^= M[r][c]; }
            if (p != M[7][c]) { parityErrors++; }
        }
        if (parityErrors > 2) { ok = false; }
        k = 0;
        for (int r = 0; r < 2; r++) { for (int c = 0; c < 11; c++) { lc72[k++] = M[r][c]; } }
        for (int r = 2; r < 7; r++) { for (int c = 0; c < 10; c++) { lc72[k++] = M[r][c]; } }
        uint8_t cs[5];
        for (int r = 2; r < 7; r++) { cs[r - 2] = M[r][10]; }
        if ((uint8_t)bitsToU(cs, 5) != dmrEmbChecksum(lc72)) { ok = false; }
        return ok;
    }

    inline void bptc128Encode(const uint8_t* lc72, uint8_t* out128) {
        uint8_t M[8][16];
        memset(M, 0, sizeof(M));
        int k = 0;
        for (int r = 0; r < 2; r++) { for (int c = 0; c < 11; c++) { M[r][c] = lc72[k++]; } }
        for (int r = 2; r < 7; r++) { for (int c = 0; c < 10; c++) { M[r][c] = lc72[k++]; } }
        uint8_t cs[5];
        uToBits(dmrEmbChecksum(lc72), 5, cs);
        for (int r = 2; r < 7; r++) { M[r][10] = cs[r - 2]; }
        for (int r = 0; r < 7; r++) { hamming16_11().encodeBits(M[r], M[r]); }
        for (int c = 0; c < 16; c++) {
            int p = 0;
            for (int r = 0; r < 7; r++) { p ^= M[r][c]; }
            M[7][c] = p;
        }
        k = 0;
        for (int c = 0; c < 16; c++) { for (int r = 0; r < 8; r++) { out128[k++] = M[r][c]; } }
    }

    // ------------------------------------------------------------------------------------
    // CRCs
    // ------------------------------------------------------------------------------------
    // DMR CRC-CCITT over bits (poly 0x1021, init 0, inverted), B.3.7
    inline uint16_t crcCcittBits(const uint8_t* bits, int len) {
        uint16_t crc = 0;
        for (int i = 0; i < len; i++) {
            if (((crc >> 15) & 1) ^ (bits[i] & 1)) { crc = (crc << 1) ^ 0x1021; }
            else { crc <<= 1; }
        }
        return crc ^ 0xFFFF;
    }

    // NXDN CRC-6 (SACCH) and CRC-12 (FACCH1), shift register form, init all ones
    inline uint32_t nxdnCrc(const uint8_t* buf, int len, int width, const std::vector<int>& taps) {
        uint8_t s[16];
        for (int i = 0; i < width; i++) { s[i] = 1; }
        for (int i = 0; i < len; i++) {
            uint8_t a = (buf[i] ^ s[0]) & 1;
            for (int j = 0; j < width - 1; j++) { s[j] = s[j + 1]; }
            s[width - 1] = a;
            for (int t : taps) { s[t] ^= a; }
        }
        return (uint32_t)bitsToU(s, width);
    }
    inline uint8_t nxdnCrc6(const uint8_t* buf, int len) { return (uint8_t)nxdnCrc(buf, len, 6, { 0, 3, 4 }); }
    inline uint16_t nxdnCrc12(const uint8_t* buf, int len) { return (uint16_t)nxdnCrc(buf, len, 12, { 0, 8, 9, 10 }); }

    // dPMR CRC-7 (x^7 + x^3 + 1), init 0
    inline uint8_t dpmrCrc7(const uint8_t* bits, int len) {
        uint8_t sr = 0;
        for (int i = 0; i < len; i++) {
            if (((sr >> 6) & 1) ^ (bits[i] & 1)) { sr = ((sr << 1) ^ 0x09) & 0x7F; }
            else { sr = (sr << 1) & 0x7F; }
        }
        return sr;
    }

    // ------------------------------------------------------------------------------------
    // NXDN convolutional code: K=5, rate 1/2, G1 = 1+D^3+D^4, G2 = 1+D+D^2+D^4
    // (same code as M17). Hard decision Viterbi with erasures for punctured bits.
    // ------------------------------------------------------------------------------------
    inline void convEncodeK5(const uint8_t* in, int n, uint8_t* out /* 2n */) {
        uint32_t sr = 0;  // bit0 = u[n-1], bit1 = u[n-2], ...
        for (int i = 0; i < n; i++) {
            uint32_t u = in[i] & 1;
            uint32_t d1 = sr & 1, d2 = (sr >> 1) & 1, d3 = (sr >> 2) & 1, d4 = (sr >> 3) & 1;
            out[2 * i] = u ^ d3 ^ d4;
            out[2 * i + 1] = u ^ d1 ^ d2 ^ d4;
            sr = ((sr << 1) | u) & 0xF;
        }
    }

    // coded: 2n symbols, values 0/1, or 2 = erasure. Returns path metric (bit errors).
    inline int viterbiK5(const uint8_t* coded, int n, uint8_t* out) {
        const int NS = 16;
        const int INF = 1 << 28;
        std::vector<int> metric(NS, INF), nm(NS);
        std::vector<uint8_t> hist((size_t)n * NS);
        metric[0] = 0;
        for (int i = 0; i < n; i++) {
            std::fill(nm.begin(), nm.end(), INF);
            uint8_t c0 = coded[2 * i], c1 = coded[2 * i + 1];
            for (int s = 0; s < NS; s++) {
                if (metric[s] >= INF) { continue; }
                for (int u = 0; u < 2; u++) {
                    int d1 = s & 1, d2 = (s >> 1) & 1, d3 = (s >> 2) & 1, d4 = (s >> 3) & 1;
                    int o0 = u ^ d3 ^ d4, o1 = u ^ d1 ^ d2 ^ d4;
                    int cost = (c0 < 2 && c0 != o0) + (c1 < 2 && c1 != o1);
                    int ns = ((s << 1) | u) & 0xF;
                    int m = metric[s] + cost;
                    if (m < nm[ns]) { nm[ns] = m; hist[(size_t)i * NS + ns] = (uint8_t)s; }
                }
            }
            metric.swap(nm);
        }
        int s = 0;  // terminated with tail bits -> end in state 0
        int best = metric[0];
        for (int i = n - 1; i >= 0; i--) {
            out[i] = s & 1;
            s = hist[(size_t)i * NS + s];
        }
        return best;
    }

    // ------------------------------------------------------------------------------------
    // P25 status symbol helpers: every 36th symbol of a frame (index 35, 71, ...) is a
    // status symbol and not part of the data stream.
    // ------------------------------------------------------------------------------------
    inline bool p25IsStatus(int frameSymbolIndex) { return (frameSymbolIndex % 36) == 35; }

}
