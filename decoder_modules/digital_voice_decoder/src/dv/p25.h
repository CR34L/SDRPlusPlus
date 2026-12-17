#pragma once
// P25 phase 1 (TIA-102.BAAA) C4FM decoder: frame sync, NID (BCH 63,16), HDU (Golay 18,6 +
// RS 36,20,17), LDU1 link control (Hamming 10,6 + RS 24,12,13), LDU2 encryption sync
// (Hamming 10,6 + RS 24,16,9), TDU/TDULC, IMBE voice.

#include "fec.h"
#include "symbols.h"
#include "context.h"

namespace dv {

    struct ImbeInterleave {
        static const int* W() { static const int v[72] = { 0, 2, 4, 1, 3, 5, 0, 2, 4, 1, 3, 6, 0, 2, 4, 1, 3, 6, 0, 2, 4, 1, 3, 6, 0, 2, 4, 1, 3, 6, 0, 2, 4, 1, 3, 6, 0, 2, 5, 1, 3, 6, 0, 2, 5, 1, 3, 6, 0, 2, 5, 1, 3, 7, 0, 2, 5, 1, 3, 7, 0, 2, 5, 1, 4, 7, 0, 3, 5, 2, 4, 7 }; return v; }
        static const int* X() { static const int v[72] = { 22, 20, 10, 20, 18, 0, 20, 18, 8, 18, 16, 13, 18, 16, 6, 16, 14, 11, 16, 14, 4, 14, 12, 9, 14, 12, 2, 12, 10, 7, 12, 10, 0, 10, 8, 5, 10, 8, 13, 8, 6, 3, 8, 6, 11, 6, 4, 1, 6, 4, 9, 4, 2, 6, 4, 2, 7, 2, 0, 4, 2, 0, 5, 0, 13, 2, 0, 21, 3, 21, 11, 0 }; return v; }
        static const int* Y() { static const int v[72] = { 1, 3, 5, 0, 2, 4, 1, 3, 6, 0, 2, 4, 1, 3, 6, 0, 2, 4, 1, 3, 6, 0, 2, 4, 1, 3, 6, 0, 2, 4, 1, 3, 6, 0, 2, 5, 1, 3, 6, 0, 2, 5, 1, 3, 6, 0, 2, 5, 1, 3, 6, 0, 2, 5, 1, 3, 7, 0, 2, 5, 1, 4, 7, 0, 3, 5, 2, 4, 7, 1, 3, 5 }; return v; }
        static const int* Z() { static const int v[72] = { 21, 19, 1, 21, 19, 9, 19, 17, 14, 19, 17, 7, 17, 15, 12, 17, 15, 5, 15, 13, 10, 15, 13, 3, 13, 11, 8, 13, 11, 1, 11, 9, 6, 11, 9, 14, 9, 7, 4, 9, 7, 12, 7, 5, 2, 7, 5, 10, 5, 3, 0, 5, 3, 8, 3, 1, 5, 3, 1, 6, 1, 14, 3, 1, 22, 4, 22, 12, 1, 22, 20, 2 }; return v; }
        static void put(char fr[8][23], int i, int dibit) {
            fr[W()[i]][X()[i]] = (dibit >> 1) & 1;
            fr[Y()[i]][Z()[i]] = dibit & 1;
        }
        static int get(const char fr[8][23], int i) { return (fr[W()[i]][X()[i]] << 1) | fr[Y()[i]][Z()[i]]; }
    };

    // data-dibit layout of an LDU (after removal of the status symbols)
    struct P25Layout {
        static constexpr int NID_START = 24;  // data dibit index
        static constexpr int DATA_START = 56;
        static int imbeStart(int k) {
            static const int v[9] = { 56, 128, 220, 312, 404, 496, 588, 680, 768 };
            return v[k];
        }
        static int lcBlockStart(int k) {  // 6 blocks of 4 Hamming(10,6) words = 20 dibits
            static const int v[6] = { 200, 292, 384, 476, 568, 660 };
            return v[k];
        }
        static constexpr int LDU_DIBITS = 840;
        static constexpr int HDU_DIBITS = 56 + 324;
        // number of frame symbols needed to hold n data dibits (status symbols skipped)
        static int symbolsFor(int n) {
            int s = 0, d = 0;
            while (d < n) { if (!p25IsStatus(s)) { d++; } s++; }
            return s;
        }
    };

    enum P25Duid { DUID_HDU = 0x0, DUID_TDU = 0x3, DUID_LDU1 = 0x5, DUID_TSBK = 0x7, DUID_LDU2 = 0xA, DUID_PDU = 0xC, DUID_TDULC = 0xF };

    class P25Handler : public Handler {
    public:
        P25Handler(Context& ctx) : ctx(ctx) {
            patterns.push_back(patternFromDsd("P25 FS", "111113113311333313133333", 0, 3, 0.80f));
        }

        bool onSync(Channel& ch, int pi, int64_t t, const Corr& c) override {
            (void)pi;
            frameStart = t - 23 * (int64_t)ch.sps;
            a = c.a; b = c.b;
            q = c.r;
            phase = PH_NID;
            readyAt = frameStart + (int64_t)(P25Layout::symbolsFor(P25Layout::DATA_START) - 1) * ch.sps;
            ch.busy = this;
            return true;
        }

        void onReady(Channel& ch) override {
            if (phase == PH_NID) {
                uint8_t dd[56];
                extract(ch, P25Layout::DATA_START, dd);
                uint8_t nidBits[64];
                dibitsToBitsLocal(dd + 24, 32, nidBits);
                int errs = 0;
                int nid = bch63_16().decode(bitsToU(nidBits, 63), &errs);
                if (nid < 0) { release(ch, false); return; }
                nac = (nid >> 4) & 0xFFF;
                duid = nid & 0xF;
                int need = 0;
                switch (duid) {
                case DUID_HDU: need = P25Layout::HDU_DIBITS; break;
                case DUID_LDU1:
                case DUID_LDU2: need = P25Layout::LDU_DIBITS; break;
                case DUID_TDU:
                case DUID_TDULC:
                case DUID_TSBK:
                case DUID_PDU:
                    frameDone(duid);
                    release(ch, true);
                    return;
                default:
                    release(ch, false);
                    return;
                }
                phase = PH_FRAME;
                readyAt = frameStart + (int64_t)(P25Layout::symbolsFor(need) - 1) * ch.sps;
                return;
            }
            // whole frame available
            if (duid == DUID_HDU) {
                std::vector<uint8_t> dd(P25Layout::HDU_DIBITS);
                extract(ch, P25Layout::HDU_DIBITS, dd.data());
                hdu(dd.data());
            }
            else {
                std::vector<uint8_t> dd(P25Layout::LDU_DIBITS);
                extract(ch, P25Layout::LDU_DIBITS, dd.data());
                ldu(dd.data(), duid == DUID_LDU1);
            }
            frameDone(duid);
            release(ch, true);
        }

    private:
        enum { PH_NID, PH_FRAME };
        Context& ctx;
        int64_t frameStart = 0;
        float a = 1, b = 0, q = 0;
        int phase = PH_NID;
        int nac = -1, duid = -1;

        static void dibitsToBitsLocal(const uint8_t* d, int n, uint8_t* bits) {
            for (int i = 0; i < n; i++) { bits[2 * i] = (d[i] >> 1) & 1; bits[2 * i + 1] = d[i] & 1; }
        }

        void release(Channel& ch, bool good) {
            ch.busy = nullptr;
            if (!good) { ctx.badFrame(); }
        }

        // first n data dibits of the frame (status symbols removed)
        void extract(Channel& ch, int n, uint8_t* out) {
            int nsym = P25Layout::symbolsFor(n);
            std::vector<float> y(nsym);
            ch.symbols(frameStart, nsym, a, b, y.data());
            int k = 0;
            for (int s = 0; s < nsym && k < n; s++) {
                if (p25IsStatus(s)) { continue; }
                out[k++] = (uint8_t)sliceDibit(y[s]);
            }
        }

        void frameDone(int du) {
            static const char* const names[16] = { "HDU", "?", "?", "TDU", "?", "LDU1", "?", "TSBK", "?", "?", "LDU2", "?", "PDU", "?", "?", "TDULC" };
            ctx.goodFrame("P25", q);
            std::lock_guard<std::mutex> lck(ctx.mtx);
            ctx.st.nac = nac;
            ctx.st.lastFrame = names[du & 0xF];
            ctx.st.slotFrame[0] = ctx.st.lastFrame;
            if (du == DUID_TDU || du == DUID_TDULC) { ctx.endCall(0); }
        }

        // 6-bit words protected by Hamming (10,6): n words starting at data dibit 'start'
        static void hexWordsH10(const uint8_t* dd, int start, int n, int* out) {
            uint8_t bits[400];
            dibitsToBitsLocal(dd + start, n * 5, bits);
            for (int i = 0; i < n; i++) {
                uint32_t cw = (uint32_t)bitsToU(&bits[i * 10], 10);
                int64_t v = hamming10_6().decode(cw);
                out[i] = (v >= 0) ? (int)v : (int)(cw >> 4);
            }
        }

        void hdu(const uint8_t* dd) {
            uint8_t bits[648];
            dibitsToBitsLocal(dd + P25Layout::DATA_START, 324, bits);
            int cw[36];
            for (int i = 0; i < 36; i++) {
                uint32_t g = (uint32_t)bitsToU(&bits[i * 18], 18);
                int v = golay18_6Decode(g);
                cw[i] = (v >= 0) ? v : (int)(g >> 12);
            }
            if (rsP25_36_20().decode(cw) < 0) { return; }
            uint8_t hb[120];
            for (int i = 0; i < 20; i++) { uToBits((uint64_t)cw[i], 6, &hb[i * 6]); }
            int alg = (int)bitsToU(&hb[80], 8);
            int kid = (int)bitsToU(&hb[88], 16);
            int tg = (int)bitsToU(&hb[104], 16);
            std::lock_guard<std::mutex> lck(ctx.mtx);
            ctx.endCall(0);  // a header always starts a new call
            CallInfo& c = ctx.touchCall(0, "P25");
            c.dst = tg;
            c.callType = "Group";
            applyAlg(c, alg, kid, "HDU");
        }

        void applyAlg(CallInfo& c, int alg, int kid, const char* src) {
            if (alg == 0x80) { ctx.setClear(c, std::string("ALGID 0x80 in ") + src); }
            else { ctx.setEncrypted(c, alg, kid, std::string("ALGID in ") + src); }
        }

        void ldu(const uint8_t* dd, bool ldu1) {
            // signalling first, so that the voice frames of this LDU are handled correctly
            int words[24];
            for (int k = 0; k < 6; k++) { hexWordsH10(dd, P25Layout::lcBlockStart(k), 4, &words[k * 4]); }
            if (ldu1) {
                int cw[24];
                memcpy(cw, words, sizeof(cw));
                if (rsP25_24_12().decode(cw) >= 0) {
                    uint8_t lc[72];
                    for (int i = 0; i < 12; i++) { uToBits((uint64_t)cw[i], 6, &lc[i * 6]); }
                    int lcf = (int)bitsToU(lc, 8);
                    int so = (int)bitsToU(&lc[16], 8);
                    std::lock_guard<std::mutex> lck(ctx.mtx);
                    CallInfo* c = &ctx.st.slot[0];
                    bool prot = (lcf & 0x80) != 0;
                    int lco = lcf & 0x3F;
                    if (!prot && (lco == 0x00 || lco == 0x03)) {
                        int64_t src = (int64_t)bitsToU(&lc[48], 24);
                        int64_t dst = (lco == 0x00) ? (int64_t)bitsToU(&lc[32], 16) : (int64_t)bitsToU(&lc[24], 24);
                        if (c->active && c->src >= 0 && (c->src != src || c->dst != dst)) { ctx.endCall(0); }
                        c = &ctx.touchCall(0, "P25");
                        c->src = src;
                        c->dst = dst;
                        c->callType = (lco == 0x00) ? "Group" : "Private";
                        if (so & 0x40) { ctx.setEncrypted(*c, -1, -1, "service options in LDU1"); }
                        else if (c->enc == ENC_UNKNOWN) { ctx.setClear(*c, "service options in LDU1"); }
                    }
                    else if (prot) {
                        c = &ctx.touchCall(0, "P25");
                        ctx.setEncrypted(*c, -1, -1, "link control is encrypted");
                        c->note = "LC protected, IDs unavailable";
                    }
                    else {
                        ctx.touchCall(0, "P25");
                    }
                }
                else {
                    std::lock_guard<std::mutex> lck(ctx.mtx);
                    ctx.touchCall(0, "P25");
                }
            }
            else {
                int cw[24];
                memcpy(cw, words, sizeof(cw));
                std::lock_guard<std::mutex> lck(ctx.mtx);
                CallInfo& c = ctx.touchCall(0, "P25");
                if (rsP25_24_16().decode(cw) >= 0) {
                    uint8_t es[96];
                    for (int i = 0; i < 16; i++) { uToBits((uint64_t)cw[i], 6, &es[i * 6]); }
                    int alg = (int)bitsToU(&es[72], 8);
                    int kid = (int)bitsToU(&es[80], 16);
                    applyAlg(c, alg, kid, "LDU2");
                }
            }
            for (int k = 0; k < 9; k++) {
                char fr[8][23];
                memset(fr, 0, sizeof(fr));
                const uint8_t* p = dd + P25Layout::imbeStart(k);
                for (int i = 0; i < 72; i++) { ImbeInterleave::put(fr, i, p[i]); }
                ctx.imbeFrame(0, fr);
            }
        }
    };

}
