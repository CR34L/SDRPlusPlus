#pragma once
// NXDN (4800 bps "NXDN48" at 2400 sym/s and 9600 bps "NXDN96" at 4800 sym/s) decoder:
// frame sync word, PN9 descrambling, LICH, SACCH (conv. code + CRC6, superframe assembly),
// FACCH1 (conv. code + CRC12), VCALL / TX_REL messages, AMBE+2 voice (EHR).

#include "fec.h"
#include "symbols.h"
#include "context.h"
#include "dmr.h"

namespace dv {

    class NxdnHandler : public Handler {
    public:
        NxdnHandler(Context& ctx, bool nxdn96) : ctx(ctx), n96(nxdn96) {
            // FSW 0xCDF59 (10 symbols)
            patterns.push_back(patternFromHex("NXDN FSW", 0xCDF59, 10, 0, 1, 0.90f));
        }

        const char* name() const { return n96 ? "NXDN96" : "NXDN48"; }

        void reset() override { sfPart = -1; }

        bool onSync(Channel& ch, int pi, int64_t t, const Corr& c) override {
            (void)pi;
            frameStart = t - 9 * (int64_t)ch.sps;
            a = c.a; b = c.b; q = c.r;
            miss = 0; confirmed = false; sfPart = -1;
            readyAt = frameStart + 191 * (int64_t)ch.sps + 4;
            ch.busy = this;
            return true;
        }

        void onReady(Channel& ch) override {
            int off;
            Corr c = ch.bestAround(patterns[0], frameStart + 9 * (int64_t)ch.sps, 3, &off);
            bool syncOk = c.r > 0.8f && c.errors <= 2;
            if (syncOk) {
                frameStart += off;
                a = 0.5f * a + 0.5f * c.a;
                b = 0.5f * b + 0.5f * c.b;
                q = c.r;
            }
            float y[192];
            uint8_t d[192];
            ch.symbols(frameStart, 192, a, b, y);
            for (int i = 0; i < 192; i++) { d[i] = (uint8_t)sliceDibit(y[i]); }
            bool ok = processFrame(d + 10);
            if (ok) {
                miss = 0;
                confirmed = true;
                ctx.goodFrame(name(), q);
            }
            else {
                miss++;
                ctx.badFrame();
            }
            if (!confirmed || miss >= 3) { ch.busy = nullptr; return; }
            frameStart += 192 * (int64_t)ch.sps;
            readyAt = frameStart + 191 * (int64_t)ch.sps + 4;
        }

        // PN9 (x^9 + x^5 + 1, seed 0xE4) symbol scrambler of the 182 dibits after the FSW
        static void descramble(uint8_t* d, int n) {
            uint16_t lfsr = 0xE4;
            for (int i = 0; i < n; i++) {
                if (lfsr & 1) { d[i] ^= 2; }
                uint16_t bit = ((lfsr >> 4) ^ lfsr) & 1;
                lfsr = (lfsr >> 1) | (bit << 8);
            }
        }

        static const uint16_t* perm12x5() {
            static const uint16_t v[60] = { 0, 12, 24, 36, 48, 1, 13, 25, 37, 49, 2, 14, 26, 38, 50, 3, 15, 27, 39, 51, 4, 16, 28, 40, 52, 5, 17, 29, 41, 53,
                                            6, 18, 30, 42, 54, 7, 19, 31, 43, 55, 8, 20, 32, 44, 56, 9, 21, 33, 45, 57, 10, 22, 34, 46, 58, 11, 23, 35, 47, 59 };
            return v;
        }
        static uint16_t perm16x9(int i) { return (uint16_t)((i % 9) * 16 + i / 9); }

        // punctured conv. decoding: rx bits -> deinterleave -> depuncture -> Viterbi
        // keep[] marks which of the 'plen' coded positions are transmitted
        static int convDecode(const uint8_t* rx, int nrx, bool sacch, const uint8_t* keep, int plen, int ninfo, uint8_t* out) {
            std::vector<uint8_t> dei(nrx);
            for (int i = 0; i < nrx; i++) { dei[sacch ? perm12x5()[i] : perm16x9(i)] = rx[i]; }
            std::vector<uint8_t> coded(2 * ninfo, 2);
            int k = 0;
            for (int i = 0; i < 2 * ninfo; i++) {
                if (keep[i % plen]) { coded[i] = (k < nrx) ? dei[k++] : 2; }
            }
            return viterbiK5(coded.data(), ninfo, out);
        }

    private:
        Context& ctx;
        bool n96;
        int64_t frameStart = 0;
        float a = 1, b = 0, q = 0;
        int miss = 0;
        bool confirmed = false;
        int sfPart = -1;            // expected next SACCH superframe part
        uint8_t sfMsg[72];

        bool processFrame(const uint8_t* rd) {
            uint8_t d[182];
            memcpy(d, rd, 182);
            descramble(d, 182);
            // LICH: 8 dibits, information in the MSB, LSB always 1 (outer symbols)
            int lich = 0, lsbErr = 0;
            for (int i = 0; i < 8; i++) {
                lich = (lich << 1) | ((d[i] >> 1) & 1);
                if (!(d[i] & 1)) { lsbErr++; }
            }
            int par = ((lich >> 7) ^ (lich >> 6) ^ (lich >> 5) ^ (lich >> 4)) & 1;
            if ((lich & 1) != par || lsbErr > 1) { return false; }
            lich >>= 1;
            int voice = 0, facch = 0;
            bool sacch = true;
            switch (lich) {
            case 0x36: case 0x37: case 0x56: case 0x57: case 0x76: case 0x77: voice = 3; break;
            case 0x32: case 0x33: case 0x52: case 0x53: case 0x72: case 0x73: voice = 2; facch = 1; break;
            case 0x34: case 0x35: case 0x54: case 0x55: case 0x75: voice = 1; facch = 2; break;
            case 0x20: case 0x21: case 0x30: case 0x31: case 0x40: case 0x41: case 0x50: case 0x51: case 0x60: case 0x61: facch = 3; break;
            case 0x38: case 0x39: break;
            case 0x01: case 0x05: sacch = false; break;  // CAC (trunking control), not decoded
            case 0x28: case 0x29: case 0x48: case 0x49: case 0x2E: case 0x2F: case 0x4E: case 0x4F: sacch = false; break;  // FACCH2/UDCH
            default: return false;
            }
            bool superframe = !(lich == 0x20 || lich == 0x21 || lich == 0x61 || lich == 0x40 || lich == 0x41);
            {
                std::lock_guard<std::mutex> lck(ctx.mtx);
                ctx.st.lastFrame = voice ? "Voice" : (facch ? "FACCH1" : "Control");
                ctx.st.slotFrame[0] = ctx.st.lastFrame;
            }
            uint8_t bits[364];
            dibitsToBits(d, 182, bits);
            if (sacch) { decodeSacch(&bits[16], superframe); }
            if (facch & 1) { decodeFacch1(&bits[76]); }
            if (facch & 2) { decodeFacch1(&bits[220]); }
            if (voice) {
                {
                    std::lock_guard<std::mutex> lck(ctx.mtx);
                    ctx.touchCall(0, name());
                }
                for (int k = 0; k < 4; k++) {
                    if (k < 2 && !(voice & 1)) { continue; }
                    if (k >= 2 && !(voice & 2)) { continue; }
                    char fr[4][24];
                    memset(fr, 0, sizeof(fr));
                    for (int i = 0; i < 36; i++) { AmbeInterleave::put(fr, i, d[38 + k * 36 + i]); }
                    ctx.ambeFrame(0, fr);
                }
            }
            return true;
        }

        void decodeSacch(const uint8_t* rx60, bool superframe) {
            static const uint8_t keep[12] = { 1, 1, 1, 1, 1, 0, 1, 1, 1, 1, 1, 0 };
            uint8_t out[36];
            convDecode(rx60, 60, true, keep, 12, 36, out);
            if (nxdnCrc6(out, 26) != (uint8_t)bitsToU(&out[26], 6)) { sfPart = -1; return; }
            int sr = (int)bitsToU(out, 2);
            int ran = (int)bitsToU(&out[2], 6);
            {
                std::lock_guard<std::mutex> lck(ctx.mtx);
                ctx.st.ran = ran;
            }
            if (!superframe) {
                // single SACCH carries an 18 bit fragment of a non-superframe message: ignore
                sfPart = -1;
                return;
            }
            int part = 3 - sr;  // SR 3,2,1,0 -> part 0..3
            if (part == 0) { sfPart = 0; }
            if (part != sfPart) { sfPart = -1; return; }
            memcpy(&sfMsg[part * 18], &out[8], 18);
            sfPart++;
            if (sfPart == 4) {
                sfPart = -1;
                message(sfMsg, 72, "SACCH");
            }
        }

        void decodeFacch1(const uint8_t* rx144) {
            static const uint8_t keep[4] = { 1, 0, 1, 1 };
            uint8_t out[96];
            convDecode(rx144, 144, false, keep, 4, 96, out);
            if (nxdnCrc12(out, 80) != (uint16_t)bitsToU(&out[80], 12)) { return; }
            message(out, 80, "FACCH1");
        }

        void message(const uint8_t* m, int len, const char* src) {
            (void)len;
            int mt = (int)bitsToU(&m[2], 6);
            std::lock_guard<std::mutex> lck(ctx.mtx);
            if (mt == 0x01) {  // VCALL
                int callType = (int)bitsToU(&m[16], 3);
                int64_t s = (int64_t)bitsToU(&m[24], 16);
                int64_t dst = (int64_t)bitsToU(&m[40], 16);
                int cipher = (int)bitsToU(&m[56], 2);
                int kid = (int)bitsToU(&m[58], 6);
                CallInfo* c = &ctx.st.slot[0];
                if (c->active && c->src >= 0 && (c->src != s || c->dst != dst)) { ctx.endCall(0); }
                c = &ctx.touchCall(0, name());
                c->src = s;
                c->dst = dst;
                c->callType = (callType == 1) ? "Group" : (callType == 4 ? "Individual" : (callType == 0 ? "Broadcast" : "Other"));
                if (cipher != 0) { ctx.setEncrypted(*c, cipher, kid, std::string("cipher type in VCALL (") + src + ")"); }
                else { ctx.setClear(*c, std::string("cipher type 0 in VCALL (") + src + ")"); }
            }
            else if (mt == 0x08) {  // TX_REL
                ctx.endCall(0);
            }
        }
    };

}
