#pragma once
// dPMR (ETSI TS 102 658) voice decoder: FS2 voice frames, colour code (channel code), CCH
// (scrambler + 6x12 interleave + Hamming 12,8 + CRC7) with called / calling ID, AMBE+2 voice.
// Header frames (FS1) are detected but their content is not decoded.

#include "fec.h"
#include "symbols.h"
#include "context.h"
#include "dmr.h"

namespace dv {

    class DpmrHandler : public Handler {
    public:
        enum { FS1 = 0, FS2 = 1 };

        DpmrHandler(Context& ctx) : ctx(ctx) {
            patterns.push_back(patternFromDsd("dPMR FS1", "111333331133131131111313", FS1, 3, 0.80f));
            patterns.push_back(patternFromDsd("dPMR FS2", "113333131331", FS2, 1, 0.90f));
        }

        bool onSync(Channel& ch, int pi, int64_t t, const Corr& c) override {
            if (patterns[pi].id == FS1) {
                // header frame: note it, then keep searching for the FS2 voice frames
                std::lock_guard<std::mutex> lck(ctx.mtx);
                ctx.st.lastFrame = "Header (FS1, not decoded)";
                return false;
            }
            frameStart = t - 11 * (int64_t)ch.sps;
            a = c.a; b = c.b; q = c.r;
            frameNo = 0;
            miss = 0;
            confirmed = false;
            idHalf = -1;
            readyAt = frameStart + 191 * (int64_t)ch.sps + 4;
            ch.busy = this;
            return true;
        }

        void onReady(Channel& ch) override {
            bool even = (frameNo % 2) == 0;  // even: FS2 frame, odd: colour code frame
            if (even) {
                int off;
                Corr c = ch.bestAround(patterns[FS2], frameStart + 11 * (int64_t)ch.sps, 3, &off);
                if (c.r > 0.8f && c.errors <= 2) {
                    frameStart += off;
                    a = 0.5f * a + 0.5f * c.a;
                    b = 0.5f * b + 0.5f * c.b;
                    q = c.r;
                }
            }
            else {
                frameStart += ch.refineTiming(frameStart, 192, a, b, 1);
            }
            float y[192];
            uint8_t d[192];
            ch.symbols(frameStart, 192, a, b, y);
            for (int i = 0; i < 192; i++) { d[i] = (uint8_t)sliceDibit(y[i]); }
            if (!even) { ch.trackLevels(frameStart, 192, a, b, 0.2f); }

            bool ok = processFrame(d, even);
            if (ok) {
                miss = 0;
                confirmed = true;
                ctx.goodFrame("dPMR", q);
            }
            else {
                miss++;
                ctx.badFrame();
            }
            if (!confirmed || miss >= 4) { ch.busy = nullptr; return; }
            frameNo++;
            frameStart += 192 * (int64_t)ch.sps;
            readyAt = frameStart + 191 * (int64_t)ch.sps + 4;
        }

        // x^9 + x^5 + 1 scrambler, all-ones seed (per CCH)
        static void scramble(const uint8_t* in, uint8_t* out, int n) {
            uint8_t s[9];
            for (int i = 0; i < 9; i++) { s[i] = 1; }
            for (int i = 0; i < n; i++) {
                out[i] = (in[i] ^ s[0]) & 1;
                uint8_t tmp = s[4] ^ s[0];
                for (int j = 0; j < 8; j++) { s[j] = s[j + 1]; }
                s[8] = tmp;
            }
        }

        // channel code of every colour code (ETSI TS 102 658 6.1.5.2.2, table as in DSD)
        static const uint32_t* channelCodes() {
            static const uint32_t tbl[64] = {
                0x575F77, 0x577577, 0x57DD75, 0x57F775, 0x55577D, 0x557D7D, 0x55D57F, 0x55FF7F, 0x5F555F, 0x5F7F5F, 0x5FD75D, 0x5FFD5D, 0x5D5D55, 0x5D7755, 0x5DDF57, 0x5DF557,
                0x775DD7, 0x7777D7, 0x77DFD5, 0x77F5D5, 0x7555DD, 0x757FDD, 0x75D7DF, 0x75FDDF, 0x7F57FF, 0x7F7DFF, 0x7FD5FD, 0x7FFFFD, 0x7D5FF5, 0x7D75F5, 0x7DDDF7, 0x7DF7F7,
                0xD755F7, 0xD77FF7, 0xD7D7F5, 0xD7FDF5, 0xD55DFD, 0xD577FD, 0xD5DFFF, 0xD5F5FF, 0xDF5FDF, 0xDF75DF, 0xDFDDDD, 0xDFF7DD, 0xDD57D5, 0xDD7DD5, 0xDDD5D7, 0xDDFFD7,
                0xF75757, 0xF77D57, 0xF7D555, 0xF7FF55, 0xF55F5D, 0xF5755D, 0xF5DD5F, 0xF5F75F, 0xFF5D7F, 0xFF777F, 0xFFDF7D, 0xFFF57D, 0xFD5575, 0xFD7F75, 0xFDD777, 0xFDFD77 };
            return tbl;
        }
        // colour code from the 24 bit channel code (all dibit LSBs are 1, so force them)
        static int colourCode(uint32_t cc) {
            cc |= 0x555555;
            for (int i = 0; i < 64; i++) { if (channelCodes()[i] == cc) { return i; } }
            return -1;
        }
        static uint32_t channelCode(int colour) { return channelCodes()[colour & 63]; }

        // 7 digit dial string of a 24 bit air interface ID (TS 102 658 A.1.2.1.1.6)
        static std::string dialString(uint32_t id) {
            static const uint32_t div[7] = { 1464100, 146410, 14641, 1331, 121, 11, 1 };
            std::string s;
            for (int i = 0; i < 7; i++) {
                uint32_t dgt = id / div[i];
                id %= div[i];
                s += (dgt == 10) ? '*' : (char)('0' + std::min<uint32_t>(dgt, 9));
            }
            return s;
        }

        // decoded CCH fields
        struct Cch {
            bool ok = false;
            int frameNumber = 0, id12 = 0, commMode = 0, version = 0, commFormat = 0;
        };

        static Cch decodeCch(const uint8_t* bits72) {
            Cch c;
            uint8_t ds[72], di[72], data[48];
            scramble(bits72, ds, 72);
            // 6 x 12 deinterleave: read row-wise (12 x 6), output column-wise
            int k = 0;
            for (int j = 0; j < 6; j++) { for (int i = 0; i < 12; i++) { di[k++] = ds[i * 6 + j]; } }
            bool hok = true;
            for (int j = 0; j < 6; j++) {
                uint8_t w[12];
                memcpy(w, &di[j * 12], 12);
                if (!hamming12_8().decodeBits(w)) { hok = false; }
                memcpy(&data[j * 8], w, 8);
            }
            bool crc = dpmrCrc7(data, 41) == (uint8_t)bitsToU(&data[41], 7);
            c.ok = hok && crc;
            c.frameNumber = (int)bitsToU(data, 2);
            c.id12 = (int)bitsToU(&data[2], 12);
            c.commMode = (int)bitsToU(&data[14], 3);
            c.version = (int)bitsToU(&data[17], 2);
            c.commFormat = (int)bitsToU(&data[19], 2);
            return c;
        }

    private:
        Context& ctx;
        int64_t frameStart = 0;
        float a = 1, b = 0, q = 0;
        int frameNo = 0, miss = 0;
        bool confirmed = false;
        int idHalf = -1;     // frame number of the stored upper ID half
        int idHi = 0;

        bool processFrame(const uint8_t* d, bool even) {
            uint8_t bits[384];
            dibitsToBits(d, 192, bits);
            if (!even) {
                int cc = colourCode((uint32_t)bitsToU(bits, 24));
                if (cc >= 0) {
                    std::lock_guard<std::mutex> lck(ctx.mtx);
                    ctx.st.colorCode = cc;
                }
            }
            Cch c = decodeCch(&bits[24]);
            if (!c.ok) { return false; }

            bool voice = (c.commMode == 0 || c.commMode == 1 || c.commMode == 5);
            {
                std::lock_guard<std::mutex> lck(ctx.mtx);
                ctx.st.lastFrame = voice ? "Voice" : "Data";
                ctx.st.slotFrame[0] = ctx.st.lastFrame;
                CallInfo& call = ctx.touchCall(0, "dPMR");
                call.callType = "Voice";
                // IDs: frames 0/1 carry the called ID, 2/3 the calling ID (upper/lower 12 bits)
                if ((c.frameNumber & 1) == 0) { idHalf = c.frameNumber; idHi = c.id12; }
                else if (idHalf == c.frameNumber - 1) {
                    uint32_t id = ((uint32_t)idHi << 12) | (uint32_t)c.id12;
                    if (c.frameNumber == 1) {
                        if (call.dst >= 0 && call.dst != id) { ctx.endCall(0); }
                        CallInfo& cc2 = ctx.touchCall(0, "dPMR");
                        cc2.dst = id;
                        cc2.dstStr = dialString(id);
                    }
                    else {
                        call.src = id;
                        call.srcStr = dialString(id);
                    }
                    idHalf = -1;
                }
                CallInfo& cur = ctx.st.slot[0];
                // The 2-bit version field is non-zero when scrambling/encryption is used
                // (DSD-FME treats 3 as scrambler). Anything but 0 is treated as not clear.
                if (c.version == 0) { ctx.setClear(cur, "CCH version field 0"); }
                else { ctx.setEncrypted(cur, c.version, -1, "CCH version field (scrambler/encryption)"); }
            }
            if (voice) {
                for (int k = 0; k < 4; k++) {
                    char fr[4][24];
                    memset(fr, 0, sizeof(fr));
                    for (int i = 0; i < 36; i++) { AmbeInterleave::put(fr, i, d[48 + k * 36 + i]); }
                    ctx.ambeFrame(0, fr);
                }
            }
            return true;
        }
    };

}
