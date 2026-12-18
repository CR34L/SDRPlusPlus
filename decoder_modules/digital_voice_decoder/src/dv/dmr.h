#pragma once
// DMR (ETSI TS 102 361-1) Tier I/II decoder: base station (with CACH), mobile station and
// direct mode sync, slot type, voice LC header / terminator, PI header, EMB and embedded LC.

#include "fec.h"
#include "symbols.h"
#include "context.h"
#include <cstdio>

namespace dv {

    // AMBE 72-bit frame de-interleave schedule (DMR, dPMR and NXDN share it)
    struct AmbeInterleave {
        static const int* W() { static const int v[36] = { 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 2, 0, 2, 0, 2, 0, 2, 0, 2, 0, 2, 0, 2 }; return v; }
        static const int* X() { static const int v[36] = { 23, 10, 22, 9, 21, 8, 20, 7, 19, 6, 18, 5, 17, 4, 16, 3, 15, 2, 14, 1, 13, 0, 12, 10, 11, 9, 10, 8, 9, 7, 8, 6, 7, 5, 6, 4 }; return v; }
        static const int* Y() { static const int v[36] = { 0, 2, 0, 2, 0, 2, 0, 2, 0, 3, 0, 3, 1, 3, 1, 3, 1, 3, 1, 3, 1, 3, 1, 3, 1, 3, 1, 3, 1, 3, 1, 3, 1, 3, 1, 3 }; return v; }
        static const int* Z() { static const int v[36] = { 5, 3, 4, 2, 3, 1, 2, 0, 1, 13, 0, 12, 22, 11, 21, 10, 20, 9, 19, 8, 18, 7, 17, 6, 16, 5, 15, 4, 14, 3, 13, 2, 12, 1, 11, 0 }; return v; }

        // dibit i (0..35) of a 72-bit frame into ambe_fr
        static void put(char fr[4][24], int i, int dibit) {
            fr[W()[i]][X()[i]] = (dibit >> 1) & 1;
            fr[Y()[i]][Z()[i]] = dibit & 1;
        }
        static int get(const char fr[4][24], int i) {
            return (fr[W()[i]][X()[i]] << 1) | fr[Y()[i]][Z()[i]];
        }
    };

    inline void dibitsToBits(const uint8_t* d, int n, uint8_t* bits) {
        for (int i = 0; i < n; i++) {
            bits[2 * i] = (d[i] >> 1) & 1;
            bits[2 * i + 1] = d[i] & 1;
        }
    }

    // Parsed DMR full link control (72 bits)
    struct DmrLc {
        int pf = 0, flco = 0, fid = 0, so = 0;
        uint32_t dst = 0, src = 0;
        void parse(const uint8_t* b) {
            pf = b[0];
            flco = (int)bitsToU(&b[2], 6);
            fid = (int)bitsToU(&b[8], 8);
            so = (int)bitsToU(&b[16], 8);
            dst = (uint32_t)bitsToU(&b[24], 24);
            src = (uint32_t)bitsToU(&b[48], 24);
        }
        bool isVoice() const { return flco == 0 || flco == 3; }
    };

    class DmrHandler : public Handler {
    public:
        enum Sync { BS_VOICE, BS_DATA, MS_VOICE, MS_DATA, DM1_VOICE, DM1_DATA, DM2_VOICE, DM2_DATA };

        DmrHandler(Context& ctx) : ctx(ctx) {
            // sync patterns, ETSI TS 102 361-1 9.1.1 (written as outer symbols, '1' = +3, '3' = -3)
            patterns.push_back(patternFromDsd("DMR BS voice", "131111333113313313113313", BS_VOICE, 3, 0.80f));
            patterns.push_back(patternFromDsd("DMR BS data", "313333111331131131331131", BS_DATA, 3, 0.80f));
            patterns.push_back(patternFromDsd("DMR MS voice", "133313311131311113313331", MS_VOICE, 3, 0.80f));
            patterns.push_back(patternFromDsd("DMR MS data", "311131133313133331131113", MS_DATA, 3, 0.80f));
            patterns.push_back(patternFromDsd("DMR DM TS1 voice", "113111131333131311133333", DM1_VOICE, 3, 0.80f));
            patterns.push_back(patternFromDsd("DMR DM TS1 data", "331333313111313133311111", DM1_DATA, 3, 0.80f));
            patterns.push_back(patternFromDsd("DMR DM TS2 voice", "133133333111331111311133", DM2_VOICE, 3, 0.80f));
            patterns.push_back(patternFromDsd("DMR DM TS2 data", "311311111333113333133311", DM2_DATA, 3, 0.80f));
        }

        void reset() override {
            for (auto& s : ss) { s = SlotState(); }
            confirmed = false;
        }

        bool onSync(Channel& ch, int pi, int64_t t, const Corr& c) override {
            frameStart = t - 89 * (int64_t)ch.sps;
            a = c.a; b = c.b;
            miss = 0; good = 0; confirmed = false;
            lastSlot = 1;
            for (auto& s : ss) { s = SlotState(); }
            readyAt = frameStart + 143 * (int64_t)ch.sps + 4;
            ch.busy = this;
            (void)pi;
            return true;
        }

        void onReady(Channel& ch) override {
            const int sps = ch.sps;
            // look for a sync in this burst (re-timing +-3 samples)
            int syncPi = -1, bestOff = 0;
            Corr best;
            best.r = 0;
            for (int pi = 0; pi < (int)patterns.size(); pi++) {
                int off;
                Corr c = ch.bestAround(patterns[pi], frameStart + 89 * (int64_t)sps, 3, &off);
                if (c.r > 0.75f && c.errors <= 3 && c.r > best.r) { best = c; syncPi = pi; bestOff = off; }
            }
            if (syncPi >= 0) {
                frameStart += bestOff;
                a = 0.5f * a + 0.5f * best.a;
                b = 0.5f * b + 0.5f * best.b;
            }
            else {
                frameStart += ch.refineTiming(frameStart + 12 * (int64_t)sps, 132, a, b, 1);
            }

            float y[144];
            uint8_t d[144];
            ch.symbols(frameStart, 144, a, b, y);
            for (int i = 0; i < 144; i++) { d[i] = (uint8_t)sliceDibit(y[i]); }
            if (syncPi < 0) { ch.trackLevels(frameStart + 12 * (int64_t)sps, 132, a, b, 0.2f); }

            bool ok = processBurst(d, syncPi);
            if (ok) {
                miss = 0;
                if (++good >= 2) { confirmed = true; }
                if (confirmed) { ctx.goodFrame("DMR", syncPi >= 0 ? best.r : 0); }
            }
            else {
                miss++;
                if (confirmed) { ctx.badFrame(); }
            }

            if ((!confirmed && miss >= 2) || miss >= 8) {
                ch.busy = nullptr;  // back to sync search
                return;
            }
            frameStart += 144 * (int64_t)sps;
            readyAt = frameStart + 143 * (int64_t)sps + 4;
        }

        bool isConfirmed() const { return confirmed; }

    private:
        struct SlotState {
            int sfPos = -1;     // voice superframe position: 0 = A (sync) .. 5 = F, -1 = no voice
            int embMiss = 0;
            int embCount = 0;   // collected embedded LC fragments
            uint8_t emb[128];
        };

        Context& ctx;
        SlotState ss[2];
        int64_t frameStart = 0;
        float a = 1, b = 0;
        int miss = 0, good = 0;
        bool confirmed = false;
        bool bsMode = true;
        int lastSlot = 1;

        static std::string slotMode(int slot, bool bs, bool dm) {
            if (bs || dm) { return slot ? "DMR TS2" : "DMR TS1"; }
            return "DMR";
        }

        bool processBurst(const uint8_t* d, int syncPi) {
            uint8_t bits[264];
            dibitsToBits(d + 12, 132, bits);

            bool dm = false;
            int slot;
            if (syncPi == BS_VOICE || syncPi == BS_DATA) { bsMode = true; }
            else if (syncPi == MS_VOICE || syncPi == MS_DATA) { bsMode = false; }
            else if (syncPi >= DM1_VOICE) { bsMode = false; dm = true; }

            if (syncPi == DM1_VOICE || syncPi == DM1_DATA) { slot = 0; }
            else if (syncPi == DM2_VOICE || syncPi == DM2_DATA) { slot = 1; }
            else if (bsMode) {
                // CACH: TACT carries the timeslot number of this burst
                static const int cachInterleave[24] = { 0, 7, 8, 9, 1, 10, 11, 12, 2, 13, 14, 15, 3, 16, 4, 17, 18, 19, 5, 20, 21, 22, 6, 23 };
                uint8_t raw[24], cach[24];
                dibitsToBits(d, 12, raw);
                for (int i = 0; i < 24; i++) { cach[cachInterleave[i]] = raw[i]; }
                int64_t tact = hamming7_4().decode((uint32_t)bitsToU(cach, 7));
                slot = (tact >= 0) ? (int)((tact >> 2) & 1) : (lastSlot ^ 1);
            }
            else {
                // mobile station: one burst every 60 ms, the sync defines our slot
                slot = (syncPi == MS_VOICE || syncPi == MS_DATA) ? 0 : (lastSlot ^ 1);
            }
            lastSlot = slot;

            SlotState& s = ss[slot];
            bool voiceSync = (syncPi == BS_VOICE || syncPi == MS_VOICE || syncPi == DM1_VOICE || syncPi == DM2_VOICE);
            bool dataSync = syncPi >= 0 && !voiceSync;
            std::string mode = slotMode(slot, bsMode, dm);

            {
                std::lock_guard<std::mutex> lck(ctx.mtx);
                ctx.st.tdma = bsMode || dm;
            }

            if (voiceSync) {
                s.sfPos = 0;
                s.embMiss = 0;
                setFrame(slot, "Voice (sync)");
                voiceFrames(slot, mode, d + 12, -1);
                return true;
            }
            if (dataSync) {
                s.sfPos = -1;
                return dataBurst(slot, mode, bits);
            }
            if (s.sfPos >= 0 && s.sfPos < 5) {
                s.sfPos++;
                // EMB: 8 bits before and 8 bits after the embedded signalling
                uint8_t eb[16];
                memcpy(eb, &bits[108], 8);
                memcpy(eb + 8, &bits[148], 8);
                int64_t emb = qr16_7().decode((uint32_t)bitsToU(eb, 16));
                int cc = (int)(emb >> 3) & 0xF;
                bool embOk = emb >= 0;
                {
                    std::lock_guard<std::mutex> lck(ctx.mtx);
                    if (embOk && ctx.st.colorCode >= 0 && cc != ctx.st.colorCode) { embOk = false; }
                    if (embOk) { ctx.st.colorCode = cc; }
                }
                if (!embOk) {
                    if (++s.embMiss >= 2) { s.sfPos = -1; return false; }
                    voiceFrames(slot, mode, d + 12, -1);
                    return false;
                }
                s.embMiss = 0;
                int pi = (int)(emb >> 2) & 1;
                int lcss = (int)emb & 3;
                const uint8_t* frag = &bits[116];
                if (lcss == 1) { memcpy(s.emb, frag, 32); s.embCount = 1; }
                else if (lcss == 3 && s.embCount >= 1 && s.embCount <= 2) { memcpy(s.emb + 32 * s.embCount, frag, 32); s.embCount++; }
                else if (lcss == 2 && s.embCount == 3) {
                    memcpy(s.emb + 96, frag, 32);
                    s.embCount = 0;
                    uint8_t lc[72];
                    if (bptc128Decode(s.emb, lc)) {
                        DmrLc l;
                        l.parse(lc);
                        applyLc(slot, mode, l, "embedded LC");
                    }
                }
                else if (lcss != 0) { s.embCount = 0; }
                setFrame(slot, std::string("Voice ") + (char)('A' + s.sfPos));
                voiceFrames(slot, mode, d + 12, pi);
                return true;
            }
            return false;
        }

        void setFrame(int slot, const std::string& f) {
            std::lock_guard<std::mutex> lck(ctx.mtx);
            ctx.st.slotFrame[slot] = f;
            ctx.st.lastFrame = f;
            ctx.st.dmrSlotActivity[slot]++;
        }

        // three AMBE frames of a voice burst (burst dibits 0..131)
        void voiceFrames(int slot, const std::string& mode, const uint8_t* bd, int piBit) {
            {
                std::lock_guard<std::mutex> lck(ctx.mtx);
                CallInfo& c = ctx.touchCall(slot, mode);
                if (piBit == 1) { ctx.setEncrypted(c, -1, -1, "EMB privacy indicator"); }
            }
            char fr[3][4][24];
            memset(fr, 0, sizeof(fr));
            for (int i = 0; i < 36; i++) { AmbeInterleave::put(fr[0], i, bd[i]); }
            for (int i = 0; i < 18; i++) { AmbeInterleave::put(fr[1], i, bd[36 + i]); }
            for (int i = 18; i < 36; i++) { AmbeInterleave::put(fr[1], i, bd[78 + i - 18]); }
            for (int i = 0; i < 36; i++) { AmbeInterleave::put(fr[2], i, bd[96 + i]); }
            for (int k = 0; k < 3; k++) { ctx.ambeFrame(slot, fr[k]); }
        }

        void applyLc(int slot, const std::string& mode, const DmrLc& l, const char* source) {
            if (!l.isVoice()) { return; }
            std::lock_guard<std::mutex> lck(ctx.mtx);
            CallInfo* c = &ctx.st.slot[slot];
            if (c->active && c->src >= 0 && ((uint32_t)c->src != l.src || (uint32_t)c->dst != l.dst)) {
                ctx.endCall(slot);  // a different call on this slot
            }
            c = &ctx.touchCall(slot, mode);
            c->src = l.src;
            c->dst = l.dst;
            c->callType = (l.flco == 0) ? "Group" : "Private";
            if (l.so & 0x40) { ctx.setEncrypted(*c, -1, -1, std::string("privacy bit in ") + source); }
            else { ctx.setClear(*c, std::string("service options in ") + source); }
            if (strcmp(source, "embedded LC") == 0 && c->note.empty()) { c->note = "late entry (IDs from embedded LC)"; }
        }

        static const char* fidName(int fid) {
            switch (fid) {
            case 0x00: return "standard";
            case 0x04: return "Flyde Micro";
            case 0x06: return "Motorola Connect Plus";
            case 0x08: case 0x68: return "Hytera";
            case 0x10: return "Motorola";
            default: return nullptr;
            }
        }

        // control signalling block: opcode (6 bits), feature set ID (8 bits), 64 data bits
        void csbk(const uint8_t* d96) {
            const int op = (int)bitsToU(&d96[2], 6);
            const int fid = (int)bitsToU(&d96[8], 8);
            const uint64_t data = bitsToU(&d96[16], 64);
            std::string kind, system;
            char text[200];
            if (fid == 0x10 && op == 0x3E) {
                // Capacity Plus channel status (field layout as reverse engineered by DSD-FME)
                system = "Motorola Capacity Plus";
                kind = "Cap+ channel status";
                const int rest = (int)((data >> 56) & 0x0F);
                const int ts = (int)((data >> 61) & 1);
                const uint64_t rest48 = data & 0x00FFFFFFFFFFFFFFull;
                if (rest48) {
                    snprintf(text, sizeof(text), "Cap+ channel status: rest channel %d (TS%d), activity %014llX", rest, ts + 1, (unsigned long long)rest48);
                }
                else {
                    snprintf(text, sizeof(text), "Cap+ channel status: rest channel %d (TS%d), no calls", rest, ts + 1);
                }
            }
            else if (fid == 0x10 && op == 0x3B) {
                system = "Motorola Capacity Plus";
                kind = "Cap+ neighbour/site list";
                snprintf(text, sizeof(text), "Cap+ neighbour/site list: %016llX", (unsigned long long)data);
            }
            else if (fid == 0x00 && op == 0x3D) {
                kind = "Preamble";
                snprintf(text, sizeof(text), "Preamble CSBK: target %u, source %u", (unsigned)((data >> 24) & 0xFFFFFF), (unsigned)(data & 0xFFFFFF));
            }
            else if (fid == 0x00 && op == 0x38) {
                kind = "BS outbound activation";
                snprintf(text, sizeof(text), "BS outbound activation: source %u", (unsigned)(data & 0xFFFFFF));
            }
            else if (fid == 0x00 && op == 0x04) {
                kind = "Unit-to-unit voice request";
                snprintf(text, sizeof(text), "Unit-to-unit voice request: %u -> %u", (unsigned)(data & 0xFFFFFF), (unsigned)((data >> 24) & 0xFFFFFF));
            }
            else if (fid == 0x00 && op == 0x19) {
                system = "DMR Tier III (trunked)";
                kind = "Tier III Aloha";
                snprintf(text, sizeof(text), "Tier III Aloha (control channel): %016llX", (unsigned long long)data);
            }
            else if (fid == 0x00 && op == 0x28) {
                system = "DMR Tier III (trunked)";
                kind = "Tier III broadcast";
                snprintf(text, sizeof(text), "Tier III broadcast: %016llX", (unsigned long long)data);
            }
            else {
                const char* fn = fidName(fid);
                char k[64];
                if (fn) { snprintf(k, sizeof(k), "opcode 0x%02X (%s)", op, fn); }
                else { snprintf(k, sizeof(k), "opcode 0x%02X (FID 0x%02X)", op, fid); }
                kind = k;
                snprintf(text, sizeof(text), "CSBK %s: %016llX", k, (unsigned long long)data);
            }
            std::lock_guard<std::mutex> lck(ctx.mtx);
            ctx.st.csbk = text;
            if (!system.empty()) { ctx.st.dmrSystem = system; }
            if (ctx.st.csbkTypes.size() < 32 || ctx.st.csbkTypes.count(kind)) { ctx.st.csbkTypes[kind]++; }
        }

        bool dataBurst(int slot, const std::string& mode, const uint8_t* bits) {
            uint8_t st[20];
            memcpy(st, &bits[98], 10);
            memcpy(st + 10, &bits[156], 10);
            int64_t stv = golay20_8().decode((uint32_t)bitsToU(st, 20));
            if (stv < 0) { return false; }
            int cc = (int)(stv >> 4) & 0xF;
            int dt = (int)stv & 0xF;
            {
                std::lock_guard<std::mutex> lck(ctx.mtx);
                ctx.st.colorCode = cc;
            }
            uint8_t info[196];
            memcpy(info, bits, 98);
            memcpy(info + 98, &bits[166], 98);

            static const char* const names[16] = { "PI header", "Voice LC header", "Terminator with LC", "CSBK", "MBC header", "MBC continuation",
                                              "Data header", "Rate 1/2 data", "Rate 3/4 data", "Idle", "Rate 1 data", "USBD", "Reserved", "Reserved", "Reserved", "Reserved" };
            setFrame(slot, names[dt]);

            if (dt == 1 || dt == 2) {
                uint8_t d96[96];
                if (!bptc196Decode(info, d96)) { return true; }
                int cw[12];
                for (int i = 0; i < 12; i++) { cw[i] = (int)bitsToU(&d96[i * 8], 8); }
                int mask = (dt == 1) ? 0x96 : 0x99;
                for (int i = 9; i < 12; i++) { cw[i] ^= mask; }
                if (rsDmr12_9().decode(cw) < 0) { return true; }
                uint8_t lc[72];
                for (int i = 0; i < 9; i++) { uToBits((uint64_t)cw[i], 8, &lc[i * 8]); }
                DmrLc l;
                l.parse(lc);
                if (dt == 1) {
                    applyLc(slot, mode, l, "voice LC header");
                }
                else {
                    applyLc(slot, mode, l, "terminator");
                    std::lock_guard<std::mutex> lck(ctx.mtx);
                    ctx.endCall(slot);
                }
            }
            else if (dt == 3) {
                // CSBK: BPTC(196,96), CRC-CCITT masked with 0xA5A5
                uint8_t d96[96];
                if (!bptc196Decode(info, d96)) { return true; }
                if (crcCcittBits(d96, 80) != ((uint16_t)bitsToU(&d96[80], 16) ^ 0xA5A5)) { return true; }
                csbk(d96);
            }
            else if (dt == 0) {
                // Privacy indicator header: always means the call is encrypted
                uint8_t d96[96];
                if (!bptc196Decode(info, d96)) { return true; }
                uint16_t crc = crcCcittBits(d96, 80);
                uint16_t rx = (uint16_t)bitsToU(&d96[80], 16) ^ 0x6969;
                if (crc != rx) { return true; }
                int alg = (int)bitsToU(&d96[0], 8);
                int kid = (int)bitsToU(&d96[16], 8);
                std::lock_guard<std::mutex> lck(ctx.mtx);
                CallInfo& c = ctx.touchCall(slot, mode);
                ctx.setEncrypted(c, alg, kid, "PI header");
            }
            return true;
        }
    };

}
