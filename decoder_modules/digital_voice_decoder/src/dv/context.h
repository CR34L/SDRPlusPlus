#pragma once
// Shared decoder context: metadata status (read by the GUI), call log, voice decoding
// (mbelib) and audio output. One instance per decoder; no global state.
//
// Only clear (unencrypted) voice is ever synthesised. Frames of calls that are marked
// encrypted, or whose encryption state is not yet known, are not passed to the vocoder
// at all. Nothing is recorded or written to disk.

#include <cstdint>
#include <cstring>
#include <ctime>
#include <cmath>
#include <deque>
#include <map>
#include <mutex>
#include <string>
#include <functional>

extern "C" {
#include <mbelib.h>
}

namespace dv {

    enum EncState { ENC_UNKNOWN = 0, ENC_CLEAR = 1, ENC_ENCRYPTED = 2 };

    struct CallInfo {
        bool active = false;
        std::string mode;       // "DMR TS1", "P25", "NXDN48", "dPMR", ...
        std::string callType;   // "Group", "Private", ...
        int64_t src = -1, dst = -1;
        std::string srcStr, dstStr;  // textual form if the protocol uses dial strings
        int enc = ENC_UNKNOWN;
        int algId = -1, keyId = -1;
        std::string encNote;    // where the encryption state came from
        std::string note;       // partial decode remarks
        double startT = 0, lastT = 0;   // receiver clock (s)
        time_t wallStart = 0;
        uint32_t voiceFrames = 0, mutedFrames = 0;
    };

    struct CallRecord {
        time_t wallStart = 0;
        double duration = 0;
        std::string mode, callType;
        int64_t src = -1, dst = -1;
        std::string srcStr, dstStr;
        int enc = ENC_UNKNOWN;
        int algId = -1, keyId = -1;
    };

    struct Status {
        std::string protocol;   // detected protocol of the last good frame
        bool locked = false;
        float syncQuality = 0;  // correlation of the last sync
        int colorCode = -1;     // DMR colour code / dPMR colour code
        int nac = -1;           // P25 NAC
        int ran = -1;           // NXDN RAN
        bool tdma = false;      // DMR: two timeslots
        int dmrSlotActivity[2] = { 0, 0 };  // frames seen per slot (wraps)
        std::string slotFrame[2];           // last burst type per slot
        std::string lastFrame;
        // DMR control signalling (CSBK)
        std::string dmrSystem;                  // e.g. "Motorola Capacity Plus"
        std::string csbk;                       // last CSBK in words
        std::map<std::string, int> csbkTypes;   // CSBK kinds seen, with counts
        CallInfo slot[2];
        std::deque<CallRecord> calls;      // newest first
        uint64_t framesOk = 0, framesBad = 0, voiceFrames = 0, mutedFrames = 0;
        double lastGoodT = -10;
    };

    class Context {
    public:
        static constexpr double SAMPLE_RATE = 48000.0;
        static constexpr int MAX_CALLS = 20;

        Context() {
            for (int i = 0; i < 2; i++) { mbe_initMbeParms(&mbe[i].cur, &mbe[i].prev, &mbe[i].prevEnh); }
        }

        // receiver clock in seconds, derived from the sample count (deterministic)
        double now() const { return (double)samples / SAMPLE_RATE; }

        std::mutex mtx;   // protects st
        Status st;
        int64_t samples = 0;
        std::function<void(const float*, int)> audioOut;  // 8 kHz mono, clear voice only

        void goodFrame(const std::string& proto, float q) {
            std::lock_guard<std::mutex> lck(mtx);
            if (st.protocol != proto) {
                st.protocol = proto;
                st.colorCode = st.nac = st.ran = -1;
                st.dmrSystem.clear();
                st.csbk.clear();
                st.csbkTypes.clear();
                st.tdma = false;
            }
            st.lastGoodT = now();
            st.locked = true;
            if (q > 0) { st.syncQuality = q; }
            st.framesOk++;
        }
        void badFrame() {
            std::lock_guard<std::mutex> lck(mtx);
            st.framesBad++;
        }

        // ---- calls (caller holds mtx) ----
        CallInfo& touchCall(int slot, const std::string& mode) {
            CallInfo& c = st.slot[slot];
            if (!c.active) {
                c = CallInfo();
                c.active = true;
                c.mode = mode;
                c.startT = now();
                c.wallStart = time(nullptr);
                resetVoice(slot);
            }
            c.lastT = now();
            return c;
        }

        void endCall(int slot) {
            CallInfo& c = st.slot[slot];
            if (!c.active) { return; }
            CallRecord r;
            r.wallStart = c.wallStart;
            r.duration = std::max(0.0, c.lastT - c.startT);
            r.mode = c.mode;
            r.callType = c.callType;
            r.src = c.src; r.dst = c.dst;
            r.srcStr = c.srcStr; r.dstStr = c.dstStr;
            r.enc = c.enc; r.algId = c.algId; r.keyId = c.keyId;
            // ignore spurious "calls" without any identity or voice
            if (c.voiceFrames + c.mutedFrames > 0 || c.src >= 0 || c.dst >= 0 || !c.srcStr.empty()) {
                st.calls.push_front(r);
                while ((int)st.calls.size() > MAX_CALLS) { st.calls.pop_back(); }
            }
            c = CallInfo();
            if (audioSlot == slot) { audioSlot = -1; }
        }

        void setEncrypted(CallInfo& c, int alg, int kid, const std::string& note) {
            c.enc = ENC_ENCRYPTED;
            if (alg >= 0) { c.algId = alg; }
            if (kid >= 0) { c.keyId = kid; }
            c.encNote = note;
        }
        void setClear(CallInfo& c, const std::string& note) {
            if (c.enc == ENC_ENCRYPTED) { return; }  // encrypted evidence always wins
            c.enc = ENC_CLEAR;
            c.encNote = note;
        }

        void timeoutCalls(double timeout) {
            std::lock_guard<std::mutex> lck(mtx);
            for (int i = 0; i < 2; i++) {
                if (st.slot[i].active && now() - st.slot[i].lastT > timeout) { endCall(i); }
            }
            if (st.locked && now() - st.lastGoodT > 1.0) { st.locked = false; }
        }

        void clearAll() {
            std::lock_guard<std::mutex> lck(mtx);
            for (int i = 0; i < 2; i++) { endCall(i); }
            st.protocol.clear();
            st.locked = false;
            st.colorCode = st.nac = st.ran = -1;
            st.tdma = false;
            audioSlot = -1;
        }

        // ---- voice ----
        // Voice frames are only synthesised when the call is positively known to be clear.
        // Returns true if the frame was played.
        bool ambeFrame(int slot, char fr[4][24]) {
            if (!voiceAllowed(slot)) { return false; }
            float buf[160];
            int errs = 0, errs2 = 0;
            char errStr[64];
            char ambe_d[49];
            memset(errStr, 0, sizeof(errStr));
            memset(ambe_d, 0, sizeof(ambe_d));
            mbe_processAmbe3600x2450Framef(buf, &errs, &errs2, errStr, fr, ambe_d, &mbe[slot].cur, &mbe[slot].prev, &mbe[slot].prevEnh, 3);
            output(buf, 160);
            return true;
        }

        bool imbeFrame(int slot, char fr[8][23]) {
            if (!voiceAllowed(slot)) { return false; }
            float buf[160];
            int errs = 0, errs2 = 0;
            char errStr[64];
            char imbe_d[88];
            memset(errStr, 0, sizeof(errStr));
            memset(imbe_d, 0, sizeof(imbe_d));
            mbe_processImbe7200x4400Framef(buf, &errs, &errs2, errStr, fr, imbe_d, &mbe[slot].cur, &mbe[slot].prev, &mbe[slot].prevEnh, 3);
            output(buf, 160);
            return true;
        }

        int audioSlot = -1;  // slot whose call currently owns the audio output

    private:
        struct MbeState { mbe_parms cur, prev, prevEnh; };
        MbeState mbe[2];
        float agcPeak = 2000.0f;

        void resetVoice(int slot) {
            mbe_initMbeParms(&mbe[slot].cur, &mbe[slot].prev, &mbe[slot].prevEnh);
        }

        // caller does not hold mtx
        bool voiceAllowed(int slot) {
            std::lock_guard<std::mutex> lck(mtx);
            CallInfo& c = st.slot[slot];
            if (!c.active || c.enc != ENC_CLEAR) {
                if (c.active) { c.mutedFrames++; }
                st.mutedFrames++;
                return false;
            }
            if (audioSlot < 0) { audioSlot = slot; }
            if (audioSlot != slot) { return false; }  // other slot is talking already
            c.voiceFrames++;
            st.voiceFrames++;
            return true;
        }

        // simple peak AGC to a comfortable level, 8 kHz
        void output(float* buf, int n) {
            float pk = 0;
            for (int i = 0; i < n; i++) { pk = std::max(pk, fabsf(buf[i])); }
            if (pk > agcPeak) { agcPeak = pk; }
            else { agcPeak = std::max(500.0f, agcPeak * 0.995f + pk * 0.005f); }
            float g = 0.5f / agcPeak;
            for (int i = 0; i < n; i++) {
                float v = buf[i] * g;
                buf[i] = std::max(-1.0f, std::min(1.0f, v));
            }
            if (audioOut) { audioOut(buf, n); }
        }
    };

}
