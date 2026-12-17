#pragma once
// Digital voice receiver: takes FM discriminator samples at 48 kHz and runs the protocol
// decoders for the selected mode. GUI independent, one instance per module instance.

#include "symbols.h"
#include "context.h"
#include "dmr.h"
#include "p25.h"
#include "nxdn.h"
#include "dpmr.h"
#include <atomic>

namespace dv {

    enum Mode { MODE_AUTO = 0, MODE_DMR, MODE_DPMR, MODE_NXDN48, MODE_NXDN96, MODE_P25, MODE_COUNT };

    inline const char* modeName(int m) {
        static const char* const names[MODE_COUNT] = { "Auto", "DMR", "dPMR", "NXDN48", "NXDN96", "P25 Phase 1" };
        return (m >= 0 && m < MODE_COUNT) ? names[m] : "?";
    }

    // receiver channel bandwidth for a mode (Hz)
    inline double modeBandwidth(int m) {
        switch (m) {
        case MODE_DPMR:
        case MODE_NXDN48: return 6250.0;
        default: return 12500.0;
        }
    }

    class Receiver {
    public:
        Receiver() : ch4800(10), ch2400(20), dmr(ctx), p25(ctx), nxdn96(ctx, true), nxdn48(ctx, false), dpmr(ctx) {
            ch4800.handlers = { &dmr, &p25, &nxdn96 };
            ch2400.handlers = { &dpmr, &nxdn48 };
            applyMode(MODE_AUTO);
        }

        // thread safe: takes effect at the next process() call
        void setMode(int m) { requestedMode = m; }
        int getMode() const { return mode; }

        void setAudioCallback(std::function<void(const float*, int)> cb) { ctx.audioOut = cb; }

        void process(const float* in, int n) {
            int rm = requestedMode.load();
            if (rm != mode) { applyMode(rm); }
            for (int i = 0; i < n; i++) {
                ctx.samples++;
                // in auto mode, a channel that is tracking a signal pauses the sync search
                // of the other one
                ch4800.searchEnabled = ch2400.busy == nullptr;
                ch2400.searchEnabled = ch4800.busy == nullptr;
                if (use4800) { ch4800.push(in[i]); }
                if (use2400) { ch2400.push(in[i]); }
                if ((ctx.samples % 4800) == 0) { ctx.timeoutCalls(callTimeout()); }
            }
        }

        // copy of the current status for display
        void getStatus(Status& out) {
            std::lock_guard<std::mutex> lck(ctx.mtx);
            out = ctx.st;
        }

        // probe support: clear the frame counters and the sync state (not the call log)
        void resetCounters() {
            std::lock_guard<std::mutex> lck(ctx.mtx);
            ctx.st.framesOk = ctx.st.framesBad = 0;
            ctx.st.locked = false;
            ctx.st.protocol.clear();
            ctx.st.syncQuality = 0;
            ctx.st.colorCode = ctx.st.nac = ctx.st.ran = -1;
        }

        void clearCalls() {
            std::lock_guard<std::mutex> lck(ctx.mtx);
            ctx.st.calls.clear();
        }

        Context ctx;

    private:
        Channel ch4800, ch2400;
        DmrHandler dmr;
        P25Handler p25;
        NxdnHandler nxdn96, nxdn48;
        DpmrHandler dpmr;
        std::atomic<int> requestedMode{ MODE_AUTO };
        int mode = -1;
        bool use4800 = true, use2400 = true;

        double callTimeout() const { return 1.0; }

        void applyMode(int m) {
            mode = m;
            dmr.enabled = (m == MODE_AUTO || m == MODE_DMR);
            p25.enabled = (m == MODE_AUTO || m == MODE_P25);
            nxdn96.enabled = (m == MODE_AUTO || m == MODE_NXDN96);
            nxdn48.enabled = (m == MODE_AUTO || m == MODE_NXDN48);
            dpmr.enabled = (m == MODE_AUTO || m == MODE_DPMR);
            use4800 = dmr.enabled || p25.enabled || nxdn96.enabled;
            use2400 = nxdn48.enabled || dpmr.enabled;
            ch4800.reset();
            ch2400.reset();
            for (Handler* h : ch4800.handlers) { h->reset(); }
            for (Handler* h : ch2400.handlers) { h->reset(); }
            ctx.clearAll();
        }
    };

}
