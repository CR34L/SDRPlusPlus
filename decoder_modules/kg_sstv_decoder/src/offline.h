#pragma once
// Offline KG-STV decoder for Signal Analysis (standard library only).
#include <complex>
#include <string>
#include <cstdio>
#include "kg_sstv_dsp.h"

namespace kg_sstv_decoder_offline {
    struct Result {
        bool synced = false;
        int framesOk = 0, framesBad = 0;
        std::string system;
        std::string label;
        std::string text;
    };

    // iq: complex baseband centred on the signal, fs: its sample rate. Thread-safe (no shared state).
    inline Result decode(const std::complex<float>* iq, size_t n, double fs) {
        Result r;
        r.system = "KG-STV";
        if (!iq || n == 0 || fs <= 0) { return r; }

        kgsstv::Receiver rx(fs);
        rx.onFrame = [&r](const kgsstv::Frame& f) {
            char line[96];
            int p = snprintf(line, sizeof(line), "%s sync_err=%d code_err=%d%s data=", f.ok ? "OK " : "BAD", f.syncErrors, f.codeErrors, f.inverted ? " inv" : "");
            for (int i = 0; i < kgsstv::FRAME_BYTES && p < (int)sizeof(line) - 3; i++) { p += snprintf(line + p, sizeof(line) - p, "%02X", f.data[i]); }
            if (r.text.size() < 64 * 1024) { r.text += line; r.text += '\n'; }
        };
        rx.process(iq, n);

        r.framesOk = (int)rx.framesOk;
        r.framesBad = (int)rx.framesBad;
        r.synced = r.framesOk > 0;
        if (r.synced) { r.label = "KG-STV " + std::to_string(r.framesOk) + " frames"; }
        return r;
    }
}
