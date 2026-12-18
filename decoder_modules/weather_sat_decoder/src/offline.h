#pragma once
// Offline NOAA HRPT detector for Signal Analysis (C++ standard library only).
#include <complex>
#include <cstdio>
#include <map>
#include <string>
#include "hrpt_dsp.h"

namespace weather_sat_decoder_offline {
    struct Result {
        bool synced = false;
        int framesOk = 0, framesBad = 0;
        std::string system;
        std::string label;
        std::string text;
    };

    // iq centred on the HRPT carrier; needs fs >= 2 MS/s (the signal is ~2.7 MHz wide)
    inline Result decode(const std::complex<float>* iq, size_t n, double fs) {
        Result res;
        res.system = "NOAA HRPT";
        if (!iq || n == 0 || fs < hrpt::MIN_SAMPLERATE) { return res; }

        hrpt::Receiver rx(fs);
        std::map<int, int> scids;
        rx.onFrame = [&](const hrpt::Frame& f) { scids[f.scid]++; };
        rx.process(iq, n);

        res.framesOk = (int)rx.framesOk;
        res.framesBad = (int)rx.framesBad;
        // 60-bit sync with <= 8 chip errors in noise is ~1e-20 per position; one frame is conclusive
        res.synced = rx.framesOk > 0;
        if (!res.synced) { return res; }

        int best = -1, bestN = 0;
        for (auto& [id, cnt] : scids) {
            if (cnt > bestN) { bestN = cnt; best = id; }
        }
        const char* sat = hrpt::satelliteName(best);
        char buf[64];
        if (sat) { snprintf(buf, sizeof(buf), "HRPT %s %d frames", sat, res.framesOk); }
        else { snprintf(buf, sizeof(buf), "HRPT SCID %d %d frames", best, res.framesOk); }
        res.label = buf;
        for (auto& [id, cnt] : scids) {
            const char* s = hrpt::satelliteName(id);
            char line[96];
            snprintf(line, sizeof(line), "%s (SCID %d): %d minor frames\n", s ? s : "unknown", id, cnt);
            res.text += line;
        }
        return res;
    }
}
