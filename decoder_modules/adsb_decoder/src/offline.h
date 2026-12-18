#pragma once
// CR34L: offline ADS-B / Mode S decoder for Signal Analysis (standard library only, thread-safe).
#include "adsb_dsp.h"
#include <complex>
#include <string>

namespace adsb_decoder_offline {
    struct Result {
        bool synced = false;
        int framesOk = 0, framesBad = 0;
        std::string system;
        std::string label;
        std::string text;
    };

    // iq: complex baseband centred on 1090 MHz, fs >= 2 MS/s needed (lower rates cannot resolve 0.5 us chips)
    inline Result decode(const std::complex<float>* iq, size_t n, double fs) {
        Result res;
        res.system = "ADS-B / Mode S";
        if (!iq || n == 0 || fs < 1.9e6) { return res; }
        adsb::Receiver rx(fs);
        int lines = 0;
        rx.onMessage = [&](const adsb::Message& m, const adsb::Aircraft& ac) {
            if (lines < 2000) { res.text += adsb::describe(m, &ac) + "\n"; lines++; }
        };
        const size_t chunk = 65536;
        for (size_t i = 0; i < n; i += chunk) { rx.process(iq + i, std::min(chunk, n - i)); }
        res.framesOk = (int)rx.framesOk;
        res.framesBad = (int)rx.framesBad;
        // synced: at least one CRC-clean extended squitter / all-call (corrected and AP frames need a known address anyway)
        res.synced = rx.framesOk > 0;
        // label: aircraft with the most messages, prefer one with a callsign
        const adsb::Aircraft* best = nullptr;
        for (auto& [k, ac] : rx.aircraft) {
            if (!best || (ac.callsign.empty() == best->callsign.empty() ? ac.msgs > best->msgs : !ac.callsign.empty())) { best = &ac; }
        }
        if (best) {
            res.label = "ADS-B " + adsb::icaoHex(best->icao);
            if (!best->callsign.empty()) { res.label += " " + best->callsign; }
            if (rx.aircraft.size() > 1) { res.label += " +" + std::to_string(rx.aircraft.size() - 1); }
        }
        return res;
    }
}
