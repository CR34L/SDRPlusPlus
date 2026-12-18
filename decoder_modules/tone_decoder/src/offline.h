#pragma once
// Offline tone decoder (DTMF / 5-tone / CTCSS / DCS) for Signal Analysis.
// Standard library only; uses the same DSP classes as the live module (tone_dsp.h).
#include <complex>
#include <algorithm>
#include <cstddef>
#include <cstdio>
#include <string>
#include <vector>
#include "tone_dsp.h"

namespace tone_decoder_offline {
    struct Result {
        bool synced = false;
        int framesOk = 0, framesBad = 0;
        std::string system;
        std::string label;
        std::string text;
    };

    // iq: complex baseband centred on the NFM channel, any sample rate. Thread-safe (no shared state).
    inline Result decode(const std::complex<float>* iq, size_t n, double fs) {
        Result res;
        res.system = "Tones (DTMF / 5-tone / CTCSS / DCS)";
        if (!iq || n == 0 || fs <= 0) { return res; }

        std::vector<tonedec::Event> events;
        tonedec::ToneDecoder dec;
        dec.init(fs);
        dec.onEvent = [&events](const tonedec::Event& e) { events.push_back(e); };
        // feed in blocks to bound the internal audio buffer
        const size_t blk = 65536;
        for (size_t i = 0; i < n; i += blk) { dec.processIQ(iq + i, std::min(blk, n - i)); }
        dec.flush();

        std::string selcall, dtmf, dcs, ctcss;
        for (auto& e : events) {
            char line[128];
            snprintf(line, sizeof(line), "%.2fs %s %s\n", e.t, e.type.c_str(), e.value.c_str());
            res.text += line;
            if (e.type == "Follow-up") { continue; }
            res.framesOk++;
            if (e.type == "5-tone" && selcall.empty()) { selcall = e.value; }
            else if (e.type == "DTMF" && dtmf.empty()) { dtmf = "DTMF " + e.value; }
            else if (e.type == "DCS" && dcs.empty()) { dcs = "DCS " + e.value.substr(0, 4); }
            else if (e.type == "CTCSS" && ctcss.empty()) { ctcss = "CTCSS " + e.value; }
        }
        res.synced = res.framesOk > 0;

        std::string primary = !selcall.empty() ? selcall : !dtmf.empty() ? dtmf : !dcs.empty() ? dcs : ctcss;
        std::string sub = !dcs.empty() ? dcs : ctcss;
        res.label = primary;
        if (!sub.empty() && sub != primary && primary.size() + 3 + sub.size() <= 40) { res.label += " / " + sub; }
        if (res.label.size() > 40) { res.label.resize(40); }
        return res;
    }
}
