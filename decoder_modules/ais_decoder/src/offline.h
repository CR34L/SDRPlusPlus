#pragma once
// Offline AIS decoder for Signal Analysis. Standard library only (ais_dsp.h / ais_parser.h are std only too).
#include <complex>
#include <map>
#include <string>
#include <vector>
#include "ais_dsp.h"
#include "ais_parser.h"

namespace ais_decoder_offline {
    struct Result {
        bool synced = false;
        int framesOk = 0, framesBad = 0;
        std::string system;
        std::string label;
        std::string text;
    };

    // iq centred on the signal. With enough bandwidth the channels 25 kHz below and above are
    // decoded too, so a recording centred between AIS 1 and AIS 2 (162.000 MHz) works as well.
    inline Result decode(const std::complex<float>* iq, size_t n, double fs) {
        Result res;
        res.system = "AIS";
        std::vector<double> offsets = { 0.0 };
        if (fs >= 70000.0) {
            offsets.push_back(-25000.0);
            offsets.push_back(25000.0);
        }
        static const char* offName[3] = { "0", "-25k", "+25k" };

        struct Vessel {
            int count = 0;
            std::string name;
        };
        std::map<uint32_t, Vessel> vessels;
        uint32_t lastMmsi = 0;

        ais::Receiver rx(fs, offsets);
        rx.onMessage = [&](int ch, const std::vector<uint8_t>& payload) {
            ais::Message m;
            if (!ais::parse(payload, m)) { return; }
            Vessel& v = vessels[m.mmsi];
            v.count++;
            if (!m.name.empty()) { v.name = m.name; }
            lastMmsi = m.mmsi;
            std::string line = "[" + std::string(offName[ch]) + "] " + std::to_string(m.mmsi) + " t" + std::to_string(m.type) + " " + m.summary;
            res.text += line + "\n";
        };
        // feed in blocks
        const size_t block = 65536;
        for (size_t i = 0; i < n; i += block) { rx.process(iq + i, std::min(block, n - i)); }

        res.framesOk = (int)rx.framesOk();
        res.framesBad = (int)rx.framesBad();
        res.synced = res.framesOk > 0;
        if (res.synced) {
            // prefer a vessel with a known name, else the most recent one
            uint32_t mmsi = lastMmsi;
            for (auto& [k, v] : vessels) {
                if (!v.name.empty()) { mmsi = k; break; }
            }
            std::string label = "AIS " + std::to_string(mmsi);
            if (!vessels[mmsi].name.empty()) { label += " " + vessels[mmsi].name; }
            if (vessels.size() > 1) { label += " +" + std::to_string(vessels.size() - 1); }
            if (label.size() > 40) { label.resize(40); }
            res.label = label;
        }
        return res;
    }
}
