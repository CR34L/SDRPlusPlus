#pragma once
#include <string>
#include <vector>
#include <cstring>
#include <cmath>
#include <algorithm>

// Known radio systems by modulation, symbol rate, occupied bandwidth and frequency.
// digital_analyzer finds the modulation and the symbol rate; this table names the
// systems that use them. One line per system (or system mode); to add one, append
// a line to TABLE. Modulation names are the ones digital_analyzer reports:
//   BPSK QPSK OQPSK pi/4-DQPSK 8PSK 16QAM 2FSK 4FSK GMSK GFSK AFSK OOK/ASK OFDM Chirp
//   "FM (analog)" "AM (analog)"
// For OFDM the "rate" is the subcarrier spacing in Hz.
namespace system_table {
    struct Band { double lo, hi; };  // Hz

    struct Entry {
        const char* name;
        const char* mods;         // modulation names separated by '|'
        double rate;              // Bd (OFDM: subcarrier spacing in Hz), 0 = any
        double rateMax;           // > 0: the rate is the range [rate, rateMax]
        double bwMin, bwMax;      // occupied bandwidth in Hz, 0 = don't check
        std::vector<Band> bands;  // where the system is found; empty = anywhere
        bool bandRequired;        // only report it inside one of the bands
    };

    static constexpr double k = 1e3, M = 1e6, G = 1e9;
    static const double RATE_TOL = 0.025;  // symbol rate tolerance (2.5 %)

    inline const std::vector<Entry>& table() {
        static const std::vector<Band> TETRA_BANDS = { { 380 * M, 400 * M }, { 410 * M, 430 * M }, { 450 * M, 470 * M }, { 870 * M, 876 * M }, { 915 * M, 921 * M } };
        static const std::vector<Band> PMR_BANDS = { { 66 * M, 88 * M }, { 136 * M, 174 * M }, { 400 * M, 470 * M }, { 806 * M, 870 * M } };
        static const std::vector<Band> ISM_BANDS = { { 433.05 * M, 434.79 * M }, { 863 * M, 870 * M }, { 902 * M, 928 * M }, { 314 * M, 316 * M } };
        static const std::vector<Band> L_BAND_SAT = { { 1525 * M, 1559 * M } };
        static const std::vector<Band> WX_137 = { { 137 * M, 138 * M } };
        static const std::vector<Band> ISM_24 = { { 2400 * M, 2483.5 * M } };
        static const std::vector<Entry> TABLE = {
            // ---- land mobile radio ----
            { "TETRA", "pi/4-DQPSK", 18000, 0, 15 * k, 30 * k, TETRA_BANDS, false },
            { "P25 Phase 1 (C4FM)", "4FSK", 4800, 0, 6 * k, 13 * k, PMR_BANDS, false },
            { "DMR", "4FSK", 4800, 0, 6 * k, 13 * k, PMR_BANDS, false },
            { "NXDN96", "4FSK", 4800, 0, 6 * k, 13 * k, PMR_BANDS, false },
            { "YSF (C4FM)", "4FSK", 4800, 0, 6 * k, 13 * k, { { 144 * M, 148 * M }, { 430 * M, 440 * M } }, false },
            { "M17", "4FSK", 4800, 0, 6 * k, 11 * k, { { 144 * M, 148 * M }, { 430 * M, 440 * M } }, false },
            { "NXDN48", "4FSK", 2400, 0, 3 * k, 7.5 * k, PMR_BANDS, false },
            { "dPMR", "4FSK", 2400, 0, 3 * k, 7.5 * k, { { 446.1 * M, 446.2 * M }, { 136 * M, 174 * M }, { 400 * M, 470 * M } }, false },
            { "FLEX 6400 (pager)", "4FSK", 3200, 0, 0, 0, {}, false },
            { "P25 Phase 2 (H-CPM)", "4FSK", 6000, 0, 6 * k, 13 * k, PMR_BANDS, false },
            { "P25 Phase 1 (CQPSK / LSM)", "pi/4-DQPSK", 4800, 0, 4 * k, 10 * k, PMR_BANDS, false },
            { "P25 Phase 2 (H-DQPSK)", "pi/4-DQPSK", 6000, 0, 5 * k, 12 * k, PMR_BANDS, false },
            { "D-STAR", "GMSK", 4800, 0, 4 * k, 9 * k, { { 144 * M, 148 * M }, { 430 * M, 440 * M }, { 1240 * M, 1300 * M } }, false },
            { "TETRAPOL", "GMSK", 8000, 0, 6 * k, 12.5 * k, { { 70 * M, 90 * M }, { 380 * M, 400 * M } }, false },
            // ---- cellular, cordless, short range ----
            { "GSM", "GMSK", 270833, 0, 150 * k, 300 * k, { { 869 * M, 894 * M }, { 925 * M, 960 * M }, { 1805 * M, 1880 * M }, { 880 * M, 915 * M }, { 1710 * M, 1785 * M }, { 824 * M, 849 * M } }, false },
            { "DECT", "GMSK|GFSK", 1152000, 0, 0.8 * M, 1.8 * M, { { 1880 * M, 1900 * M }, { 1920 * M, 1930 * M } }, false },
            { "Bluetooth (BR)", "GFSK", 1 * M, 0, 0.6 * M, 1.3 * M, ISM_24, false },
            { "Bluetooth LE", "GMSK|GFSK", 1 * M, 0, 0.8 * M, 1.6 * M, ISM_24, false },
            { "Bluetooth LE 2M", "GMSK|GFSK", 2 * M, 0, 1.5 * M, 3 * M, ISM_24, false },
            { "ZigBee / 802.15.4", "OQPSK|GMSK", 1 * M, 0, 1.5 * M, 3 * M, ISM_24, false },
            { "Wi-Fi (OFDM)", "OFDM", 312500, 0, 15 * M, 0, { { 2400 * M, 2500 * M }, { 5150 * M, 5900 * M } }, false },
            { "LTE / 5G NR", "OFDM", 15000, 0, 1.1 * M, 0, {}, false },
            { "5G NR (30 kHz)", "OFDM", 30000, 0, 5 * M, 0, {}, false },
            // ---- maritime, aviation ----
            { "AIS (ships)", "GMSK", 9600, 0, 0, 25 * k, { { 161.95 * M, 162.05 * M } }, false },
            { "VDL Mode 2 (aircraft data)", "8PSK", 10500, 0, 0, 25 * k, { { 118 * M, 137 * M } }, false },
            { "ACARS (aircraft data, 2400 Bd MSK on AM)", "AM (analog)|OOK/ASK|2FSK|GMSK", 2400, 0, 0, 12 * k, { { 129 * M, 137 * M } }, true },
            { "ADS-B / Mode S (aircraft)", "OOK/ASK", 0, 0, 0, 0, { { 1089 * M, 1091 * M } }, true },
            { "NAVTEX / SITOR", "2FSK", 100, 0, 0, 1 * k, { { 0.49 * M, 0.52 * M }, { 4 * M, 30 * M } }, false },
            { "EPIRB / PLB 406 MHz", "BPSK", 400, 0, 0, 0, { { 406 * M, 406.1 * M } }, false },
            // ---- paging, telemetry, data ----
            { "POCSAG (pager)", "2FSK", 512, 0, 0, 0, {}, false },
            { "POCSAG (pager)", "2FSK", 1200, 0, 0, 0, {}, false },
            { "POCSAG (pager)", "2FSK", 2400, 0, 0, 0, {}, false },
            { "FLEX (pager)", "2FSK", 1600, 0, 0, 0, {}, false },
            { "RTTY", "2FSK", 45.45, 50, 0, 2 * k, {}, false },
            { "Radiosonde (RS41)", "GFSK|GMSK|2FSK", 4800, 0, 0, 0, { { 400 * M, 406.1 * M } }, false },
            { "Packet 9600 (G3RUH)", "2FSK|GMSK", 9600, 0, 0, 0, { { 144 * M, 148 * M }, { 430 * M, 440 * M } }, false },
            { "APRS / AX.25 packet (1200 Bd AFSK)", "AFSK", 1200, 0, 0, 0, {}, false },
            { "Wireless M-Bus (S mode)", "2FSK", 32768, 0, 0, 0, { { 868.2 * M, 868.4 * M } }, false },
            { "Wireless M-Bus (T/C mode)", "2FSK", 100000, 0, 0, 0, { { 868.9 * M, 869.0 * M } }, false },
            { "ISM FSK sensor / remote", "2FSK|GFSK|GMSK", 0, 0, 0, 0, ISM_BANDS, true },
            { "ISM OOK remote / sensor", "OOK/ASK", 0, 0, 0, 0, ISM_BANDS, true },
            { "LoRa", "Chirp", 0, 0, 0, 0, {}, false },
            { "Wi-Fi / Bluetooth band (other)", "GFSK|GMSK|OFDM|QPSK|BPSK", 0, 0, 0, 0, ISM_24, true },
            // ---- satellites ----
            { "Inmarsat-C / STD-C", "BPSK", 1200, 0, 0, 0, L_BAND_SAT, false },
            { "Inmarsat Aero (P/R channel)", "BPSK", 600, 0, 0, 0, L_BAND_SAT, true },
            { "Inmarsat Aero (P/R channel)", "BPSK|OQPSK", 1200, 0, 0, 0, L_BAND_SAT, true },
            { "Inmarsat Aero (C channel)", "OQPSK", 5250, 0, 0, 0, L_BAND_SAT, true },
            { "Iridium (DE-QPSK)", "QPSK", 25000, 0, 0, 0, { { 1616 * M, 1626.5 * M } }, false },
            { "Iridium (DE-BPSK)", "BPSK", 25000, 0, 0, 0, { { 1616 * M, 1626.5 * M } }, false },
            { "Meteor-M LRPT", "QPSK|OQPSK", 72000, 0, 0, 0, WX_137, false },
            { "Meteor-M LRPT (80k)", "OQPSK|QPSK", 80000, 0, 0, 0, WX_137, false },
            { "Orbcomm", "BPSK", 4800, 0, 0, 0, WX_137, false },
            { "NOAA APT (weather image)", "FM (analog)", 0, 0, 25 * k, 50 * k, WX_137, true },
            { "NOAA HRPT", "BPSK", 665400, 0, 0, 0, { { 1698 * M, 1708 * M } }, false },
            { "Metop AHRPT", "QPSK", 2333333, 0, 0, 0, { { 1700 * M, 1703 * M } }, false },
            { "GOES LRIT", "BPSK", 293883, 0, 0, 0, { { 1690 * M, 1695 * M } }, false },
            { "GOES HRIT", "BPSK", 927000, 0, 0, 0, { { 1690 * M, 1695 * M } }, false },
            { "DVB-S / DVB-S2", "QPSK|8PSK", 1 * M, 45 * M, 0, 0, { { 950 * M, 2150 * M }, { 10.7 * G, 12.75 * G } }, false },
            // ---- broadcast ----
            { "DAB / DAB+", "OFDM", 1000, 0, 1.3 * M, 1.7 * M, { { 174 * M, 240 * M } }, false },
            { "DVB-T (2k)", "OFDM", 4464, 0, 5 * M, 8 * M, {}, false },
            { "DVB-T (8k)", "OFDM", 1116, 0, 5 * M, 8 * M, {}, false },
            { "DRM", "OFDM", 41.66, 47, 4 * k, 20 * k, {}, false },
            { "FM broadcast", "FM (analog)", 0, 0, 80 * k, 0, { { 87.5 * M, 108 * M } }, true },
            { "Airband voice", "AM (analog)", 0, 0, 0, 12 * k, { { 118 * M, 137 * M } }, true },
            { "AM broadcast", "AM (analog)", 0, 0, 0, 12 * k, { { 0.148 * M, 30 * M } }, true },
        };
        return TABLE;
    }

    // rates worth snapping to: every rate of the table plus common data rates
    inline const std::vector<double>& knownRates() {
        static std::vector<double> rates;
        if (rates.empty()) {
            for (double r : { 45.45, 50.0, 100.0, 300.0, 600.0, 1200.0, 2400.0, 3600.0, 4800.0, 9600.0, 19200.0, 38400.0, 76800.0,
                              16000.0, 36000.0, 50000.0, 64000.0, 128000.0, 250000.0, 500000.0 }) {
                rates.push_back(r);
            }
            for (const Entry& e : table()) {
                if (e.rate > 0 && e.rateMax <= 0 && strcmp(e.mods, "OFDM") != 0) { rates.push_back(e.rate); }
            }
            std::sort(rates.begin(), rates.end());
            rates.erase(std::unique(rates.begin(), rates.end()), rates.end());
        }
        return rates;
    }

    // the known rate within tol (relative) of r, else r
    inline double snapRate(double r, double tol = 0.012) {
        double best = r, bestErr = tol;
        for (double s : knownRates()) {
            const double e = fabs(r - s) / s;
            if (e <= bestErr) { best = s; bestErr = e; }
        }
        return best;
    }

    inline bool hasMod(const char* list, const std::string& m) {
        std::string l = list;
        size_t p = 0;
        while (p <= l.size()) {
            size_t q = l.find('|', p);
            if (q == std::string::npos) { q = l.size(); }
            if (l.compare(p, q - p, m) == 0) { return true; }
            p = q + 1;
        }
        return false;
    }

    // systems matching modulation, rate (Bd; OFDM: subcarrier spacing), occupied
    // bandwidth and frequency (0 = unknown), best first, at most maxN
    inline std::vector<std::string> match(const std::string& mod, double rate, double bw, double freq, int maxN = 4) {
        struct Hit { std::string name; int score; };
        std::vector<Hit> hits;
        for (const Entry& e : table()) {
            if (!hasMod(e.mods, mod)) { continue; }
            if (e.rate > 0) {
                if (rate <= 0) { continue; }
                const double lo = e.rate * (1 - RATE_TOL), hi = (e.rateMax > 0 ? e.rateMax : e.rate) * (1 + RATE_TOL);
                if (rate < lo || rate > hi) { continue; }
            }
            // the measured width is rough: generous margins
            if (bw > 0 && e.bwMin > 0 && bw < 0.6 * e.bwMin) { continue; }
            if (bw > 0 && e.bwMax > 0 && bw > 1.5 * e.bwMax) { continue; }
            int score = 1 + (e.rate > 0 ? 1 : 0);
            if (!e.bands.empty() && freq > 0) {
                bool inBand = false;
                for (const Band& b : e.bands) { inBand |= freq >= b.lo && freq <= b.hi; }
                if (inBand) { score += 3; }
                else if (e.bandRequired) { continue; }
            }
            else if (e.bandRequired) { continue; }
            bool dup = false;
            for (auto& h : hits) { if (h.name == e.name) { h.score = std::max(h.score, score); dup = true; } }
            if (!dup) { hits.push_back({ e.name, score }); }
        }
        std::stable_sort(hits.begin(), hits.end(), [](const Hit& a, const Hit& b) { return a.score > b.score; });
        std::vector<std::string> out;
        for (auto& h : hits) {
            if ((int)out.size() >= maxN) { break; }
            out.push_back(h.name);
        }
        return out;
    }
}
