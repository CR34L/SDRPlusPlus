#pragma once
// CR34L: what is usually transmitted where. Works with every band plan: the
// waterfall band bar and the Band Plan menu look a frequency up here and show
// the common modulation, bandwidth, channel step and the sub-band plan.
// Amateur sub-bands follow the IARU Region 1 band plan (Europe).
#include <cstring>
#include <string>
#include <cctype>
#include <algorithm>

namespace bandinfo {
    // radio modes, same order as RADIO_IFACE_MODE_* (radio_interface.h)
    enum { NFM, WFM, AM, DSB, USB, CW, LSB, RAW, NONE = -1 };

    struct Seg {
        double lo, hi;    // Hz
        const char* use;  // what happens there
        int mode;         // radio mode to listen with (NONE = not a voice segment)
        float bw;         // Hz, receiver bandwidth for that mode
    };

    struct Info {
        double lo, hi;          // Hz
        const char* name;
        const char* modulation; // common modulations
        const char* bandwidth;  // typical occupied bandwidth
        const char* step;       // channel raster
        const char* notes;      // well-known frequencies, rules
        int mode;               // default listening mode
        float bw;               // default receiver bandwidth
        const Seg* segs;
        int segCount;
    };

#define BI_SEGS(n, ...) static const Seg n[] = { __VA_ARGS__ };
#define BI_N(a) (int)(sizeof(a) / sizeof(a[0]))
    static const double k = 1e3, M = 1e6;

    BI_SEGS(s2200, { 135.7 * k, 137.8 * k, "CW, QRSS, WSPR (136.0-137.4 kHz)", CW, 500 })
    BI_SEGS(s630, { 472 * k, 475 * k, "CW", CW, 500 }, { 475 * k, 479 * k, "Digital (WSPR 475.6 kHz), CW", USB, 2700 })
    BI_SEGS(s160, { 1810 * k, 1838 * k, "CW (QRP 1836 kHz)", CW, 500 },
            { 1838 * k, 1843 * k, "Digital, FT8 1840 kHz", USB, 2700 },
            { 1843 * k, 2000 * k, "SSB phone (LSB)", LSB, 2700 })
    BI_SEGS(s80, { 3500 * k, 3570 * k, "CW (contest 3510-3560, QRP 3560 kHz)", CW, 500 },
            { 3570 * k, 3600 * k, "Digital: FT8 3573, RTTY, PSK31 3580 kHz", USB, 2700 },
            { 3600 * k, 3800 * k, "SSB phone (LSB), SSTV 3735 kHz", LSB, 2700 })
    BI_SEGS(s60, { 5351.5 * k, 5354 * k, "CW, narrow digital", CW, 500 },
            { 5354 * k, 5366 * k, "USB phone, FT8 5357 kHz", USB, 2700 },
            { 5366 * k, 5366.5 * k, "Weak-signal, WSPR 5364.7 kHz", USB, 2700 })
    BI_SEGS(s40, { 7000 * k, 7040 * k, "CW (QRP 7030 kHz)", CW, 500 },
            { 7040 * k, 7050 * k, "Narrow digital: PSK31 7040, RTTY", USB, 2700 },
            { 7050 * k, 7200 * k, "SSB phone (LSB), FT8 7074, SSTV 7165 kHz", LSB, 2700 })
    BI_SEGS(s30, { 10100 * k, 10130 * k, "CW only", CW, 500 },
            { 10130 * k, 10150 * k, "Digital: FT8 10136, WSPR 10138.7 kHz (no phone)", USB, 2700 })
    BI_SEGS(s20, { 14000 * k, 14070 * k, "CW (QRP 14060 kHz)", CW, 500 },
            { 14070 * k, 14099 * k, "Digital: FT8 14074, FT4 14080, RTTY, PSK31 14070 kHz", USB, 2700 },
            { 14099 * k, 14101 * k, "NCDXF beacons 14100 kHz", CW, 500 },
            { 14101 * k, 14350 * k, "SSB phone (USB), SSTV 14230, DX window 14195 kHz", USB, 2700 })
    BI_SEGS(s17, { 18068 * k, 18095 * k, "CW", CW, 500 },
            { 18095 * k, 18109 * k, "Digital: FT8 18100 kHz", USB, 2700 },
            { 18109 * k, 18111 * k, "NCDXF beacons 18110 kHz", CW, 500 },
            { 18111 * k, 18168 * k, "SSB phone (USB)", USB, 2700 })
    BI_SEGS(s15, { 21000 * k, 21070 * k, "CW", CW, 500 },
            { 21070 * k, 21149 * k, "Digital: FT8 21074, FT4 21140 kHz", USB, 2700 },
            { 21149 * k, 21151 * k, "NCDXF beacons 21150 kHz", CW, 500 },
            { 21151 * k, 21450 * k, "SSB phone (USB), SSTV 21340 kHz", USB, 2700 })
    BI_SEGS(s12, { 24890 * k, 24915 * k, "CW", CW, 500 },
            { 24915 * k, 24929 * k, "Digital: FT8 24915 kHz", USB, 2700 },
            { 24929 * k, 24931 * k, "NCDXF beacons 24930 kHz", CW, 500 },
            { 24931 * k, 24990 * k, "SSB phone (USB)", USB, 2700 })
    BI_SEGS(sCB, { 26565 * k, 26955 * k, "Channels 41-80 (DE), FM", NFM, 10000 },
            { 26955 * k, 27405 * k, "Channels 1-40: FM/AM; ch 9 27.065 emergency, ch 19 27.185 road, SSB usually ch 36-40 (27.355-27.405)", NFM, 10000 })
    BI_SEGS(s10, { 28000 * k, 28070 * k, "CW", CW, 500 },
            { 28070 * k, 28190 * k, "Digital: FT8 28074, FT4 28180 kHz", USB, 2700 },
            { 28190 * k, 28225 * k, "Beacons (NCDXF 28200 kHz)", CW, 500 },
            { 28225 * k, 29200 * k, "SSB phone (USB), SSTV 28680 kHz", USB, 2700 },
            { 29200 * k, 29300 * k, "All modes, packet", USB, 2700 },
            { 29300 * k, 29510 * k, "Satellite downlinks", USB, 2700 },
            { 29510 * k, 29700 * k, "FM: simplex 29.600, repeaters out 29.620-29.680 (in -100 kHz)", NFM, 12000 })
    BI_SEGS(s6, { 50000 * k, 50100 * k, "CW, beacons 50.0-50.08", CW, 500 },
            { 50100 * k, 50500 * k, "SSB (USB) calling 50.150, FT8 50.313 MHz", USB, 2700 },
            { 50500 * k, 52000 * k, "FM / digital, FM calling 51.510 MHz", NFM, 12500 })
    BI_SEGS(s4, { 70000 * k, 70150 * k, "Beacons, CW", CW, 500 },
            { 70150 * k, 70250 * k, "SSB (USB) calling 70.200 MHz", USB, 2700 },
            { 70250 * k, 70500 * k, "FM, FM calling 70.450 MHz", NFM, 12500 })
    BI_SEGS(s2m, { 144000 * k, 144150 * k, "CW, EME 144.000-144.035", CW, 500 },
            { 144150 * k, 144400 * k, "SSB (USB), FT8 144.174, calling 144.300 MHz", USB, 2700 },
            { 144400 * k, 144490 * k, "Beacons", CW, 500 },
            { 144500 * k, 144794 * k, "All modes, digital voice (D-STAR/DMR/C4FM)", NFM, 12500 },
            { 144794 * k, 144990 * k, "Packet / APRS 144.800 MHz (AFSK 1200 Bd)", NFM, 12500 },
            { 145000 * k, 145194 * k, "Repeater inputs (-600 kHz)", NFM, 12500 },
            { 145194 * k, 145594 * k, "FM simplex, calling 145.500 MHz", NFM, 12500 },
            { 145594 * k, 145800 * k, "Repeater outputs 145.600-145.7875 MHz", NFM, 12500 },
            { 145800 * k, 146000 * k, "Satellites (ISS 145.800 FM, APRS 145.825)", NFM, 12500 })
    BI_SEGS(s70, { 430000 * k, 432000 * k, "Repeater inputs (-7.6 MHz), packet / digital", NFM, 12500 },
            { 432000 * k, 432100 * k, "CW, EME", CW, 500 },
            { 432100 * k, 432400 * k, "SSB (USB), calling 432.200 MHz", USB, 2700 },
            { 432400 * k, 432500 * k, "Beacons", CW, 500 },
            { 432500 * k, 433400 * k, "All modes, digital voice", NFM, 12500 },
            { 433400 * k, 433600 * k, "FM simplex, calling 433.500 MHz", NFM, 12500 },
            { 433600 * k, 435000 * k, "All modes, ISM / LPD 433.05-434.79 shares this", NFM, 12500 },
            { 435000 * k, 438000 * k, "Satellites (FM, SSB, telemetry)", NFM, 12500 },
            { 438000 * k, 440000 * k, "Repeater outputs 438.650-439.425, DMR/C4FM, packet", NFM, 12500 })
    BI_SEGS(s23, { 1240 * M, 1296 * M, "ATV, digital, repeater inputs", NFM, 12500 },
            { 1296 * M, 1296.15 * M, "CW, EME", CW, 500 },
            { 1296.15 * M, 1296.8 * M, "SSB (USB), calling 1296.200 MHz", USB, 2700 },
            { 1296.8 * M, 1297 * M, "Beacons", CW, 500 },
            { 1297 * M, 1300 * M, "FM simplex 1297.500, repeaters out 1298-1300 (in -28 MHz)", NFM, 12500 })
    BI_SEGS(sAir, { 118 * M, 121.4 * M, "Tower / approach", AM, 8000 },
            { 121.4 * M, 121.6 * M, "121.500 MHz emergency (guard)", AM, 8000 },
            { 121.6 * M, 131.4 * M, "ATC / area control", AM, 8000 },
            { 131.4 * M, 132 * M, "ACARS 131.525 / 131.725 / 131.825 MHz (2400 Bd MSK on AM)", AM, 8000 },
            { 132 * M, 136.7 * M, "ATC / area control", AM, 8000 },
            { 136.7 * M, 137 * M, "VDL Mode 2 136.725-136.975 MHz (D8PSK 10.5 kSym/s)", RAW, 25000 })
    BI_SEGS(sMar, { 156 * M, 156.79 * M, "Ship / port channels", NFM, 12500 },
            { 156.79 * M, 156.81 * M, "Ch 16 156.800 MHz distress and calling", NFM, 12500 },
            { 156.81 * M, 161.95 * M, "Ship / port / duplex channels; ch 70 156.525 DSC", NFM, 12500 },
            { 161.95 * M, 162.05 * M, "AIS 161.975 / 162.025 MHz (GMSK 9600 Bd)", RAW, 62500 })
    BI_SEGS(sPmr, { 446.0 * M, 446.1 * M, "Analog FM ch 1-8 (446.00625 + n*12.5 kHz)", NFM, 12500 },
            { 446.1 * M, 446.2 * M, "Analog FM ch 9-16 / dPMR446, DMR446 (digital)", NFM, 12500 })

    static const Info INFOS[] = {
        { 135.7 * k, 137.8 * k, "2200m amateur", "CW, QRSS, WSPR", "< 200 Hz", "-", "Very slow CW and beacons", CW, 500, s2200, BI_N(s2200) },
        { 148.5 * k, 283.5 * k, "Longwave broadcast", "AM", "9 kHz", "9 kHz", "Also DCF77 77.5 kHz (time), NDB beacons below", AM, 9000, nullptr, 0 },
        { 472 * k, 479 * k, "630m amateur", "CW, WSPR, digital", "< 500 Hz", "-", "WSPR 475.6 kHz", CW, 500, s630, BI_N(s630) },
        { 526.5 * k, 1606.5 * k, "Mediumwave broadcast", "AM (DRM rare)", "9 kHz", "9 kHz (Region 1), 10 kHz (Americas)", "Best at night", AM, 9000, nullptr, 0 },
        { 1810 * k, 2000 * k, "160m amateur", "CW, LSB, FT8", "CW 0.5 kHz, SSB 2.7 kHz", "-", "SSB below 10 MHz is LSB", LSB, 2700, s160, BI_N(s160) },
        { 2045 * k, 2300 * k, "Maritime MF", "USB, DSC, NAVTEX", "3 kHz", "-", "2182 kHz distress (USB)", USB, 3000, nullptr, 0 },
        { 2300 * k, 2495 * k, "120m broadcast (tropical)", "AM", "9 kHz", "5 kHz", "", AM, 9000, nullptr, 0 },
        { 3200 * k, 3400 * k, "90m broadcast (tropical)", "AM", "9 kHz", "5 kHz", "", AM, 9000, nullptr, 0 },
        { 3900 * k, 4000 * k, "75m broadcast", "AM", "9 kHz", "5 kHz", "", AM, 9000, nullptr, 0 },
        { 4750 * k, 5060 * k, "60m broadcast (tropical)", "AM", "9 kHz", "5 kHz", "", AM, 9000, nullptr, 0 },
        { 3500 * k, 3800 * k, "80m amateur", "CW, LSB, digital", "CW 0.5 kHz, SSB 2.7 kHz", "-", "SSB below 10 MHz is LSB", LSB, 2700, s80, BI_N(s80) },
        { 5351.5 * k, 5366.5 * k, "60m amateur", "CW, USB, FT8", "max 2.8 kHz", "-", "USB on 60m by convention, 15 W EIRP", USB, 2700, s60, BI_N(s60) },
        { 5900 * k, 6200 * k, "49m broadcast", "AM, DRM", "AM 9 kHz, DRM 10 kHz", "5 kHz", "", AM, 9000, nullptr, 0 },
        { 7000 * k, 7200 * k, "40m amateur", "CW, LSB, digital", "CW 0.5 kHz, SSB 2.7 kHz", "-", "SSB below 10 MHz is LSB", LSB, 2700, s40, BI_N(s40) },
        { 7200 * k, 7450 * k, "41m broadcast", "AM, DRM", "AM 9 kHz, DRM 10 kHz", "5 kHz", "", AM, 9000, nullptr, 0 },
        { 9400 * k, 9900 * k, "31m broadcast", "AM, DRM", "AM 9 kHz, DRM 10 kHz", "5 kHz", "", AM, 9000, nullptr, 0 },
        { 10100 * k, 10150 * k, "30m amateur", "CW, digital (no phone)", "CW 0.5 kHz, digital 2.7 kHz", "-", "No SSB phone on 30m", CW, 500, s30, BI_N(s30) },
        { 11600 * k, 12100 * k, "25m broadcast", "AM, DRM", "AM 9 kHz, DRM 10 kHz", "5 kHz", "", AM, 9000, nullptr, 0 },
        { 13570 * k, 13870 * k, "22m broadcast", "AM, DRM", "AM 9 kHz", "5 kHz", "", AM, 9000, nullptr, 0 },
        { 14000 * k, 14350 * k, "20m amateur", "CW, USB, digital", "CW 0.5 kHz, SSB 2.7 kHz", "-", "Main DX band; SSB above 10 MHz is USB", USB, 2700, s20, BI_N(s20) },
        { 15100 * k, 15800 * k, "19m broadcast", "AM, DRM", "AM 9 kHz", "5 kHz", "", AM, 9000, nullptr, 0 },
        { 17480 * k, 17900 * k, "16m broadcast", "AM, DRM", "AM 9 kHz", "5 kHz", "", AM, 9000, nullptr, 0 },
        { 18068 * k, 18168 * k, "17m amateur", "CW, USB, digital", "CW 0.5 kHz, SSB 2.7 kHz", "-", "No contests (WARC band)", USB, 2700, s17, BI_N(s17) },
        { 18900 * k, 19020 * k, "15m broadcast", "AM, DRM", "AM 9 kHz", "5 kHz", "", AM, 9000, nullptr, 0 },
        { 21000 * k, 21450 * k, "15m amateur", "CW, USB, digital", "CW 0.5 kHz, SSB 2.7 kHz", "-", "", USB, 2700, s15, BI_N(s15) },
        { 21450 * k, 21850 * k, "13m broadcast", "AM, DRM", "AM 9 kHz", "5 kHz", "", AM, 9000, nullptr, 0 },
        { 24890 * k, 24990 * k, "12m amateur", "CW, USB, digital (FT8)", "CW 0.5 kHz, SSB 2.7 kHz", "-", "No contests (WARC band); open mostly near solar maximum", USB, 2700, s12, BI_N(s12) },
        { 25670 * k, 26100 * k, "11m broadcast", "AM, DRM", "AM 9 kHz", "5 kHz", "", AM, 9000, nullptr, 0 },
        { 26565 * k, 27405 * k, "CB radio 11m", "FM, AM, SSB", "FM/AM 10 kHz, SSB 2.7 kHz", "10 kHz", "80 channels in DE; ch 9 emergency, ch 19 road; 27.120 ISM", NFM, 10000, sCB, BI_N(sCB) },
        { 28000 * k, 29700 * k, "10m amateur", "CW, USB, digital, FM", "CW 0.5, SSB 2.7, FM 10 kHz", "FM 10 kHz", "FM and repeaters above 29.5 MHz", USB, 2700, s10, BI_N(s10) },
        { 50000 * k, 52000 * k, "6m amateur", "CW, USB, FM, FT8", "SSB 2.7 kHz, FM 12.5 kHz", "FM 10/12.5 kHz", "Sporadic-E in summer", USB, 2700, s6, BI_N(s6) },
        { 70000 * k, 70500 * k, "4m amateur", "USB, FM", "SSB 2.7 kHz, FM 12.5 kHz", "12.5 kHz", "In DE only 70.150-70.200 MHz", NFM, 12500, s4, BI_N(s4) },
        { 84015 * k, 87275 * k, "BOS 4m (DE)", "FM", "12.5 kHz", "20 kHz", "Analog public safety, mostly replaced by TETRA", NFM, 12500, nullptr, 0 },
        { 54 * M, 88 * M, "TV VHF low (Americas)", "ATSC 8VSB / ATSC 3.0 OFDM", "6 MHz", "6 MHz", "Channels 2-6", RAW, 0, nullptr, 0 },
        { 87.5 * M, 108 * M, "FM broadcast", "WFM stereo + RDS", "~200 kHz", "100 kHz (50 kHz)", "RDS on 57 kHz subcarrier", WFM, 150000, nullptr, 0 },
        { 108 * M, 118 * M, "Aero navigation (VOR / ILS)", "AM (VOR, ILS localizer)", "~25 kHz", "50 kHz", "Morse ident at 1020 Hz; ILS 108.1-111.95 MHz", AM, 10000, nullptr, 0 },
        { 118 * M, 137 * M, "Airband voice", "AM; ACARS (MSK on AM), VDL2 (D8PSK)", "AM 6-8 kHz", "8.33 kHz (Europe), 25 kHz", "121.500 MHz emergency", AM, 8000, sAir, BI_N(sAir) },
        { 136.7 * M, 137 * M, "Air datalink (VDL Mode 2)", "D8PSK 10.5 kSym/s (VDL2), CPDLC", "25 kHz", "25 kHz", "Common channel 136.975 MHz; use the VDL2 decoder", RAW, 25000, nullptr, 0 },
        { 137 * M, 138 * M, "Weather satellites", "Meteor LRPT (QPSK 72 kbit), NOAA APT (FM)", "LRPT ~120 kHz, APT 34-40 kHz", "-", "Meteor-M 137.100 / 137.900 MHz; NOAA APT ended 2025", NFM, 38000, nullptr, 0 },
        { 144 * M, 146 * M, "2m amateur", "FM, USB, CW, digital voice, APRS", "FM 12.5 kHz, SSB 2.7 kHz", "12.5 kHz", "Calling FM 145.500, SSB 144.300, APRS 144.800 MHz", NFM, 12500, s2m, BI_N(s2m) },
        { 149.025 * M, 149.115625 * M, "Freenet (DE)", "FM", "12.5 kHz", "12.5 kHz", "6 channels 149.025-149.0875 MHz, licence-free", NFM, 12500, nullptr, 0 },
        { 151.82 * M, 154.6 * M, "MURS (US)", "FM", "11.25 kHz", "-", "5 licence-free channels 151.820-154.600 MHz", NFM, 11250, nullptr, 0 },
        { 156 * M, 162.05 * M, "Marine VHF", "FM; DSC; AIS (GMSK)", "FM 12.5-16 kHz", "25 kHz", "Ch 16 156.800 distress, ch 70 DSC, AIS 161.975/162.025", NFM, 12500, sMar, BI_N(sMar) },
        { 162.4 * M, 162.55 * M, "NOAA Weather Radio (US)", "FM, SAME alerts (AFSK)", "12.5 kHz", "25 kHz", "7 channels 162.400-162.550 MHz", NFM, 12500, nullptr, 0 },
        { 163 * M, 174 * M, "BOS 2m / pagers (DE)", "FM; POCSAG pagers (2FSK 512/1200 Bd)", "12.5 kHz", "20 kHz", "Analog public safety and alarm pagers", NFM, 12500, nullptr, 0 },
        { 174 * M, 240 * M, "DAB+", "OFDM (DAB+)", "1.536 MHz", "1.712 MHz blocks 5A-13F", "Block 5C 178.352, 11D 222.064 MHz", RAW, 1536000, nullptr, 0 },
        { 222 * M, 225 * M, "1.25m amateur (Americas)", "FM, USB", "FM 15 kHz", "20 kHz", "Not allocated in Europe", NFM, 12500, nullptr, 0 },
        { 225 * M, 400 * M, "Military air (UHF)", "AM, some FM / encrypted", "AM 6-8 kHz", "25 kHz", "243.000 MHz military guard", AM, 8000, nullptr, 0 },
        { 380 * M, 400 * M, "TETRA (BOS)", "pi/4-DQPSK, 18 kSym/s", "25 kHz", "25 kHz", "Encrypted (TEA2) for BOS", RAW, 25000, nullptr, 0 },
        { 400 * M, 406 * M, "Radiosondes", "GFSK (RS41 4800 Bd), FM", "~12 kHz", "-", "Weather balloons, launched at 00/12 UTC", NFM, 12500, nullptr, 0 },
        { 410 * M, 430 * M, "TETRA (civil)", "pi/4-DQPSK", "25 kHz", "25 kHz", "", RAW, 25000, nullptr, 0 },
        { 430 * M, 440 * M, "70cm amateur", "FM, USB, CW, DMR/C4FM/D-STAR, satellites", "FM 12.5 kHz, SSB 2.7 kHz", "12.5 kHz", "Calling FM 433.500, SSB 432.200 MHz; repeaters -7.6 MHz", NFM, 12500, s70, BI_N(s70) },
        { 433.05 * M, 434.79 * M, "ISM 433 / LPD", "OOK/ASK, 2FSK (sensors, remotes), FM (LPD)", "10-200 kHz", "LPD 25 kHz", "Weather stations, car keys: use the ISM decoder (rtl_433)", NFM, 25000, nullptr, 0 },
        { 446 * M, 446.2 * M, "PMR446", "FM, dPMR / DMR446", "12.5 kHz (digital 6.25)", "12.5 kHz", "16 channels, licence-free, 0.5 W", NFM, 12500, sPmr, BI_N(sPmr) },
        { 446.5 * M, 470 * M, "Business / pagers", "FM, DMR, POCSAG", "12.5 kHz", "12.5 / 20 kHz", "POCSAG pagers around 465.970 / 466.075 MHz", NFM, 12500, nullptr, 0 },
        { 462.55 * M, 467.725 * M, "FRS / GMRS (US)", "FM", "12.5 kHz (GMRS 20 kHz)", "12.5 / 25 kHz", "22 channels; GMRS repeaters in +5 MHz", NFM, 12500, nullptr, 0 },
        { 470 * M, 694 * M, "DVB-T2 TV", "OFDM", "7.6 MHz", "8 MHz", "", RAW, 0, nullptr, 0 },
        { 863 * M, 870 * M, "SRD 868 / ISM", "2FSK, GFSK, LoRa (CSS)", "25-250 kHz", "-", "LoRaWAN 868.1/868.3/868.5, sensors, alarms", NFM, 25000, nullptr, 0 },
        { 1089 * M, 1091 * M, "ADS-B / Mode S", "PPM 1 Mbit/s", "2 MHz", "-", "1090 MHz, needs >= 2 MS/s", RAW, 2000000, nullptr, 0 },
        { 902 * M, 928 * M, "33cm amateur / ISM (Americas)", "FM, LoRa, FHSS", "12.5 kHz - 500 kHz", "-", "Europe: GSM-R / mobile here", NFM, 12500, nullptr, 0 },
        { 1240 * M, 1300 * M, "23cm amateur", "FM, USB, CW, ATV", "FM 12.5 kHz, SSB 2.7 kHz", "12.5 / 25 kHz", "Calling SSB 1296.200, FM 1297.500 MHz", NFM, 12500, s23, BI_N(s23) },
        { 1300 * M, 2000 * M, "L band", "Satellite and navigation signals (BPSK/QPSK/spread spectrum)", "kHz to MHz", "-", "GPS 1575.42, Inmarsat 1525-1559, Iridium 1616-1626, HRPT 1698-1707 MHz", RAW, 0, nullptr, 0 },
        { 1525 * M, 1559 * M, "Inmarsat (L band)", "BPSK/OQPSK (AERO, STD-C)", "1-20 kHz", "-", "Needs a patch antenna and LNA", USB, 3000, nullptr, 0 },
        { 1575.42 * M - 1 * M, 1575.42 * M + 1 * M, "GPS L1", "BPSK spread spectrum", "2 MHz", "-", "Below the noise; not audible", RAW, 0, nullptr, 0 },
        { 1616 * M, 1626.5 * M, "Iridium", "DE-QPSK TDMA", "~40 kHz", "41.667 kHz", "", RAW, 0, nullptr, 0 },
        { 1698 * M, 1708 * M, "Weather sat HRPT", "BPSK / QPSK", "~3 MHz", "-", "Needs a dish and tracking; HRPT decoder", RAW, 3000000, nullptr, 0 },
        { 2300 * M, 2450 * M, "13cm amateur", "USB, CW, FM, ATV, QO-100 uplink", "SSB 2.7 kHz, ATV MHz", "-", "QO-100 NB uplink 2400.0-2400.5 MHz, SSB calling 2304.200", USB, 2700, nullptr, 0 },
        { 2400 * M, 2400.5 * M, "QO-100 uplink (NB)", "USB, CW, digital", "2.7 kHz", "-", "Downlink 10489.5-10490 MHz (geostationary)", USB, 2700, nullptr, 0 },
        { 2400 * M, 2483.5 * M, "ISM 2.4 GHz", "Wi-Fi (OFDM), Bluetooth (GFSK)", "1-20 MHz", "-", "", RAW, 0, nullptr, 0 },
        { 3400 * M, 3475 * M, "9cm amateur", "USB, CW, digital", "SSB 2.7 kHz", "-", "SSB calling 3400.100 MHz", USB, 2700, nullptr, 0 },
        { 5650 * M, 5850 * M, "6cm amateur", "USB, CW, ATV, QO-100 WB uplink", "SSB 2.7 kHz, ATV MHz", "-", "SSB calling 5760.100 MHz; also Wi-Fi / FPV video", USB, 2700, nullptr, 0 },
        { 10000 * M, 10500 * M, "3cm amateur", "USB, CW, QO-100 downlink", "SSB 2.7 kHz", "-", "SSB calling 10368.100, QO-100 NB 10489.5-10490 MHz", USB, 2700, nullptr, 0 },
        { 10489.5 * M, 10490 * M, "QO-100 downlink (NB)", "USB, CW, digital", "2.7 kHz", "-", "Beacons 10489.500 / 10489.800 MHz", USB, 2700, nullptr, 0 },
    };
    static const int INFO_COUNT = BI_N(INFOS);

    // bands split into many pieces, found by name (lo/hi unused)
    static const Info AERO_HF = { 0, 0, "Aeronautical HF", "USB voice; HFDL (PSK 300-1800 Bd); VOLMET", "2.8 kHz", "-",
                                  "Oceanic ATC and VOLMET weather (Shannon 3413/5505/8957 kHz); USB on all aero HF", USB, 2800, nullptr, 0 };
    static const Info MARINE_HF = { 0, 0, "Maritime HF", "USB voice; DSC, NAVTEX, RTTY/SITOR, weather fax", "3 kHz", "3 kHz (duplex pairs)",
                                    "Weather fax DWD 3855/7880/13882.5 kHz; NAVTEX 518 kHz", USB, 3000, nullptr, 0 };
    static const Info TV_ATSC = { 0, 0, "TV (ATSC, Americas)", "ATSC 1.0 8VSB / ATSC 3.0 OFDM", "6 MHz", "6 MHz", "Pilot carrier 310 kHz above the channel edge", RAW, 0, nullptr, 0 };
    static const Info MIL_SAT = { 0, 0, "Military UHF satcom", "FM, PSK (UFO / MUOS)", "5-25 kHz", "5 / 25 kHz", "Often pirated voice around 250-270 MHz", NFM, 25000, nullptr, 0 };
#undef BI_SEGS

    // the narrowest entry containing `f`
    inline const Info* at(double f) {
        const Info* best = nullptr;
        for (int i = 0; i < INFO_COUNT; i++) {
            const Info& in = INFOS[i];
            if (f >= in.lo && f <= in.hi && (!best || (in.hi - in.lo) < (best->hi - best->lo))) { best = &in; }
        }
        return best;
    }

    // the entry describing a band plan band [lo, hi]: the one that overlaps it most
    inline const Info* forBand(double lo, double hi, const std::string& name = "") {
        // split bands by name first
        if (name.find("Aeronautical") != std::string::npos || name.find("Aero HF") != std::string::npos) { return &AERO_HF; }
        if (name.find("Maritime") != std::string::npos && hi < 30e6) { return &MARINE_HF; }
        if (name.find("Military Sat") != std::string::npos || name.find("Milsat") != std::string::npos) { return &MIL_SAT; }
        if (name.find("TV Channel") != std::string::npos) { return &TV_ATSC; }
        for (const char* key : { "1.25m", "60m Ham", "60m-Amateur" }) {
            const size_t pos = name.find(key);
            if (pos == std::string::npos || (pos > 0 && isdigit((unsigned char)name[pos - 1]))) { continue; }
            const std::string want = std::string(key).substr(0, std::string(key).find_first_of(" -"));
            for (int i = 0; i < INFO_COUNT; i++) {
                if (std::string(INFOS[i].name).rfind(want + " amateur", 0) == 0) { return &INFOS[i]; }
            }
        }
        // the entry most similar in extent: overlap / union
        const Info* best = nullptr;
        double bestScore = 0.25;
        for (int i = 0; i < INFO_COUNT; i++) {
            const Info& in = INFOS[i];
            const double ov = std::min(hi, in.hi) - std::max(lo, in.lo);
            if (ov <= 0) { continue; }
            const double score = ov / std::max(1.0, std::max(hi, in.hi) - std::min(lo, in.lo));
            if (score > bestScore) { best = &in; bestScore = score; }
        }
        // a small band inside a bigger entry (e.g. 4m DE 70.15-70.2): the entry at its centre
        if (!best) { best = at((lo + hi) / 2.0); }
        return best;
    }

    inline const Seg* segAt(const Info* in, double f) {
        if (!in) { return nullptr; }
        for (int i = 0; i < in->segCount; i++) {
            if (f >= in->segs[i].lo && f < in->segs[i].hi) { return &in->segs[i]; }
        }
        return nullptr;
    }

    inline const char* modeName(int m) {
        static const char* n[] = { "NFM", "WFM", "AM", "DSB", "USB", "CW", "LSB", "RAW" };
        return (m >= 0 && m <= RAW) ? n[m] : "-";
    }

    // short text for the band bar, e.g. "USB/CW · 2.7 kHz"
    inline std::string shortText(const Info* in) {
        if (!in) { return ""; }
        std::string s = in->modulation;
        const size_t cut = s.find_first_of(";(");
        if (cut != std::string::npos) { s = s.substr(0, cut); }
        while (!s.empty() && s.back() == ' ') { s.pop_back(); }
        return s + " \xc2\xb7 " + in->bandwidth;
    }
}
