#pragma once
#include <vector>
#include <string>
#include <complex>
#include "burst_capture.h"

// Every decoder module that ships an offline decoder (decoder_modules/<module>/src/offline.h)
// signs up here. Signal Analysis runs all of them in parallel on each recording, so short
// bursts are decoded even when no live decoder was on them. A module without offline.h is
// simply left out (__has_include), so this builds with any set of modules.
#define SA_OFFLINE_ADAPT(NS, ID, NAME)                                                                   \
    out.push_back({ ID, NAME, [](const std::complex<float>* iq, size_t n, double fs) {                  \
                       auto r = NS::decode(iq, n, fs);                                                  \
                       burst_capture::OfflineResult o;                                                  \
                       o.synced = r.synced;                                                             \
                       o.framesOk = r.framesOk;                                                         \
                       o.framesBad = r.framesBad;                                                       \
                       o.system = r.system.empty() ? std::string(NAME) : r.system;                      \
                       o.label = r.label;                                                               \
                       o.text = r.text;                                                                 \
                       return o;                                                                        \
                   } });

#if __has_include("../../../decoder_modules/tone_decoder/src/offline.h")
#include "../../../decoder_modules/tone_decoder/src/offline.h"
#define SA_HAVE_TONE
#endif
#if __has_include("../../../decoder_modules/aprs_decoder/src/offline.h")
#include "../../../decoder_modules/aprs_decoder/src/offline.h"
#define SA_HAVE_APRS
#endif
#if __has_include("../../../decoder_modules/acars_decoder/src/offline.h")
#include "../../../decoder_modules/acars_decoder/src/offline.h"
#define SA_HAVE_ACARS
#endif
#if __has_include("../../../decoder_modules/vdl2_decoder/src/offline.h")
#include "../../../decoder_modules/vdl2_decoder/src/offline.h"
#define SA_HAVE_VDL2
#endif
#if __has_include("../../../decoder_modules/ais_decoder/src/offline.h")
#include "../../../decoder_modules/ais_decoder/src/offline.h"
#define SA_HAVE_AIS
#endif
#if __has_include("../../../decoder_modules/adsb_decoder/src/offline.h")
#include "../../../decoder_modules/adsb_decoder/src/offline.h"
#define SA_HAVE_ADSB
#endif
#if __has_include("../../../decoder_modules/m17_decoder/src/offline.h")
#include "../../../decoder_modules/m17_decoder/src/offline.h"
#define SA_HAVE_M17
#endif
#if __has_include("../../../decoder_modules/kg_sstv_decoder/src/offline.h")
#include "../../../decoder_modules/kg_sstv_decoder/src/offline.h"
#define SA_HAVE_SSTV
#endif
#if __has_include("../../../decoder_modules/weather_sat_decoder/src/offline.h")
#include "../../../decoder_modules/weather_sat_decoder/src/offline.h"
#define SA_HAVE_HRPT
#endif

#if __has_include("../../../decoder_modules/cw_decoder/src/offline.h")
#include "../../../decoder_modules/cw_decoder/src/offline.h"
#define SA_HAVE_CW
#endif

namespace offline_decoders {
    inline std::vector<burst_capture::OfflineDecoder> all() {
        std::vector<burst_capture::OfflineDecoder> out;
#ifdef SA_HAVE_TONE
        SA_OFFLINE_ADAPT(tone_decoder_offline, "tone_decoder", "Tones (DTMF / 5-tone / CTCSS / DCS)")
#endif
#ifdef SA_HAVE_APRS
        SA_OFFLINE_ADAPT(aprs_decoder_offline, "aprs_decoder", "Packet radio / APRS")
#endif
#ifdef SA_HAVE_ACARS
        SA_OFFLINE_ADAPT(acars_decoder_offline, "acars_decoder", "ACARS")
#endif
#ifdef SA_HAVE_VDL2
        SA_OFFLINE_ADAPT(vdl2_decoder_offline, "vdl2_decoder", "VDL Mode 2")
#endif
#ifdef SA_HAVE_AIS
        SA_OFFLINE_ADAPT(ais_decoder_offline, "ais_decoder", "AIS")
#endif
#ifdef SA_HAVE_ADSB
        SA_OFFLINE_ADAPT(adsb_decoder_offline, "adsb_decoder", "ADS-B / Mode S")
#endif
#ifdef SA_HAVE_M17
        SA_OFFLINE_ADAPT(m17_decoder_offline, "m17_decoder", "M17")
#endif
#ifdef SA_HAVE_SSTV
        SA_OFFLINE_ADAPT(kg_sstv_decoder_offline, "kg_sstv_decoder", "SSTV")
#endif
#ifdef SA_HAVE_HRPT
        SA_OFFLINE_ADAPT(weather_sat_decoder_offline, "weather_sat_decoder", "HRPT (weather satellite)")
#endif
#ifdef SA_HAVE_CW
        SA_OFFLINE_ADAPT(cw_decoder_offline, "cw_decoder", "Morse code (CW)")
#endif
        return out;
    }
}
