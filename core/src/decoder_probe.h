#pragma once
#include <stdint.h>

// CR34L: common probe interface of all decoder/demodulator modules.
//
// Every decoder module answers these module-com commands on its instance
// interface (core::modComManager.registerInterface(<module type>, <instance name>, ...)),
// next to whatever own commands it has. Signal Analysis uses them to identify an
// unknown signal: it moves a decoder's VFO onto the signal, resets the counters,
// listens for settleMs and reads whether the decoder synchronised.
//
// Rules for implementations:
//  - answer from any thread, never block (copy values under the module's own lock)
//  - only metadata in `detail` (system ids, mode, colour code, device model ...),
//    never message/voice contents; encrypted traffic is reported as such only
//  - command codes start at 0x7000 so they don't collide with module commands

#define DECODER_PROBE_VERSION 1

enum {
    DECODER_PROBE_CMD_GET_INFO = 0x7000, // out: DecoderProbeInfo*
    DECODER_PROBE_CMD_GET_STATUS,        // out: DecoderProbeStatus*
    DECODER_PROBE_CMD_RESET_STATUS,      // clear counters/sync state before a probe
    DECODER_PROBE_CMD_SET_MODE           // in: const char* mode from DecoderProbeInfo::modes, "" = auto
};

struct DecoderProbeInfo {
    int version;             // DECODER_PROBE_VERSION
    const char* system;      // e.g. "TETRA", "DMR/dPMR/NXDN/P25", "APRS", "POCSAG", "ISM sensors"
    const char* modulations; // comma list, e.g. "pi/4-DQPSK" | "4FSK,C4FM" | "AFSK1200" | "2FSK" | "OOK,FSK"
    double symbolRate;       // main symbol rate in Bd, 0 = varies
    double bandwidth;        // channel bandwidth the decoder's VFO uses, Hz
    const char* bands;       // where the system is usually found, human readable, e.g. "380-470 MHz"
    int settleMs;            // how long to listen before judging (sync time + one frame interval)
    const char* modes;       // multi-mode decoders: comma list for SET_MODE, else ""
};

struct DecoderProbeStatus {
    int version;        // DECODER_PROBE_VERSION
    bool synced;        // synchronised to a valid signal of its system right now
    float confidence;   // 0..1, how sure the decoder is that its system is present
    uint32_t framesOk;  // valid frames/packets/codewords since RESET_STATUS
    uint32_t framesBad; // frames that failed CRC/FEC since RESET_STATUS
    char mode[24];      // detected mode for multi-mode decoders (e.g. "DMR"), else ""
    char detail[128];   // metadata only, e.g. "MCC 262 MNC 1 CC 5", "CC 1 TS2 group call", "Nexus-TH"
};
