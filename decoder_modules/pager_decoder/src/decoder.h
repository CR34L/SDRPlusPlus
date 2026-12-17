#pragma once
#include <functional>
#include <string>
#include <stdint.h>
#include <signal_path/vfo_manager.h>

struct PagerMessage {
    uint32_t address;
    int function;
    std::string type;
    std::string text;
};

class Decoder {
public:
    virtual ~Decoder() {}
    virtual void showMenu() {};
    virtual void setVFO(VFOManager::VFO* vfo) = 0;
    virtual void start() = 0;
    virtual void stop() = 0;

    // Decoder probe support (decoder_probe.h), callable from any thread
    struct ProbeCounters {
        uint64_t ok = 0;          // valid (or corrected) codewords/frames since start
        uint64_t bad = 0;         // uncorrectable codewords/frames since start
        int64_t lastSyncTime = 0; // steady_clock ns of the last sync, 0 = never
    };
    virtual ProbeCounters probeCounters() { return ProbeCounters(); }
    virtual int getBaudrate() { return 0; }
    virtual void setBaudrate(int baud) {}

    // Called from the DSP thread for every decoded message
    std::function<void(const PagerMessage&)> onMessage;
};
