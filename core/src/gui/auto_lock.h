#pragma once
#include <string>

// CR34L: auto-lock ("signal catch") for VFOs.
//
// Watches the full-resolution spectrum for transmissions, including short
// pulses, and tunes VFOs that have auto-lock enabled onto them. A VFO holds a
// signal while it is active and for a hold time after it stops, then is free
// to catch the next one. VFOs never pick a signal that another VFO (auto or
// manual) is already listening to, so several decoders spread over the band.
// Optional AFC keeps a locked VFO centred on the signal.
//
// Runs on the UI thread (process() is called once per frame) and only moves
// VFO offsets inside the received band: it never retunes the SDR or the view.
namespace autolock {
    enum State {
        STATE_OFF,       // auto-lock disabled for this VFO
        STATE_SEARCHING, // enabled, waiting for a free signal
        STATE_LOCKED     // holding a signal
    };

    void init();
    void process();
    void drawMenu(void* ctx);
    State getState(const std::string& vfoName);
    bool isEnabled(const std::string& vfoName);
    void setEnabled(const std::string& vfoName, bool enabled);
}
