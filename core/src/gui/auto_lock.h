#pragma once
#include <string>
#include <imgui.h>

// CR34L: auto tune for VFOs (code and config keep the old name "auto-lock").
//
// Watches the full-resolution spectrum for transmissions and tunes VFOs that
// have auto tune enabled to every NEW one: a transmission that starts takes
// over once the VFO has stayed the minimum time on the current one. Steady
// signals (on air longer than a set time, or already there when watching
// started) are ignored. A VFO holds a signal while it is active and for a hold
// time after it stops. VFOs never pick a signal that another VFO (auto or
// manual) is already listening to, so several decoders spread over the band.
// Optional AFC keeps a locked VFO centred on the signal.
//
// Runs on the UI thread (process() is called once per frame) and only moves
// VFO offsets inside the received band: it never retunes the SDR or the view.
namespace autolock {
    enum State {
        STATE_OFF,       // auto-lock disabled for this VFO
        STATE_SEARCHING, // enabled, waiting for a free signal
        STATE_LOCKED,    // holding a signal
        STATE_PAUSED     // enabled, but another tool (the scanner) tunes this VFO
    };

    void init();
    void process();
    void drawMenu(void* ctx);
    State getState(const std::string& vfoName);
    bool isEnabled(const std::string& vfoName);
    void setEnabled(const std::string& vfoName, bool enabled);
    // another tool (the scanner) takes over a VFO: auto tune pauses on it until released
    void claim(const std::string& vfoName, const std::string& owner);
    void release(const std::string& vfoName);
    std::string claimedBy(const std::string& vfoName); // "" = not claimed
    bool anyEnabled(); // auto tune on for at least one existing VFO
    bool anyTuned();   // at least one VFO is on a signal
    // menu header icon: radar, sweeping while auto tune is on
    void drawHeaderIcon(ImDrawList* dl, ImVec2 center, float size, ImU32 color, void* ctx);
}
