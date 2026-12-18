#pragma once
#include <string>
#include <map>
#include <mutex>

// CR34L: second bar under the top bar with the controls of the selected VFO.
// The core draws the VFO name, volume/mute of its audio stream and the
// auto-lock switch; the module that owns the VFO (same name) can add its own
// controls (radio: mode, bandwidth, squelch ...) by registering a draw callback.
class ControlBar {
public:
    // drawHandler draws a single row of widgets (use ImGui::SameLine between them)
    void registerControls(const std::string& vfoName, void (*drawHandler)(void* ctx), void* ctx);
    void removeControls(const std::string& vfoName);

    // used by the main window
    float height();
    void draw(float width);

private:
    struct Entry {
        void (*draw)(void*);
        void* ctx;
    };
    std::recursive_mutex mtx;
    std::map<std::string, Entry> entries;
};
