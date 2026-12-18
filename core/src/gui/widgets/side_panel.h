#pragma once
#include <string>
#include <vector>
#include <mutex>

// CR34L: docked panel on the right of the waterfall. Modules register a panel
// with a draw callback and open/close it; while at least one is open the
// waterfall gets narrower and the panel is drawn next to it (tabs when several
// are open, draggable splitter, width remembered). Unlike a floating window it
// never covers the spectrum.
class SidePanel {
public:
    // drawHandler is called inside the panel's child window; onClose (optional)
    // is called when the user closes the panel with its X button
    void registerPanel(const std::string& id, const std::string& title, void (*drawHandler)(void* ctx), void* ctx,
                       void (*onClose)(void* ctx) = nullptr);
    void removePanel(const std::string& id);

    void open(const std::string& id);
    void close(const std::string& id);
    bool isOpen(const std::string& id);

    // used by the main window
    bool anyOpen();
    float getWidth();
    void setWidth(float w);
    void draw(float height);

private:
    struct Panel {
        std::string id;
        std::string title;
        void (*draw)(void*);
        void* ctx;
        void (*onClose)(void*);
        bool open;
    };
    std::recursive_mutex mtx;
    std::vector<Panel> panels;
    std::string active;
    float width = 0.0f; // 0 = default
};
