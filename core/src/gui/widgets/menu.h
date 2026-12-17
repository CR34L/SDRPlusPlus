#pragma once
#include <string>
#include <vector>
#include <map>
#include <set>
#include <module.h>
#include <mutex>
#include <gui/widgets/menu_icons.h>

#define MAX_MENU_COUNT 1024

class Menu {
public:
    Menu();

    struct MenuOption_t {
        std::string name;
        bool open;
    };

    struct MenuItem_t {
        void (*drawHandler)(void* ctx);
        void* ctx;
        ModuleManager::Instance* inst;
    };

    void registerEntry(std::string name, void (*drawHandler)(void* ctx), void* ctx = NULL, ModuleManager::Instance* inst = NULL);
    void removeEntry(std::string name);
    bool draw(bool updateStates);

    std::vector<MenuOption_t> order;

    bool locked = false;

    // Sidebar tabs: every entry belongs to one tab, only the active tab's entries are drawn
    enum Tab {
        TAB_RECEIVE,
        TAB_DECODE,
        TAB_VIEW,
        TAB_SYSTEM,
        _TAB_COUNT
    };
    static const char* tabNames[_TAB_COUNT];
    int activeTab = TAB_RECEIVE;
    // User chosen tab per entry name (right click a header -> "Move to"), overrides the default
    std::map<std::string, int> tabOverrides;

    int tabOf(const std::string& name);

private:
    bool isInOrderList(std::string name);

    
    bool menuClicked = false;
    std::string clickedMenuName = "";
    std::string draggedMenuName = "";
    int insertBefore = -1;
    std::string insertBeforeName = "";

    int draggedId = 0;
    MenuOption_t draggedOpt;

    std::map<std::string, MenuItem_t> items;
    std::set<std::string> initialized;

    float headerTops[MAX_MENU_COUNT];
    int optionIDs[MAX_MENU_COUNT];

    // CR34L: optional icon + colour per entry, shown on its sidebar header and on the
    // VFO label of the same name. Appended at the end so the layout of the fields
    // above stays as modules were built against it.
public:
    struct EntryIcon {
        int icon = -1;                          // menuicons::Icon, or -1 with custom
        menuicons::CustomDraw custom = nullptr; // own vector icon
        void* ctx = nullptr;
        ImVec4 color = ImVec4(0.6f, 0.4f, 0.85f, 1.0f);
    };
    void setEntryIcon(const std::string& name, int icon, ImVec4 color);
    void setEntryIcon(const std::string& name, menuicons::CustomDraw draw, void* ctx, ImVec4 color);
    void clearEntryIcon(const std::string& name);
    bool getEntryIcon(const std::string& name, EntryIcon& out);
    // icon + colour an entry is shown with: its own, else a default by module type
    EntryIcon lookOf(const std::string& name);
    // draw the entry's icon (own or default) in its colour
    void drawEntryIcon(const std::string& name, ImDrawList* dl, ImVec2 center, float size);

private:
    std::mutex entryIconMtx;
    std::map<std::string, EntryIcon> entryIcons;
};