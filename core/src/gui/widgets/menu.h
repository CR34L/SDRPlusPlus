#pragma once
#include <string>
#include <vector>
#include <map>
#include <set>
#include <module.h>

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
};