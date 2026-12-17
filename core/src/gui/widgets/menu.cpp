#include <gui/widgets/menu.h>
#include <imgui/imgui.h>
#include <imgui/imgui_internal.h>
#include <gui/style.h>
#include <core.h>
#include <set>
#include <cmath>
#include <algorithm>

const char* Menu::tabNames[Menu::_TAB_COUNT] = { "Receive", "Decode", "View", "System" };

// Green, orange, blue, purple
static const ImVec4 tabColors[Menu::_TAB_COUNT] = {
    ImVec4(0.18f, 0.68f, 0.38f, 1.0f),
    ImVec4(0.93f, 0.53f, 0.13f, 1.0f),
    ImVec4(0.22f, 0.52f, 0.93f, 1.0f),
    ImVec4(0.60f, 0.40f, 0.85f, 1.0f),
};

// Tab icons, drawn as vectors so they stay sharp at any UI scale.
// c = centre, s = edge length of the icon box
static void drawTabIcon(ImDrawList* dl, int tab, ImVec2 c, float s, ImU32 col) {
    const float PI = 3.14159265f;
    float th = std::max<float>(1.5f, s * 0.09f);
    switch (tab) {
    case Menu::TAB_RECEIVE: {
        // Antenna: mast with a dot on top and two pairs of radio waves
        ImVec2 top = ImVec2(c.x, c.y - s * 0.12f);
        dl->AddLine(ImVec2(c.x, top.y), ImVec2(c.x, c.y + s * 0.5f), col, th);
        dl->AddLine(ImVec2(c.x - s * 0.18f, c.y + s * 0.5f), ImVec2(c.x + s * 0.18f, c.y + s * 0.5f), col, th);
        dl->AddCircleFilled(top, s * 0.09f, col);
        for (int i = 1; i <= 2; i++) {
            float r = s * (0.13f + 0.17f * i);
            dl->PathArcTo(top, r, PI * 0.78f, PI * 1.22f, 10);
            dl->PathStroke(col, 0, th);
            dl->PathArcTo(top, r, -PI * 0.22f, PI * 0.22f, 10);
            dl->PathStroke(col, 0, th);
        }
        break;
    }
    case Menu::TAB_DECODE: {
        // Signal turning into bits: a sine on the left, a square wave on the right
        const int N = 14;
        float x0 = c.x - s * 0.5f;
        for (int i = 0; i <= N; i++) {
            float f = (float)i / N;
            dl->PathLineTo(ImVec2(x0 + f * s * 0.5f, c.y - sinf(f * 2.0f * PI) * s * 0.3f));
        }
        dl->PathStroke(col, 0, th);
        float x = c.x, h = s * 0.3f, w = s * 0.125f;
        ImVec2 sq[] = { ImVec2(x, c.y), ImVec2(x, c.y - h), ImVec2(x + w, c.y - h), ImVec2(x + w, c.y + h),
                        ImVec2(x + 2 * w, c.y + h), ImVec2(x + 2 * w, c.y - h), ImVec2(x + 4 * w, c.y - h) };
        dl->AddPolyline(sq, 7, col, 0, th);
        break;
    }
    case Menu::TAB_VIEW: {
        // Eye: two lid arcs, iris ring and pupil
        float R = s * 0.6f, a = 0.985f, off = R * cosf(a);
        dl->PathArcTo(ImVec2(c.x, c.y + off), R, -PI * 0.5f - a, -PI * 0.5f + a, 14);
        dl->PathStroke(col, 0, th);
        dl->PathArcTo(ImVec2(c.x, c.y - off), R, PI * 0.5f - a, PI * 0.5f + a, 14);
        dl->PathStroke(col, 0, th);
        dl->AddCircle(c, s * 0.2f, col, 16, th);
        dl->AddCircleFilled(c, s * 0.08f, col);
        break;
    }
    case Menu::TAB_SYSTEM: {
        // Gear: 8 teeth outline with a hole
        const int T = 8;
        float ro = s * 0.5f, ri = s * 0.37f;
        for (int k = 0; k < T; k++) {
            float b = k * 2.0f * PI / T;
            dl->PathLineTo(ImVec2(c.x + cosf(b - 0.30f) * ri, c.y + sinf(b - 0.30f) * ri));
            dl->PathLineTo(ImVec2(c.x + cosf(b - 0.17f) * ro, c.y + sinf(b - 0.17f) * ro));
            dl->PathLineTo(ImVec2(c.x + cosf(b + 0.17f) * ro, c.y + sinf(b + 0.17f) * ro));
            dl->PathLineTo(ImVec2(c.x + cosf(b + 0.30f) * ri, c.y + sinf(b + 0.30f) * ri));
        }
        dl->PathStroke(col, ImDrawFlags_Closed, th);
        dl->AddCircle(c, s * 0.15f, col, 16, th);
        break;
    }
    }
}

Menu::Menu() {
}

int Menu::tabOf(const std::string& name) {
    auto ov = tabOverrides.find(name);
    if (ov != tabOverrides.end() && ov->second >= 0 && ov->second < _TAB_COUNT) { return ov->second; }

    // Built-in menus
    static const std::map<std::string, int> builtin = {
        { "Source", TAB_RECEIVE },
        { "Sinks", TAB_RECEIVE },
        { "Band Plan", TAB_VIEW },
        { "Display", TAB_VIEW },
        { "Theme", TAB_VIEW },
        { "VFO Color", TAB_VIEW },
        { "Module Manager", TAB_SYSTEM },
    };
    auto b = builtin.find(name);
    if (b != builtin.end()) { return b->second; }

    // Module instances: by module type, so a second instance lands in the same tab
    static const std::set<std::string> receive = { "radio", "frequency_manager", "scanner", "recorder", "scheduler" };
    static const std::set<std::string> system = { "rigctl_server", "rigctl_client", "discord_integration", "iq_exporter", "demo" };
    auto it = core::moduleManager.instances.find(name);
    if (it != core::moduleManager.instances.end() && it->second.module.info && it->second.module.info->name) {
        std::string type = it->second.module.info->name;
        if (receive.count(type)) { return TAB_RECEIVE; }
        if (system.count(type)) { return TAB_SYSTEM; }
        if (type.size() > 7 && type.compare(type.size() - 7, 7, "_source") == 0) { return TAB_RECEIVE; }
        if (type.size() > 5 && type.compare(type.size() - 5, 5, "_sink") == 0) { return TAB_RECEIVE; }
    }

    // Everything else is a decoder / signal tool
    return TAB_DECODE;
}

void Menu::registerEntry(std::string name, void (*drawHandler)(void* ctx), void* ctx, ModuleManager::Instance* inst) {
    MenuItem_t item;
    item.drawHandler = drawHandler;
    item.ctx = ctx;
    item.inst = inst;
    items[name] = item;
    if (!isInOrderList(name)) {
        MenuOption_t opt;
        opt.name = name;
        opt.open = true;
        order.push_back(opt);
    }
}

void Menu::removeEntry(std::string name) {
    items.erase(name);
}

bool Menu::draw(bool updateStates) {
    bool changed = false;
    float menuWidth = ImGui::GetContentRegionAvail().x;
    ImGuiWindow* window = ImGui::GetCurrentWindow();
    ImVec2 checkboxOffset = ImVec2(menuWidth - ImGui::GetTextLineHeight() - (6.0f * style::uiScale), - ImGui::GetTextLineHeight() - (10.0f * style::uiScale));

    int displayedCount = 0;
    int rawId = 0;

    ImU32 textColor = ImGui::GetColorU32(ImGuiCol_Text);

    // Tab bar: one colour per tab, a vector icon above the label. Inactive tabs are a light
    // tint of their colour, the active one is filled with it.
    {
        ImGuiStyle& st = ImGui::GetStyle();
        ImDrawList* dl = ImGui::GetWindowDrawList();
        float spacing = st.ItemSpacing.x;
        float btnW = (menuWidth - (_TAB_COUNT - 1) * spacing) / _TAB_COUNT;
        float lineH = ImGui::GetTextLineHeight();
        float iconSize = lineH * 1.2f;
        float pad = 5.0f * style::uiScale;
        float btnH = pad + iconSize + pad * 0.6f + lineH + pad;
        float rounding = 5.0f * style::uiScale;
        for (int t = 0; t < _TAB_COUNT; t++) {
            if (t) { ImGui::SameLine(0, spacing); }
            bool active = (activeTab == t);
            ImVec2 p0 = ImGui::GetCursorScreenPos();
            ImVec2 p1 = ImVec2(p0.x + btnW, p0.y + btnH);
            if (ImGui::InvisibleButton((std::string("##sdrpp_menu_tab_") + tabNames[t]).c_str(), ImVec2(btnW, btnH)) && !active) {
                activeTab = t;
                changed = true;
            }
            bool hovered = ImGui::IsItemHovered();
            ImVec4 c = tabColors[t];
            ImVec4 bg = active ? ImVec4(c.x, c.y, c.z, hovered ? 0.85f : 1.0f) : ImVec4(c.x, c.y, c.z, hovered ? 0.35f : 0.18f);
            dl->AddRectFilled(p0, p1, ImGui::ColorConvertFloat4ToU32(bg), rounding);
            if (!active) { dl->AddRect(p0, p1, ImGui::ColorConvertFloat4ToU32(ImVec4(c.x, c.y, c.z, 0.55f)), rounding, 0, style::uiScale); }

            ImU32 fg = active ? IM_COL32(255, 255, 255, 255) : ImGui::ColorConvertFloat4ToU32(ImVec4(c.x, c.y, c.z, 1.0f));
            ImVec2 iconCenter = ImVec2(p0.x + btnW * 0.5f, p0.y + pad + iconSize * 0.5f);
            drawTabIcon(dl, t, iconCenter, iconSize, fg);

            ImVec2 ts = ImGui::CalcTextSize(tabNames[t]);
            ImU32 tc = active ? IM_COL32(255, 255, 255, 255) : ImGui::GetColorU32(ImGuiCol_Text);
            dl->AddText(ImVec2(p0.x + (btnW - ts.x) * 0.5f, p0.y + pad + iconSize + pad * 0.6f), tc, tabNames[t]);
        }
        ImGui::Spacing();
    }

    for (MenuOption_t& opt : order) {
        rawId++;
        if (items.find(opt.name) == items.end()) {
            continue;
        }
        if (tabOf(opt.name) != activeTab) {
            continue;
        }
        if (opt.name == draggedMenuName) {
            ImGui::BeginTooltip();
            ImGui::Text("%s", draggedMenuName.c_str());
            ImGui::EndTooltip();
            continue;
        }

        // Draw dragged menu item
        if (displayedCount == insertBefore && !draggedMenuName.empty()) {
            if (updateStates) { ImGui::SetNextItemOpen(false); }
            ImVec2 posMin = ImGui::GetCursorScreenPos();
            ImVec2 posMax = ImVec2(posMin.x + menuWidth, posMin.y + ImGui::GetFrameHeight());
            style::beginDisabled();
            ImRect orignalRect = window->WorkRect;
            ImGui::CollapsingHeader((draggedMenuName + "##sdrpp_main_menu_dragging").c_str());
            if (items[draggedOpt.name].inst != NULL) {
                window->WorkRect = orignalRect;
                ImVec2 pos = ImGui::GetCursorPos();
                ImGui::SetCursorPosX(pos.x + checkboxOffset.x);
                ImGui::SetCursorPosY(pos.y + checkboxOffset.y);
                bool enabled = items[draggedOpt.name].inst->isEnabled();
                ImGui::Checkbox(("##_menu_checkbox_" + draggedOpt.name).c_str(), &enabled);
                ImGui::SetCursorPos(pos);
            }
            style::endDisabled();
            window->DrawList->AddRect(posMin, posMax, textColor, 0.0f, 0, style::uiScale);
        }
        displayedCount++;

        MenuItem_t& item = items[opt.name];

        // An entry's open state has to be pushed to ImGui the first time it is drawn, not only
        // on the very first frame: entries of other tabs are first drawn on a tab switch
        bool upd = updateStates || !initialized.count(opt.name);
        initialized.insert(opt.name);


        ImRect orginalRect = window->WorkRect;
        if (item.inst != NULL) {
            window->WorkRect = ImRect(orginalRect.Min, ImVec2(orginalRect.Max.x - ImGui::GetTextLineHeight() - (6.0f * style::uiScale), orginalRect.Max.y));
        }

        ImVec2 posMin = ImGui::GetCursorScreenPos();
        ImVec2 posMax = ImVec2(posMin.x + menuWidth, posMin.y + ImGui::GetFrameHeight());

        headerTops[displayedCount - 1] = posMin.y;
        optionIDs[displayedCount - 1] = rawId - 1;

        if (ImGui::IsMouseClicked(ImGuiMouseButton_Left) && ImGui::IsMouseHoveringRect(posMin, posMax)) {
            menuClicked = true;
            clickedMenuName = opt.name;
        }

        bool menuDragged = (menuClicked && ImGui::IsMouseDragging(ImGuiMouseButton_Left) && draggedMenuName.empty() && clickedMenuName == opt.name);
        if (menuDragged && !locked) {
            draggedMenuName = opt.name;
            draggedId = rawId - 1;
            draggedOpt = opt;
            continue;
        }
        else if (menuDragged) {
            ImGui::SetTooltip("Menu Order Locked!");
        }

        // Draw menu header and menu content. There is a lot of boilerplate because the checkbox has to be drawn before the menu, TODO: fix
        if (upd) { ImGui::SetNextItemOpen(opt.open); }
        bool headerOpen = ImGui::CollapsingHeader((opt.name + "##sdrpp_main_menu").c_str());
        // Right click on a header: move the entry to another tab
        if (ImGui::BeginPopupContextItem(("##sdrpp_menu_ctx_" + opt.name).c_str())) {
            ImGui::TextDisabled("Move to tab");
            ImGui::Separator();
            int cur = tabOf(opt.name);
            for (int t = 0; t < _TAB_COUNT; t++) {
                if (ImGui::MenuItem(tabNames[t], NULL, cur == t) && cur != t) {
                    tabOverrides[opt.name] = t;
                    changed = true;
                }
            }
            ImGui::EndPopup();
        }
        if (headerOpen) {
            if (item.inst != NULL) {
                window->WorkRect = orginalRect;
                ImVec2 pos = ImGui::GetCursorPos();
                ImGui::SetCursorPosX(pos.x + checkboxOffset.x);
                ImGui::SetCursorPosY(pos.y + checkboxOffset.y);
                bool enabled = item.inst->isEnabled();
                if (ImGui::Checkbox(("##_menu_checkbox_" + opt.name).c_str(), &enabled)) {
                    enabled ? item.inst->enable() : item.inst->disable();
                    changed = true;
                }
                ImGui::SetCursorPos(pos);
            }

            // Check if the state changed
            if (!opt.open && !upd) {
                opt.open = true;
                changed = true;
            }

            item.drawHandler(item.ctx);
            ImGui::Spacing();
        }
        else if (item.inst != NULL) {
            window->WorkRect = orginalRect;
            ImVec2 pos = ImGui::GetCursorPos();
            ImGui::SetCursorPosX(pos.x + checkboxOffset.x);
            ImGui::SetCursorPosY(pos.y + checkboxOffset.y);
            bool enabled = item.inst->isEnabled();
            if (ImGui::Checkbox(("##_menu_checkbox_" + opt.name).c_str(), &enabled)) {
                enabled ? item.inst->enable() : item.inst->disable();
                changed = true;
            }
            ImGui::SetCursorPos(pos);

            if (opt.open && !upd) {
                opt.open = false;
                changed = true;
            }
        }
        else if (opt.open && !upd) {
            opt.open = false;
            changed = true;
        }
    }

    if (!ImGui::IsMouseDown(ImGuiMouseButton_Left) && menuClicked) {

        if (!draggedMenuName.empty()) {
            // Move menu
            order.erase(order.begin() + draggedId);

            if (insertBefore == displayedCount) {
                order.push_back(draggedOpt);
            }
            else if (insertBeforeName != "") {
                int beforeId = 0;
                for (int i = 0; i < order.size(); i++) {
                    if (order[i].name == insertBeforeName) {
                        beforeId = i;
                        break;
                    }
                }
                order.insert(order.begin() + beforeId, draggedOpt);
            }
            changed = true;
        }

        menuClicked = false;
        draggedMenuName = "";
        insertBeforeName = "";
        insertBefore = -1;
    }

    // TODO: Figure out why the hell this is needed
    if (insertBefore == displayedCount && !draggedMenuName.empty()) {
        if (updateStates) { ImGui::SetNextItemOpen(false); }
        ImVec2 posMin = ImGui::GetCursorScreenPos();
        ImVec2 posMax = ImVec2(posMin.x + menuWidth, posMin.y + ImGui::GetFrameHeight());
        style::beginDisabled();
        ImRect orignalRect = window->WorkRect;
        ImGui::CollapsingHeader((draggedMenuName + "##sdrpp_main_menu_dragging").c_str());
        if (items[draggedOpt.name].inst != NULL) {
            window->WorkRect = orignalRect;
            ImVec2 pos = ImGui::GetCursorPos();
            ImGui::SetCursorPosX(pos.x + checkboxOffset.x);
            ImGui::SetCursorPosY(pos.y + checkboxOffset.y);
            bool enabled = items[draggedOpt.name].inst->isEnabled();
            ImGui::Checkbox(("##_menu_checkbox_" + draggedOpt.name).c_str(), &enabled);
            ImGui::SetCursorPos(pos);
        }
        style::endDisabled();
        window->DrawList->AddRect(posMin, posMax, textColor, 0.0f, 0, style::uiScale);
    }

    if (!draggedMenuName.empty()) {
        insertBefore = displayedCount;
        ImVec2 mPos = ImGui::GetMousePos();
        for (int i = 0; i < displayedCount; i++) {
            if (headerTops[i] > mPos.y) {
                insertBefore = i;
                insertBeforeName = order[optionIDs[i]].name;
                break;
            }
        }
    }

    return changed;
}

bool Menu::isInOrderList(std::string name) {
    for (MenuOption_t opt : order) {
        if (opt.name == name) {
            return true;
        }
    }
    return false;
}
