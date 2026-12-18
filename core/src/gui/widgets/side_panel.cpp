#include <gui/widgets/side_panel.h>
#include <gui/style.h>
#include <imgui.h>
#include <imgui_internal.h>
#include <algorithm>

void SidePanel::registerPanel(const std::string& id, const std::string& title, void (*drawHandler)(void* ctx), void* ctx, void (*onClose)(void* ctx)) {
    std::lock_guard<std::recursive_mutex> lck(mtx);
    for (auto& p : panels) {
        if (p.id == id) {
            p.title = title;
            p.draw = drawHandler;
            p.ctx = ctx;
            p.onClose = onClose;
            return;
        }
    }
    panels.push_back({ id, title, drawHandler, ctx, onClose, false });
}

void SidePanel::removePanel(const std::string& id) {
    std::lock_guard<std::recursive_mutex> lck(mtx);
    panels.erase(std::remove_if(panels.begin(), panels.end(), [&](const Panel& p) { return p.id == id; }), panels.end());
    if (active == id) { active.clear(); }
}

void SidePanel::open(const std::string& id) {
    std::lock_guard<std::recursive_mutex> lck(mtx);
    for (auto& p : panels) {
        if (p.id == id) {
            p.open = true;
            active = id;
        }
    }
}

void SidePanel::close(const std::string& id) {
    std::lock_guard<std::recursive_mutex> lck(mtx);
    for (auto& p : panels) {
        if (p.id == id) { p.open = false; }
    }
    if (active == id) { active.clear(); }
}

bool SidePanel::isOpen(const std::string& id) {
    std::lock_guard<std::recursive_mutex> lck(mtx);
    for (auto& p : panels) {
        if (p.id == id) { return p.open; }
    }
    return false;
}

bool SidePanel::anyOpen() {
    std::lock_guard<std::recursive_mutex> lck(mtx);
    for (auto& p : panels) {
        if (p.open) { return true; }
    }
    return false;
}

float SidePanel::getWidth() {
    return (width > 0.0f) ? width : 380.0f * style::uiScale;
}

void SidePanel::setWidth(float w) { width = w; }

void SidePanel::draw(float height) {
    std::lock_guard<std::recursive_mutex> lck(mtx);
    std::vector<Panel*> openPanels;
    for (auto& p : panels) {
        if (p.open) { openPanels.push_back(&p); }
    }
    if (openPanels.empty()) { return; }

    // keep a valid active panel
    bool activeOk = false;
    for (auto* p : openPanels) { activeOk |= (p->id == active); }
    if (!activeOk) { active = openPanels.front()->id; }

    ImGui::BeginChild("##sdrpp_side_panel", ImVec2(getWidth(), height), true);

    // tab strip: one tab per open panel, each with a close button
    Panel* closeReq = nullptr;
    if (ImGui::BeginTabBar("##sdrpp_side_panel_tabs", ImGuiTabBarFlags_AutoSelectNewTabs | ImGuiTabBarFlags_FittingPolicyScroll)) {
        for (auto* p : openPanels) {
            bool keep = true;
            ImGuiTabItemFlags fl = 0;
            if (ImGui::BeginTabItem((p->title + "###sdrpp_side_tab_" + p->id).c_str(), &keep, fl)) {
                active = p->id;
                ImGui::EndTabItem();
            }
            if (!keep) { closeReq = p; }
        }
        ImGui::EndTabBar();
    }

    for (auto* p : openPanels) {
        if (p->id != active || !p->draw) { continue; }
        ImGui::BeginChild(("##sdrpp_side_body_" + p->id).c_str(), ImVec2(0, 0), false);
        p->draw(p->ctx);
        ImGui::EndChild();
    }
    ImGui::EndChild();

    if (closeReq) {
        closeReq->open = false;
        if (closeReq->onClose) { closeReq->onClose(closeReq->ctx); }
    }
}
