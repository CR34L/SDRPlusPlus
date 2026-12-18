#include <gui/widgets/control_bar.h>
#include <gui/gui.h>
#include <gui/style.h>
#include <gui/auto_lock.h>
#include <signal_path/signal_path.h>
#include <imgui.h>
#include <imgui_internal.h>
#include <algorithm>

void ControlBar::registerControls(const std::string& vfoName, void (*drawHandler)(void* ctx), void* ctx) {
    std::lock_guard<std::recursive_mutex> lck(mtx);
    entries[vfoName] = { drawHandler, ctx };
}

void ControlBar::removeControls(const std::string& vfoName) {
    std::lock_guard<std::recursive_mutex> lck(mtx);
    entries.erase(vfoName);
}

float ControlBar::height() {
    return ImGui::GetFrameHeight() + 10.0f * style::uiScale;
}

void ControlBar::draw(float width) {
    std::lock_guard<std::recursive_mutex> lck(mtx);
    float h = height();
    ImGuiStyle& st = ImGui::GetStyle();
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(8.0f * style::uiScale, 5.0f * style::uiScale));
    ImGui::PushStyleColor(ImGuiCol_ChildBg, ImVec4(st.Colors[ImGuiCol_FrameBg].x, st.Colors[ImGuiCol_FrameBg].y, st.Colors[ImGuiCol_FrameBg].z, 0.35f));
    ImGui::BeginChild("##sdrpp_control_bar", ImVec2(width, h), false, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse | ImGuiWindowFlags_AlwaysUseWindowPadding);
    ImGui::PopStyleColor();

    std::string vfo = gui::waterfall.selectedVFO;
    if (vfo.empty() || gui::waterfall.vfos.find(vfo) == gui::waterfall.vfos.end()) {
        ImGui::AlignTextToFramePadding();
        ImGui::TextDisabled("No VFO selected - click a VFO in the spectrum");
        ImGui::EndChild();
        ImGui::PopStyleVar();
        return;
    }

    // VFO icon + name in the module's colour
    {
        ImGui::AlignTextToFramePadding();
        float isz = ImGui::GetTextLineHeight();
        ImVec2 p = ImGui::GetCursorScreenPos();
        float fy = p.y + (ImGui::GetFrameHeight() - isz) * 0.5f;
        ImGui::Dummy(ImVec2(isz, ImGui::GetFrameHeight()));
        gui::menu.drawEntryIcon(vfo, ImGui::GetWindowDrawList(), ImVec2(p.x + isz * 0.5f, fy + isz * 0.5f), isz);
        ImGui::SameLine();
        ImGui::TextColored(gui::menu.lookOf(vfo).color, "%s", vfo.c_str());
        ImGui::SameLine(0, 14.0f * style::uiScale);
    }

    // right-hand block: auto-lock + volume; measure first so the module row can't overlap it
    float volW = 140.0f * style::uiScale;
    float alW = ImGui::GetFrameHeight() + ImGui::CalcTextSize("Auto tune").x + st.ItemInnerSpacing.x;
    float rightW = volW + ImGui::GetFrameHeight() + st.ItemSpacing.x * 3 + alW;
    float rightX = width - rightW - 8.0f * style::uiScale;

    // module controls, clipped so they never run into the right block
    auto it = entries.find(vfo);
    if (it != entries.end() && it->second.draw) {
        ImVec2 cmin = ImGui::GetCursorScreenPos();
        ImVec2 wpos = ImGui::GetWindowPos();
        ImGui::PushClipRect(ImVec2(cmin.x, wpos.y), ImVec2(wpos.x + rightX - st.ItemSpacing.x, wpos.y + h), true);
        it->second.draw(it->second.ctx);
        ImGui::PopClipRect();
        ImGui::SameLine();
    }

    // auto-lock switch
    if (ImGui::GetCursorPosX() < rightX) { ImGui::SetCursorPosX(rightX); }
    bool al = autolock::isEnabled(vfo);
    if (ImGui::Checkbox(("Auto tune##sdrpp_cb_al_" + vfo).c_str(), &al)) { autolock::setEnabled(vfo, al); }
    if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Tune this VFO to every new transmission, at least 5 s each; steady signals are ignored (settings: Auto Tune menu).\nStellt diesen VFO auf jede neue Sendung, je mindestens 5 s; Dauerträger werden ignoriert (Einstellungen: Menü Auto Tune)."); }
    ImGui::SameLine();

    // volume + mute of the VFO's audio stream (if it has one)
    std::vector<std::string> streams = sigpath::sinkManager.getStreamNames();
    if (std::find(streams.begin(), streams.end(), vfo) != streams.end()) {
        sigpath::sinkManager.showVolumeSlider(vfo, "##sdrpp_cb_vol_", volW, ImGui::GetFrameHeight() - 4.0f * style::uiScale, 0, true);
    }

    ImGui::EndChild();
    ImGui::PopStyleVar();
}
