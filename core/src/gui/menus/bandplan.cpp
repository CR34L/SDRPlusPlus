#include <gui/menus/bandplan.h>
#include <gui/widgets/bandplan.h>
#include <gui/gui.h>
#include <core.h>
#include <gui/style.h>
#include <gui/widgets/band_info.h>
#include <signal_path/signal_path.h>
#include <module_com.h>
#include "../../../../decoder_modules/radio/src/radio_interface.h"

namespace bandplanmenu {
    int bandplanId;
    bool bandPlanEnabled;
    int bandPlanPos = 0;

    const char* bandPlanPosTxt = "Bottom\0Top\0";

    void init() {
        // todo: check if the bandplan wasn't removed
        if (bandplan::bandplanNames.size() == 0) {
            gui::waterfall.hideBandplan();
            return;
        }

        if (bandplan::bandplans.find(core::configManager.conf["bandPlan"]) != bandplan::bandplans.end()) {
            std::string name = core::configManager.conf["bandPlan"];
            bandplanId = std::distance(bandplan::bandplanNames.begin(), std::find(bandplan::bandplanNames.begin(),
                                                                                  bandplan::bandplanNames.end(), name));
            gui::waterfall.bandplan = &bandplan::bandplans[name];
        }
        else {
            gui::waterfall.bandplan = &bandplan::bandplans[bandplan::bandplanNames[0]];
        }

        bandPlanEnabled = core::configManager.conf["bandPlanEnabled"];
        bandPlanEnabled ? gui::waterfall.showBandplan() : gui::waterfall.hideBandplan();
        bandPlanPos = core::configManager.conf["bandPlanPos"];
        gui::waterfall.setBandPlanPos(bandPlanPos);
    }

    void draw(void* ctx) {
        float menuColumnWidth = ImGui::GetContentRegionAvail().x;
        ImGui::PushItemWidth(menuColumnWidth);
        if (ImGui::Combo("##_bandplan_name_", &bandplanId, bandplan::bandplanNameTxt.c_str())) {
            gui::waterfall.bandplan = &bandplan::bandplans[bandplan::bandplanNames[bandplanId]];
            core::configManager.acquire();
            core::configManager.conf["bandPlan"] = bandplan::bandplanNames[bandplanId];
            core::configManager.release(true);
        }
        ImGui::PopItemWidth();

        ImGui::LeftLabel("Position");
        ImGui::SetNextItemWidth(menuColumnWidth - ImGui::GetCursorPosX());
        if (ImGui::Combo("##_bandplan_pos_", &bandPlanPos, bandPlanPosTxt)) {
            gui::waterfall.setBandPlanPos(bandPlanPos);
            core::configManager.acquire();
            core::configManager.conf["bandPlanPos"] = bandPlanPos;
            core::configManager.release(true);
        }

        if (ImGui::Checkbox("Enabled", &bandPlanEnabled)) {
            bandPlanEnabled ? gui::waterfall.showBandplan() : gui::waterfall.hideBandplan();
            core::configManager.acquire();
            core::configManager.conf["bandPlanEnabled"] = bandPlanEnabled;
            core::configManager.release(true);
        }
        // CR34L: what is common at the VFO frequency, with a button to listen that way
        {
            const std::string vfo = gui::waterfall.selectedVFO;
            double f = gui::waterfall.getCenterFrequency();
            if (!vfo.empty()) { f += sigpath::vfoManager.getOffset(vfo); }
            const bandinfo::Info* bi = bandinfo::at(f);
            const bandinfo::Seg* sg = bandinfo::segAt(bi, f);
            ImGui::Separator();
            ImGui::TextDisabled("At the VFO (%.4f MHz)", f / 1e6);
            if (!bi) {
                ImGui::TextDisabled("No band info for this frequency.");
            }
            else {
                ImGui::TextColored(ImVec4(0.45f, 0.85f, 1.0f, 1.0f), "%s", bi->name);
                ImGui::PushTextWrapPos(0.0f);
                ImGui::Text("Modulation: %s", bi->modulation);
                ImGui::Text("Bandwidth: %s", bi->bandwidth);
                if (strcmp(bi->step, "-")) { ImGui::Text("Raster: %s", bi->step); }
                if (sg) { ImGui::TextColored(ImVec4(0.95f, 0.75f, 0.3f, 1.0f), "Segment: %s", sg->use); }
                if (bi->notes[0]) { ImGui::TextDisabled("%s", bi->notes); }
                ImGui::PopTextWrapPos();
                const int mode = sg ? sg->mode : bi->mode;
                const float bw = sg ? sg->bw : bi->bw;
                const bool isRadio = !vfo.empty() && core::modComManager.interfaceExists(vfo) && core::modComManager.getModuleName(vfo) == "radio";
                if (mode >= 0 && isRadio) {
                    char lbl[96];
                    snprintf(lbl, sizeof(lbl), "Listen: %s %.1f kHz##bp_apply", bandinfo::modeName(mode), bw / 1000.0f);
                    if (ImGui::Button(lbl, ImVec2(menuColumnWidth, 0))) {
                        int m = mode;
                        float b = bw;
                        core::modComManager.callInterface(vfo, RADIO_IFACE_CMD_SET_MODE, &m, NULL);
                        if (m != RADIO_IFACE_MODE_RAW && b > 0) { core::modComManager.callInterface(vfo, RADIO_IFACE_CMD_SET_BANDWIDTH, &b, NULL); }
                    }
                    if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Set the radio to the usual mode and bandwidth here.\nStellt Modus und Bandbreite auf das hier Übliche."); }
                }
            }
            ImGui::TextDisabled("Hover the band bar in the spectrum for the full sub-band plan.");
            ImGui::Separator();
        }

        bandplan::BandPlan_t plan = bandplan::bandplans[bandplan::bandplanNames[bandplanId]];
        ImGui::Text("Country: %s (%s)", plan.countryName.c_str(), plan.countryCode.c_str());
        ImGui::Text("Author: %s", plan.authorName.c_str());
    }
};