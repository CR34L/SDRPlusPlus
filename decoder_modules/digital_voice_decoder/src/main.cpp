// Digital voice decoder for SDR++: DMR, dPMR, NXDN and P25 phase 1.
// Decodes clear (unencrypted) traffic only. Encrypted calls are shown as ENCRYPTED with
// their algorithm / key ID and are muted. Nothing is recorded or written to disk.
#include <imgui.h>
#include <config.h>
#include <core.h>
#include <gui/style.h>
#include <gui/gui.h>
#include <gui/widgets/menu_icons.h>
#include <signal_path/signal_path.h>
#include <module.h>
#include <module_com.h>
#include <decoder_probe.h>
#include <ctime>

#include <dsp/demod/quadrature.h>
#include <dsp/multirate/rational_resampler.h>
#include <dsp/convert/mono_to_stereo.h>

#include "dv_block.h"

#define CONCAT(a, b) ((std::string(a) + b).c_str())

SDRPP_MOD_INFO{
    /* Name:            */ "digital_voice_decoder",
    /* Description:     */ "DMR/dPMR/NXDN/P25 decoder (clear traffic only)",
    /* Author:          */ "CR34L",
    /* Version:         */ 0, 1, 0,
    /* Max instances    */ -1
};

ConfigManager config;

#define VFO_SAMPLERATE 48000.0
// FM discriminator scaling only; the decoder adapts to the actual deviation
#define FM_DEVIATION 1944.0

class DigitalVoiceDecoderModule : public ModuleManager::Instance {
public:
    DigitalVoiceDecoderModule(std::string name) : name(name) {
        config.acquire();
        if (!config.conf.contains(name)) { config.conf[name] = json::object(); }
        if (config.conf[name].contains("mode")) { mode = std::clamp<int>((int)config.conf[name]["mode"], 0, dv::MODE_COUNT - 1); }
        else { config.conf[name]["mode"] = (int)mode; }
        config.release(true);

        double bw = dv::modeBandwidth(mode);
        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, 0, bw, VFO_SAMPLERATE, bw, bw, true);
        vfo->setSnapInterval(250);

        demod.init(vfo->output, FM_DEVIATION, VFO_SAMPLERATE);
        decoder.init(&demod.out);
        decoder.rx.setMode(mode);
        resamp.init(&decoder.out, 8000.0, audioSampleRate);
        outconv.init(&resamp.out);

        srChangeHandler.ctx = this;
        srChangeHandler.handler = sampleRateChangeHandler;
        stream.init(&outconv.out, &srChangeHandler, audioSampleRate);
        sigpath::sinkManager.registerStream(name, &stream);

        demod.start();
        decoder.start();
        resamp.start();
        outconv.start();
        stream.start();

        gui::menu.registerEntry(name, menuHandler, this, this);
        gui::menu.setEntryIcon(name, menuicons::HANDHELD, ImVec4(0.90f, 0.27f, 0.27f, 1.0f));
        core::modComManager.registerInterface("digital_voice_decoder", name, moduleInterfaceHandler, this);
    }

    ~DigitalVoiceDecoderModule() {
        gui::menu.removeEntry(name);
        gui::menu.clearEntryIcon(name);
        core::modComManager.unregisterInterface(name);
        stream.stop();
        if (enabled) {
            demod.stop();
            decoder.stop();
            resamp.stop();
            outconv.stop();
            sigpath::vfoManager.deleteVFO(vfo);
        }
        sigpath::sinkManager.unregisterStream(name);
    }

    void postInit() {}

    void enable() {
        double bw = dv::modeBandwidth(mode);
        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, 0, bw, VFO_SAMPLERATE, bw, bw, true);
        vfo->setSnapInterval(250);
        demod.setInput(vfo->output);
        demod.start();
        decoder.start();
        resamp.start();
        outconv.start();
        enabled = true;
    }

    void disable() {
        demod.stop();
        decoder.stop();
        resamp.stop();
        outconv.stop();
        sigpath::vfoManager.deleteVFO(vfo);
        vfo = nullptr;
        enabled = false;
    }

    bool isEnabled() { return enabled; }

private:
    void setMode(int m) {
        mode = m;
        decoder.rx.setMode(m);
        if (enabled && vfo) {
            double bw = dv::modeBandwidth(m);
            vfo->setBandwidthLimits(bw, bw, true);
            vfo->setBandwidth(bw);
        }
        config.acquire();
        config.conf[name]["mode"] = m;
        config.release(true);
    }

    static std::string idText(int64_t id, const std::string& str) {
        if (!str.empty()) { return str; }
        if (id < 0) { return "-"; }
        return std::to_string(id);
    }

    static void encText(int enc, int alg, int kid, bool showMuted) {
        if (enc == dv::ENC_ENCRYPTED) {
            std::string s = "ENCRYPTED";
            char buf[64];
            if (alg >= 0) { snprintf(buf, sizeof(buf), " ALG 0x%02X", alg); s += buf; }
            if (kid >= 0) { snprintf(buf, sizeof(buf), " KEY 0x%X", kid); s += buf; }
            if (showMuted) { s += " (muted)"; }
            ImGui::TextColored(ImVec4(0.95f, 0.3f, 0.3f, 1.0f), "%s", s.c_str());
        }
        else if (enc == dv::ENC_CLEAR) {
            ImGui::TextColored(ImVec4(0.3f, 0.95f, 0.3f, 1.0f), "clear");
        }
        else {
            ImGui::TextColored(ImVec4(0.9f, 0.6f, 0.1f, 1.0f), showMuted ? "unknown (muted)" : "unknown");
        }
    }

    static void menuHandler(void* ctx) {
        DigitalVoiceDecoderModule* _this = (DigitalVoiceDecoderModule*)ctx;
        float menuWidth = ImGui::GetContentRegionAvail().x;
        if (!_this->enabled) { style::beginDisabled(); }

        // mode
        ImGui::LeftLabel("Mode");
        ImGui::SetNextItemWidth(menuWidth - ImGui::GetCursorPosX());
        int m = _this->mode;
        if (ImGui::Combo(CONCAT("##_dvdec_mode_", _this->name), &m, "Auto\0DMR\0dPMR\0NXDN48\0NXDN96\0P25 Phase 1\0")) {
            _this->setMode(m);
        }

        dv::Status st;
        _this->decoder.rx.getStatus(st);

        // sync / lock
        bool locked = st.locked;
        ImVec2 p = ImGui::GetCursorScreenPos();
        float sz = ImGui::GetTextLineHeight() * 0.8f;
        float pad = (ImGui::GetTextLineHeight() - sz) * 0.5f;
        ImGui::GetWindowDrawList()->AddRectFilled(ImVec2(p.x, p.y + pad), ImVec2(p.x + sz, p.y + pad + sz), locked ? IM_COL32(5, 230, 5, 255) : IM_COL32(230, 5, 5, 255), 2.0f);
        ImGui::Dummy(ImVec2(sz, ImGui::GetTextLineHeight()));
        ImGui::SameLine();
        if (locked) { ImGui::Text("Sync: %s (q %.2f)", st.protocol.c_str(), st.syncQuality); }
        else if (!st.protocol.empty()) { ImGui::TextDisabled("No sync (last: %s)", st.protocol.c_str()); }
        else { ImGui::TextDisabled("No sync"); }

        // network identifiers
        if (st.protocol == "DMR" || st.protocol == "dPMR") {
            if (st.colorCode >= 0) { ImGui::Text("Colour code: %d", st.colorCode); }
            else { ImGui::TextDisabled("Colour code: -"); }
        }
        else if (st.protocol == "P25") {
            if (st.nac >= 0) { ImGui::Text("NAC: 0x%03X", st.nac); }
            else { ImGui::TextDisabled("NAC: -"); }
        }
        else if (st.protocol.rfind("NXDN", 0) == 0) {
            if (st.ran >= 0) { ImGui::Text("RAN: %d", st.ran); }
            else { ImGui::TextDisabled("RAN: -"); }
        }
        if (st.protocol == "DMR") {
            if (!st.dmrSystem.empty()) { ImGui::TextColored(ImVec4(0.4f, 0.9f, 0.45f, 1), "System: %s", st.dmrSystem.c_str()); }
            if (!st.csbk.empty()) {
                ImGui::PushTextWrapPos(0);
                ImGui::TextUnformatted(st.csbk.c_str());
                ImGui::PopTextWrapPos();
            }
            if (!st.csbkTypes.empty() && ImGui::CollapsingHeader(CONCAT("Control blocks (CSBK)##dv_csbk_", _this->name))) {
                for (const auto& [k, n] : st.csbkTypes) { ImGui::BulletText("%s: %d", k.c_str(), n); }
            }
        }
        if (!st.lastFrame.empty()) { ImGui::TextDisabled("Last frame: %s", st.lastFrame.c_str()); }

        // current calls (DMR: one row per timeslot)
        int rows = (st.protocol == "DMR" && st.tdma) ? 2 : 1;
        if (ImGui::BeginTable(CONCAT("##_dvdec_slots_", _this->name), 2, ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_NoSavedSettings)) {
            ImGui::TableSetupColumn("k", ImGuiTableColumnFlags_WidthFixed);
            ImGui::TableSetupColumn("v", ImGuiTableColumnFlags_WidthStretch);
            for (int i = 0; i < rows; i++) {
                const dv::CallInfo& c = st.slot[i];
                ImGui::TableNextRow();
                ImGui::TableNextColumn();
                if (rows == 2) { ImGui::Text("TS%d", i + 1); }
                else { ImGui::TextUnformatted("Call"); }
                ImGui::TableNextColumn();
                if (!c.active) {
                    ImGui::TextDisabled("idle%s%s", st.slotFrame[i].empty() ? "" : " - ", st.slotFrame[i].c_str());
                    continue;
                }
                ImGui::Text("%s  %s -> %s", c.callType.empty() ? "Call" : c.callType.c_str(), idText(c.src, c.srcStr).c_str(), idText(c.dst, c.dstStr).c_str());
                encText(c.enc, c.algId, c.keyId, true);
                if (!c.note.empty()) { ImGui::TextDisabled("%s", c.note.c_str()); }
                if (ImGui::IsItemHovered() && !c.encNote.empty()) { ImGui::SetTooltip("%s", c.encNote.c_str()); }
            }
            ImGui::EndTable();
        }

        // last calls (metadata only)
        ImGui::TextUnformatted("Last calls");
        ImGui::SameLine();
        if (ImGui::SmallButton(CONCAT("Clear##_dvdec_clr_", _this->name))) { _this->decoder.rx.clearCalls(); }
        if (ImGui::BeginTable(CONCAT("##_dvdec_calls_", _this->name), 5, ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_NoSavedSettings,
                              ImVec2(0, ImGui::GetTextLineHeightWithSpacing() * 7))) {
            ImGui::TableSetupScrollFreeze(0, 1);
            ImGui::TableSetupColumn("Time");
            ImGui::TableSetupColumn("Mode");
            ImGui::TableSetupColumn("Src -> Dst", ImGuiTableColumnFlags_WidthStretch);
            ImGui::TableSetupColumn("Enc");
            ImGui::TableSetupColumn("Dur");
            ImGui::TableHeadersRow();
            for (const dv::CallRecord& r : st.calls) {
                ImGui::TableNextRow();
                ImGui::TableNextColumn();
                char tbuf[16];
                struct tm tmv;
                localtime_r(&r.wallStart, &tmv);
                strftime(tbuf, sizeof(tbuf), "%H:%M:%S", &tmv);
                ImGui::TextUnformatted(tbuf);
                ImGui::TableNextColumn();
                ImGui::TextUnformatted(r.mode.c_str());
                ImGui::TableNextColumn();
                ImGui::Text("%s -> %s", idText(r.src, r.srcStr).c_str(), idText(r.dst, r.dstStr).c_str());
                ImGui::TableNextColumn();
                if (r.enc == dv::ENC_ENCRYPTED) { ImGui::TextColored(ImVec4(0.95f, 0.3f, 0.3f, 1.0f), "ENC"); }
                else if (r.enc == dv::ENC_CLEAR) { ImGui::TextColored(ImVec4(0.3f, 0.95f, 0.3f, 1.0f), "clear"); }
                else { ImGui::TextDisabled("?"); }
                if (ImGui::IsItemHovered() && r.enc == dv::ENC_ENCRYPTED) {
                    ImGui::SetTooltip("ALG %s, KEY %s", r.algId >= 0 ? std::to_string(r.algId).c_str() : "-", r.keyId >= 0 ? std::to_string(r.keyId).c_str() : "-");
                }
                ImGui::TableNextColumn();
                ImGui::Text("%.1fs", r.duration);
            }
            ImGui::EndTable();
        }
        ImGui::TextDisabled("Frames ok %llu / bad %llu", (unsigned long long)st.framesOk, (unsigned long long)st.framesBad);
        ImGui::TextDisabled("Clear traffic only; encrypted calls are muted.");

        if (!_this->enabled) { style::endDisabled(); }
    }

    // Common decoder probe interface (core/src/decoder_probe.h), used by Signal Analysis.
    // Non-blocking: status is copied under the receiver's own mutex.
    static void moduleInterfaceHandler(int code, void* in, void* out, void* ctx) {
        DigitalVoiceDecoderModule* _this = (DigitalVoiceDecoderModule*)ctx;
        if (code == DECODER_PROBE_CMD_GET_INFO && out) {
            DecoderProbeInfo* info = (DecoderProbeInfo*)out;
            info->version = DECODER_PROBE_VERSION;
            info->system = "DMR/dPMR/NXDN/P25";
            info->modulations = "4FSK,C4FM,CQPSK";
            info->symbolRate = 0;
            info->bandwidth = dv::modeBandwidth(_this->mode);
            info->bands = "VHF/UHF PMR, 70 cm";
            info->settleMs = 1500;
            info->modes = "Auto,DMR,dPMR,NXDN48,NXDN96,P25";
        }
        else if (code == DECODER_PROBE_CMD_GET_STATUS && out) {
            DecoderProbeStatus* ps = (DecoderProbeStatus*)out;
            dv::Status st;
            _this->decoder.rx.getStatus(st);
            ps->version = DECODER_PROBE_VERSION;
            ps->synced = st.locked;
            ps->framesOk = (uint32_t)st.framesOk;
            ps->framesBad = (uint32_t)st.framesBad;
            uint64_t tot = st.framesOk + st.framesBad;
            float conf = tot ? (float)st.framesOk / (float)tot : 0.0f;
            if (st.framesOk < 3) { conf *= (float)st.framesOk / 3.0f; }  // few frames: less sure
            ps->confidence = std::clamp(conf, 0.0f, 1.0f);
            snprintf(ps->mode, sizeof(ps->mode), "%s", st.protocol.c_str());
            ps->detail[0] = 0;
            if (!st.protocol.empty()) {
                std::string d;
                char buf[64];
                if (st.colorCode >= 0) { snprintf(buf, sizeof(buf), "CC %d", st.colorCode); d += buf; }
                if (st.nac >= 0) { snprintf(buf, sizeof(buf), "NAC %03X", st.nac); d += buf; }
                if (st.ran >= 0) { snprintf(buf, sizeof(buf), "RAN %d", st.ran); d += buf; }
                for (int i = 0; i < 2; i++) {
                    const dv::CallInfo& c = st.slot[i];
                    if (!c.active) { continue; }
                    if (st.protocol == "DMR" && st.tdma) { d += i ? " TS2" : " TS1"; }
                    if (!c.callType.empty()) { d += " " + c.callType; }
                    if (c.enc == dv::ENC_ENCRYPTED) {
                        d += " encrypted";
                        if (c.algId >= 0) { snprintf(buf, sizeof(buf), " ALG 0x%02X", c.algId); d += buf; }
                    }
                    else if (c.enc == dv::ENC_CLEAR) { d += ", clear"; }
                    break;
                }
                snprintf(ps->detail, sizeof(ps->detail), "%s", d.c_str());
            }
        }
        else if (code == DECODER_PROBE_CMD_RESET_STATUS) {
            _this->decoder.rx.resetCounters();
        }
        else if (code == DECODER_PROBE_CMD_SET_MODE && in) {
            std::string m = (const char*)in;
            int nm = -1;
            if (m.empty() || m == "Auto") { nm = dv::MODE_AUTO; }
            else if (m == "DMR") { nm = dv::MODE_DMR; }
            else if (m == "dPMR") { nm = dv::MODE_DPMR; }
            else if (m == "NXDN48") { nm = dv::MODE_NXDN48; }
            else if (m == "NXDN96") { nm = dv::MODE_NXDN96; }
            else if (m == "P25" || m == "P25 Phase 1") { nm = dv::MODE_P25; }
            if (nm >= 0 && nm != _this->mode) { _this->setMode(nm); }
        }
    }

    static void sampleRateChangeHandler(float sampleRate, void* ctx) {
        DigitalVoiceDecoderModule* _this = (DigitalVoiceDecoderModule*)ctx;
        _this->audioSampleRate = sampleRate;
        _this->resamp.tempStop();
        _this->resamp.setOutSamplerate(_this->audioSampleRate);
        _this->resamp.tempStart();
    }

    std::string name;
    bool enabled = true;
    std::atomic<int> mode{ dv::MODE_AUTO };

    VFOManager::VFO* vfo = nullptr;
    dsp::demod::Quadrature demod;
    dsp::DVDecoderBlock decoder;
    dsp::multirate::RationalResampler<float> resamp;
    dsp::convert::MonoToStereo outconv;

    EventHandler<float> srChangeHandler;
    SinkManager::Stream stream;
    double audioSampleRate = 48000.0;
};

MOD_EXPORT void _INIT_() {
    std::string root = (std::string)core::args["root"];
    json def = json({});
    config.setPath(root + "/digital_voice_decoder_config.json");
    config.load(def);
    config.enableAutoSave();
}

MOD_EXPORT ModuleManager::Instance* _CREATE_INSTANCE_(std::string name) {
    return new DigitalVoiceDecoderModule(name);
}

MOD_EXPORT void _DELETE_INSTANCE_(void* instance) {
    delete (DigitalVoiceDecoderModule*)instance;
}

MOD_EXPORT void _END_() {
    config.disableAutoSave();
    config.save();
}
