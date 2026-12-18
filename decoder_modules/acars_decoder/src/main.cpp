#include <imgui.h>
#include <config.h>
#include <core.h>
#include <gui/gui.h>
#include <gui/style.h>
#include <gui/tuner.h>
#include <signal_path/signal_path.h>
#include <module.h>
#include <dsp/sink/handler_sink.h>
#include <utils/flog.h>
#include <atomic>
#include <ctime>
#include <deque>
#include <mutex>
#include <decoder_probe.h>
#include "acars_dsp.h"

#define CONCAT(a, b) ((std::string(a) + b).c_str())

SDRPP_MOD_INFO{
    /* Name:            */ "acars_decoder",
    /* Description:     */ "ACARS (ARINC 618) AM/MSK 2400 Bd decoder",
    /* Author:          */ "CR34L",
    /* Version:         */ 0, 1, 0,
    /* Max instances    */ -1
};

ConfigManager config;

#define ACARS_BANDWIDTH     8000.0
#define ACARS_MAX_MESSAGES  500

class ACARSDecoderModule : public ModuleManager::Instance {
public:
    ACARSDecoderModule(std::string name) {
        this->name = name;

        config.acquire();
        if (!config.conf.contains(name)) { config.conf[name] = json::object(); }
        config.release(true);

        rx.onMessage = [this](const acars::Message& m) { messageHandler(m); };

        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, 0, ACARS_BANDWIDTH, acars::ACARS_RATE, ACARS_BANDWIDTH, ACARS_BANDWIDTH, true);
        vfo->setSnapInterval(1000);
        sink.init(vfo->output, sinkHandler, this);
        sink.start();

        gui::menu.registerEntry(name, menuHandler, this, this);
        core::modComManager.registerInterface("acars_decoder", name, moduleInterfaceHandler, this);
    }

    ~ACARSDecoderModule() {
        core::modComManager.unregisterInterface(name);
        gui::menu.removeEntry(name);
        if (enabled) {
            sink.stop();
            sigpath::vfoManager.deleteVFO(vfo);
        }
    }

    void postInit() {}

    void enable() {
        if (enabled) { return; }
        double bw = gui::waterfall.getBandwidth();
        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, std::clamp<double>(0, -bw / 2.0, bw / 2.0), ACARS_BANDWIDTH, acars::ACARS_RATE, ACARS_BANDWIDTH, ACARS_BANDWIDTH, true);
        vfo->setSnapInterval(1000);
        sink.setInput(vfo->output);
        sink.start();
        enabled = true;
    }

    void disable() {
        if (!enabled) { return; }
        sink.stop();
        sigpath::vfoManager.deleteVFO(vfo);
        vfo = NULL;
        enabled = false;
    }

    bool isEnabled() {
        return enabled;
    }

private:
    struct Entry {
        std::string time;
        double freq;
        acars::Message msg;
    };

    static void sinkHandler(dsp::complex_t* data, int count, void* ctx) {
        ACARSDecoderModule* _this = (ACARSDecoderModule*)ctx;
        // dsp::complex_t is layout compatible with std::complex<float> (re, im)
        _this->rx.process((const std::complex<float>*)data, (size_t)count);
    }

    void messageHandler(const acars::Message& m) {
        // called from the DSP thread
        if (m.crcOk) { probeOk++; msgOk++; }
        else { probeBad++; msgBad++; }

        Entry e;
        e.msg = m;
        time_t now = time(NULL);
        tm ltm;
        localtime_r(&now, &ltm);
        char tbuf[32];
        strftime(tbuf, sizeof(tbuf), "%H:%M:%S", &ltm);
        e.time = tbuf;
        e.freq = gui::waterfall.getCenterFrequency() + (vfo ? vfo->getOffset() : 0.0);

        if (m.crcOk) {
            std::lock_guard<std::mutex> lck(probeMtx);
            probeLast = m.addr + " label " + acars::printableLabel(m.label);
        }

        std::lock_guard<std::mutex> lck(mtx);
        if (!m.crcOk && !showBad) { return; }
        messages.push_front(std::move(e));
        while (messages.size() > ACARS_MAX_MESSAGES) { messages.pop_back(); }
    }

    // Decoder probe interface (decoder_probe.h), used by Signal Analysis
    static void moduleInterfaceHandler(int code, void* in, void* out, void* ctx) {
        ACARSDecoderModule* _this = (ACARSDecoderModule*)ctx;
        if (code == DECODER_PROBE_CMD_GET_INFO && out) {
            DecoderProbeInfo* info = (DecoderProbeInfo*)out;
            info->version = DECODER_PROBE_VERSION;
            info->system = "ACARS";
            info->modulations = "MSK,AM (analog)";
            info->symbolRate = 2400;
            info->bandwidth = ACARS_BANDWIDTH;
            info->bands = "129-137 MHz (131.525/131.725/131.825)";
            info->settleMs = 15000;
            info->modes = "";
        }
        else if (code == DECODER_PROBE_CMD_GET_STATUS && out) {
            DecoderProbeStatus* ps = (DecoderProbeStatus*)out;
            const uint32_t ok = _this->probeOk, bad = _this->probeBad;
            std::string last;
            {
                std::lock_guard<std::mutex> lck(_this->probeMtx);
                last = _this->probeLast;
            }
            ps->version = DECODER_PROBE_VERSION;
            ps->synced = ok > 0;
            // SYN SYN SOH + parity per char + 16 bit BCS: one good message is near certain
            ps->confidence = ok >= 2 ? 1.0f : ok == 1 ? 0.9f : (bad > 0 ? 0.3f : 0.0f);
            ps->framesOk = ok;
            ps->framesBad = bad;
            ps->mode[0] = 0;
            if (ok > 0) { snprintf(ps->detail, sizeof(ps->detail), "%u msgs, last %s", ok, last.c_str()); }
            else if (bad > 0) { snprintf(ps->detail, sizeof(ps->detail), "%u msgs with CRC errors", bad); }
            else { ps->detail[0] = 0; }
        }
        else if (code == DECODER_PROBE_CMD_RESET_STATUS) {
            _this->probeOk = 0;
            _this->probeBad = 0;
            std::lock_guard<std::mutex> lck(_this->probeMtx);
            _this->probeLast.clear();
        }
        // DECODER_PROBE_CMD_SET_MODE: no modes, ignored
    }

    static void menuHandler(void* ctx) {
        ACARSDecoderModule* _this = (ACARSDecoderModule*)ctx;
        float menuWidth = ImGui::GetContentRegionAvail().x;

        if (!_this->enabled) { style::beginDisabled(); }

        // Quick tune (Europe)
        static const double freqs[] = { 131.525e6, 131.725e6, 131.825e6 };
        float sp = ImGui::GetStyle().ItemSpacing.x;
        float btnWidth = (menuWidth - 2 * sp) / 3.0f;
        for (int i = 0; i < 3; i++) {
            if (i) { ImGui::SameLine(); }
            char lbl[64];
            snprintf(lbl, sizeof(lbl), "%.3f##acars_qt%d_%s", freqs[i] / 1e6, i, _this->name.c_str());
            if (ImGui::Button(lbl, ImVec2(btnWidth, 0)) && _this->enabled) {
                tuner::tune(tuner::TUNER_MODE_NORMAL, _this->name, freqs[i]);
            }
        }
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Europe. Others: 129.125, 130.025, 130.450, 131.550 MHz"); }

        uint64_t ok = _this->msgOk, bad = _this->msgBad;
        ImGui::Text("Messages: %llu  CRC OK: %llu", (unsigned long long)(ok + bad), (unsigned long long)ok);

        {
            std::lock_guard<std::mutex> lck(_this->mtx);
            ImGui::Checkbox(CONCAT("Show bad CRC##acars_bad_", _this->name), &_this->showBad);
        }
        ImGui::SameLine();
        if (ImGui::Button(CONCAT("Clear##acars_clear_", _this->name), ImVec2(ImGui::GetContentRegionAvail().x, 0))) {
            std::lock_guard<std::mutex> lck(_this->mtx);
            _this->messages.clear();
            _this->msgOk = 0;
            _this->msgBad = 0;
        }

        {
            std::lock_guard<std::mutex> lck(_this->mtx);
            ImGuiTableFlags flags = ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_Resizable | ImGuiTableFlags_ScrollY | ImGuiTableFlags_ScrollX | ImGuiTableFlags_SizingFixedFit;
            if (ImGui::BeginTable(CONCAT("##acars_msgs_", _this->name), 8, flags, ImVec2(0, 320))) {
                ImGui::TableSetupScrollFreeze(0, 1);
                ImGui::TableSetupColumn("Time");
                ImGui::TableSetupColumn("MHz");
                ImGui::TableSetupColumn("Reg");
                ImGui::TableSetupColumn("Flight");
                ImGui::TableSetupColumn("Label");
                ImGui::TableSetupColumn("Blk");
                ImGui::TableSetupColumn("CRC");
                ImGui::TableSetupColumn("Text");
                ImGui::TableHeadersRow();
                for (auto& e : _this->messages) {
                    const acars::Message& m = e.msg;
                    ImGui::TableNextRow();
                    ImGui::TableSetColumnIndex(0);
                    ImGui::TextUnformatted(e.time.c_str());
                    ImGui::TableSetColumnIndex(1);
                    ImGui::Text("%.3f", e.freq / 1e6);
                    ImGui::TableSetColumnIndex(2);
                    ImGui::TextUnformatted(acars::registration(m.addr).c_str());
                    ImGui::TableSetColumnIndex(3);
                    ImGui::TextUnformatted(m.flight.c_str());
                    ImGui::TableSetColumnIndex(4);
                    std::string lbl = acars::printableLabel(m.label);
                    ImGui::TextUnformatted(lbl.c_str());
                    const char* meaning = acars::labelMeaning(m.label);
                    if (meaning[0] && ImGui::IsItemHovered()) { ImGui::SetTooltip("%s", meaning); }
                    ImGui::TableSetColumnIndex(5);
                    char bid[2] = { (m.blockId >= 0x20 && m.blockId < 0x7F) ? m.blockId : '?', 0 };
                    ImGui::TextUnformatted(bid);
                    if (ImGui::IsItemHovered()) { ImGui::SetTooltip("%s", m.downlink ? "Downlink (aircraft)" : "Uplink (ground)"); }
                    ImGui::TableSetColumnIndex(6);
                    if (m.crcOk) {
                        ImGui::TextColored(ImVec4(0.3f, 0.9f, 0.4f, 1.0f), m.corrected ? "fixed" : "ok");
                    }
                    else {
                        ImGui::TextColored(ImVec4(0.95f, 0.35f, 0.3f, 1.0f), "bad");
                    }
                    ImGui::TableSetColumnIndex(7);
                    ImGui::TextUnformatted(m.text.c_str());
                    if (ImGui::IsItemHovered() && !m.text.empty()) {
                        ImGui::BeginTooltip();
                        ImGui::PushTextWrapPos(ImGui::GetFontSize() * 35.0f);
                        ImGui::Text("%s  mode %c  label %s%s%s", m.addr.c_str(), (m.mode >= 0x20 && m.mode < 0x7F) ? m.mode : '?',
                                    lbl.c_str(), meaning[0] ? " - " : "", meaning);
                        if (!m.msgNo.empty()) { ImGui::Text("Msg no %s  flight %s", m.msgNo.c_str(), m.flight.c_str()); }
                        ImGui::TextUnformatted(m.text.c_str());
                        ImGui::PopTextWrapPos();
                        ImGui::EndTooltip();
                    }
                }
                ImGui::EndTable();
            }
        }

        if (!_this->enabled) { style::endDisabled(); }
    }

    std::string name;
    bool enabled = true;

    VFOManager::VFO* vfo = NULL;
    dsp::sink::Handler<dsp::complex_t> sink;
    acars::Receiver rx;
    std::atomic<uint64_t> msgOk{ 0 };
    std::atomic<uint64_t> msgBad{ 0 };

    // Decoder probe counters since the last DECODER_PROBE_CMD_RESET_STATUS
    std::atomic<uint32_t> probeOk{ 0 };
    std::atomic<uint32_t> probeBad{ 0 };
    std::mutex probeMtx; // guards probeLast
    std::string probeLast;

    std::mutex mtx; // guards messages, showBad
    std::deque<Entry> messages;
    bool showBad = false;
};

MOD_EXPORT void _INIT_() {
    json def = json({});
    config.setPath(core::args["root"].s() + "/acars_decoder_config.json");
    config.load(def);
    config.enableAutoSave();
}

MOD_EXPORT ModuleManager::Instance* _CREATE_INSTANCE_(std::string name) {
    return new ACARSDecoderModule(name);
}

MOD_EXPORT void _DELETE_INSTANCE_(void* instance) {
    delete (ACARSDecoderModule*)instance;
}

MOD_EXPORT void _END_() {
    config.disableAutoSave();
    config.save();
}
