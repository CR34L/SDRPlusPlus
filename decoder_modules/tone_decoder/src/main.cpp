#include <imgui.h>
#include <config.h>
#include <core.h>
#include <gui/gui.h>
#include <gui/style.h>
#include <signal_path/signal_path.h>
#include <module.h>
#include <dsp/sink/handler_sink.h>
#include <utils/flog.h>
#include <atomic>
#include <ctime>
#include <deque>
#include <mutex>
#include <decoder_probe.h>
#include "tone_dsp.h"

#define CONCAT(a, b) ((std::string(a) + b).c_str())

SDRPP_MOD_INFO{
    /* Name:            */ "tone_decoder",
    /* Description:     */ "DTMF / 5-tone (ZVEI, CCIR, EEA) / CTCSS / DCS decoder",
    /* Author:          */ "CR34L",
    /* Version:         */ 0, 1, 0,
    /* Max instances    */ -1
};

ConfigManager config;

#define TONE_SAMPLERATE 16000.0
#define TONE_BANDWIDTH  12500.0
#define TONE_MAX_EVENTS 500

class ToneDecoderModule : public ModuleManager::Instance {
public:
    ToneDecoderModule(std::string name) {
        this->name = name;

        config.acquire();
        if (!config.conf.contains(name)) { config.conf[name] = json::object(); }
        json& c = config.conf[name];
        if (c.contains("dtmf")) { enDtmf = c["dtmf"]; }
        if (c.contains("selcall")) { enSelcall = c["selcall"]; }
        if (c.contains("ctcss")) { enCtcss = c["ctcss"]; }
        if (c.contains("dcs")) { enDcs = c["dcs"]; }
        config.release(true);

        dec.init(TONE_SAMPLERATE);
        applyEnables();
        dec.onEvent = [this](const tonedec::Event& e) { eventHandler(e); };
        dec.onDtmfDigit = [this](double, char c) { digitHandler(c); };

        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, 0, TONE_BANDWIDTH, TONE_SAMPLERATE, TONE_BANDWIDTH, TONE_BANDWIDTH, true);
        vfo->setSnapInterval(1250);
        sink.init(vfo->output, sinkHandler, this);
        sink.start();

        gui::menu.registerEntry(name, menuHandler, this, this);
        gui::menu.setEntryIcon(name, menuicons::KEYPAD, ImVec4(0.95f, 0.70f, 0.25f, 1.0f));
        core::modComManager.registerInterface("tone_decoder", name, moduleInterfaceHandler, this);
    }

    ~ToneDecoderModule() {
        core::modComManager.unregisterInterface(name);
        gui::menu.removeEntry(name);
        gui::menu.clearEntryIcon(name);
        if (enabled) {
            sink.stop();
            sigpath::vfoManager.deleteVFO(vfo);
        }
    }

    void postInit() {}

    void enable() {
        if (enabled) { return; }
        double bw = gui::waterfall.getBandwidth();
        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, std::clamp<double>(0, -bw / 2.0, bw / 2.0), TONE_BANDWIDTH, TONE_SAMPLERATE, TONE_BANDWIDTH, TONE_BANDWIDTH, true);
        vfo->setSnapInterval(1250);
        resetRequested = true;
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
        ctcssNow = -1;
        dcsNow = -1;
    }

    bool isEnabled() {
        return enabled;
    }

private:
    struct EventEntry {
        std::string time;
        std::string type;
        std::string value;
    };

    void applyEnables() {
        dec.enDtmf = enDtmf;
        dec.enSelcall = enSelcall;
        dec.enCtcss = enCtcss;
        dec.enDcs = enDcs;
    }

    static void sinkHandler(dsp::complex_t* data, int count, void* ctx) {
        ToneDecoderModule* _this = (ToneDecoderModule*)ctx;
        if (_this->resetRequested.exchange(false)) {
            _this->dec.reset();
            std::lock_guard<std::mutex> lck(_this->mtx);
            _this->pendingDtmf.clear();
        }
        // dsp::complex_t is layout compatible with std::complex<float> (re, im)
        _this->dec.processIQ((const std::complex<float>*)data, (size_t)count);
        _this->ctcssNow = _this->dec.ctcssStable();
        _this->dcsNow = _this->dec.dcsStable();
    }

    static std::string nowString() {
        time_t now = time(NULL);
        tm ltm;
        localtime_r(&now, &ltm);
        char tbuf[32];
        strftime(tbuf, sizeof(tbuf), "%H:%M:%S", &ltm);
        return tbuf;
    }

    void digitHandler(char c) {
        probeOk++;
        {
            std::lock_guard<std::mutex> lck(probeMtx);
            probeDtmfDigits++;
            if (probeKind.empty()) { probeKind = "DTMF"; }
        }
        std::lock_guard<std::mutex> lck(mtx);
        pendingDtmf += c;
    }

    void eventHandler(const tonedec::Event& e) {
        if (e.type == "5-tone" || e.type == "CTCSS" || e.type == "DCS") {
            probeOk++;
            std::lock_guard<std::mutex> lck(probeMtx);
            if (e.type == "5-tone") {
                probeSelcallStd = e.value.substr(0, e.value.find(' '));
                probeKind = probeSelcallStd;
            }
            else if (probeKind.empty()) { probeKind = e.type; }
        }
        EventEntry en{ nowString(), e.type, e.value };
        std::lock_guard<std::mutex> lck(mtx);
        if (e.type == "DTMF") { pendingDtmf.clear(); }
        events.push_front(std::move(en));
        while (events.size() > TONE_MAX_EVENTS) { events.pop_back(); }
    }

    // Decoder probe interface (decoder_probe.h), used by Signal Analysis
    static void moduleInterfaceHandler(int code, void* in, void* out, void* ctx) {
        ToneDecoderModule* _this = (ToneDecoderModule*)ctx;
        if (code == DECODER_PROBE_CMD_GET_INFO && out) {
            DecoderProbeInfo* info = (DecoderProbeInfo*)out;
            info->version = DECODER_PROBE_VERSION;
            info->system = "Tones (DTMF / 5-tone / CTCSS / DCS)";
            info->modulations = "FM (analog)";
            info->symbolRate = 0;
            info->bandwidth = TONE_BANDWIDTH;
            info->bands = "any NFM channel";
            info->settleMs = 4000;
            info->modes = "";
        }
        else if (code == DECODER_PROBE_CMD_GET_STATUS && out) {
            DecoderProbeStatus* ps = (DecoderProbeStatus*)out;
            const uint32_t ok = _this->probeOk;
            const int ct = _this->enabled ? (int)_this->ctcssNow : -1;
            const int dc = _this->enabled ? (int)_this->dcsNow : -1;
            int digits;
            std::string selStd, kind;
            {
                std::lock_guard<std::mutex> lck(_this->probeMtx);
                digits = _this->probeDtmfDigits;
                selStd = _this->probeSelcallStd;
                kind = _this->probeKind;
            }
            ps->version = DECODER_PROBE_VERSION;
            ps->synced = ok > 0 || ct >= 0 || dc >= 0;
            float conf = 0.0f;
            if (!selStd.empty() || dc >= 0) { conf = 0.95f; }
            else if (digits >= 2) { conf = 0.9f; }
            else if (ct >= 0) { conf = 0.85f; }
            else if (digits == 1) { conf = 0.7f; }
            else if (ok > 0) { conf = 0.6f; } // CTCSS seen earlier but lost
            ps->confidence = conf;
            ps->framesOk = ok;
            ps->framesBad = 0;
            if (kind.empty()) { kind = dc >= 0 ? "DCS" : ct >= 0 ? "CTCSS" : ""; }
            snprintf(ps->mode, sizeof(ps->mode), "%s", kind.c_str());

            std::string detail;
            auto add = [&detail](const std::string& s) {
                if (!detail.empty()) { detail += ", "; }
                detail += s;
            };
            if (!selStd.empty()) { add(selStd + " sequence"); }
            if (digits > 0) { add("DTMF " + std::to_string(digits) + (digits == 1 ? " digit" : " digits")); }
            if (dc >= 0) { add("DCS " + tonedec::dcsName(dc & 0x1FF, (dc >> 9) != 0)); }
            else if (ct >= 0) {
                char buf[32];
                snprintf(buf, sizeof(buf), "CTCSS %.1f", tonedec::CTCSS_TONES[ct]);
                add(buf);
            }
            snprintf(ps->detail, sizeof(ps->detail), "%s", detail.c_str());
        }
        else if (code == DECODER_PROBE_CMD_RESET_STATUS) {
            _this->probeOk = 0;
            _this->resetRequested = true; // decoder state (stable CTCSS/DCS) is reset in the DSP thread
            _this->ctcssNow = -1;
            _this->dcsNow = -1;
            std::lock_guard<std::mutex> lck(_this->probeMtx);
            _this->probeDtmfDigits = 0;
            _this->probeSelcallStd.clear();
            _this->probeKind.clear();
        }
        // DECODER_PROBE_CMD_SET_MODE: no modes, ignored
    }

    void saveEnables() {
        applyEnables();
        config.acquire();
        config.conf[name]["dtmf"] = enDtmf;
        config.conf[name]["selcall"] = enSelcall;
        config.conf[name]["ctcss"] = enCtcss;
        config.conf[name]["dcs"] = enDcs;
        config.release(true);
    }

    static void menuHandler(void* ctx) {
        ToneDecoderModule* _this = (ToneDecoderModule*)ctx;

        if (!_this->enabled) { style::beginDisabled(); }

        bool changed = false;
        changed |= ImGui::Checkbox(CONCAT("DTMF##tone_dtmf_", _this->name), &_this->enDtmf);
        ImGui::SameLine();
        changed |= ImGui::Checkbox(CONCAT("5-tone##tone_sel_", _this->name), &_this->enSelcall);
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip("ZVEI1/2/3, CCIR, EEA (auto detected) + follow-up tones"); }
        ImGui::SameLine();
        changed |= ImGui::Checkbox(CONCAT("CTCSS##tone_ctcss_", _this->name), &_this->enCtcss);
        ImGui::SameLine();
        changed |= ImGui::Checkbox(CONCAT("DCS##tone_dcs_", _this->name), &_this->enDcs);
        if (changed) { _this->saveEnables(); }

        // Current sub-audio state
        const int ct = _this->enabled ? (int)_this->ctcssNow : -1;
        const int dc = _this->enabled ? (int)_this->dcsNow : -1;
        if (dc >= 0) {
            std::string n = tonedec::dcsName(dc & 0x1FF, (dc >> 9) != 0);
            std::string a = tonedec::dcsAlias(dc & 0x1FF, (dc >> 9) != 0);
            ImGui::Text("Sub-audio: DCS %s%s%s%s", n.c_str(), a.empty() ? "" : " (=", a.c_str(), a.empty() ? "" : ")");
        }
        else if (ct >= 0) { ImGui::Text("Sub-audio: CTCSS %.1f Hz", tonedec::CTCSS_TONES[ct]); }
        else { ImGui::TextUnformatted("Sub-audio: none"); }

        {
            std::lock_guard<std::mutex> lck(_this->mtx);
            if (!_this->pendingDtmf.empty()) { ImGui::Text("DTMF: %s_", _this->pendingDtmf.c_str()); }
        }

        if (ImGui::Button(CONCAT("Clear##tone_clear_", _this->name), ImVec2(ImGui::GetContentRegionAvail().x, 0))) {
            std::lock_guard<std::mutex> lck(_this->mtx);
            _this->events.clear();
            _this->pendingDtmf.clear();
        }

        {
            std::lock_guard<std::mutex> lck(_this->mtx);
            ImGuiTableFlags flags = ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_Resizable | ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingFixedFit;
            if (ImGui::BeginTable(CONCAT("##tone_events_", _this->name), 3, flags, ImVec2(0, 240))) {
                ImGui::TableSetupScrollFreeze(0, 1);
                ImGui::TableSetupColumn("Time");
                ImGui::TableSetupColumn("Type");
                ImGui::TableSetupColumn("Value", ImGuiTableColumnFlags_WidthStretch);
                ImGui::TableHeadersRow();
                for (auto& e : _this->events) {
                    ImGui::TableNextRow();
                    ImGui::TableSetColumnIndex(0);
                    ImGui::TextUnformatted(e.time.c_str());
                    ImGui::TableSetColumnIndex(1);
                    ImGui::TextUnformatted(e.type.c_str());
                    ImGui::TableSetColumnIndex(2);
                    ImGui::TextUnformatted(e.value.c_str());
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
    tonedec::ToneDecoder dec;
    std::atomic<bool> resetRequested{ false };
    std::atomic<int> ctcssNow{ -1 };
    std::atomic<int> dcsNow{ -1 };

    bool enDtmf = true, enSelcall = true, enCtcss = true, enDcs = true;

    // Decoder probe state since the last DECODER_PROBE_CMD_RESET_STATUS
    std::atomic<uint32_t> probeOk{ 0 };
    std::mutex probeMtx; // guards the strings/counters below
    int probeDtmfDigits = 0;
    std::string probeSelcallStd;
    std::string probeKind;

    std::mutex mtx; // guards events, pendingDtmf
    std::deque<EventEntry> events;
    std::string pendingDtmf;
};

MOD_EXPORT void _INIT_() {
    json def = json({});
    config.setPath(core::args["root"].s() + "/tone_decoder_config.json");
    config.load(def);
    config.enableAutoSave();
}

MOD_EXPORT ModuleManager::Instance* _CREATE_INSTANCE_(std::string name) {
    return new ToneDecoderModule(name);
}

MOD_EXPORT void _DELETE_INSTANCE_(void* instance) {
    delete (ToneDecoderModule*)instance;
}

MOD_EXPORT void _END_() {
    config.disableAutoSave();
    config.save();
}
