#include <imgui.h>
#include <config.h>
#include <core.h>
#include <gui/style.h>
#include <gui/gui.h>
#include <signal_path/signal_path.h>
#include <module.h>
#include <gui/widgets/folder_select.h>
#include <utils/optionlist.h>
#include "decoder.h"
#include "pocsag/decoder.h"
#include "flex/decoder.h"
#include <ctime>
#include <deque>
#include <fstream>
#include <mutex>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <decoder_probe.h>

#define CONCAT(a, b) ((std::string(a) + b).c_str())
#define PAGER_MAX_MESSAGES 500

SDRPP_MOD_INFO{
    /* Name:            */ "pager_decoder",
    /* Description:     */ "POCSAG and Flex Pager Decoder",
    /* Author:          */ "Ryzerth",
    /* Version:         */ 0, 1, 0,
    /* Max instances    */ -1
};

ConfigManager config;

enum Protocol {
    PROTOCOL_INVALID = -1,
    PROTOCOL_POCSAG,
    PROTOCOL_FLEX
};

class PagerDecoderModule : public ModuleManager::Instance {
public:
    PagerDecoderModule(std::string name) {
        this->name = name;

        // Per instance log file
        std::string safe;
        for (char c : name) { safe += (isalnum((unsigned char)c) || c == '-' || c == '_') ? c : '_'; }
        logPath = core::args["root"].s() + "/pager_log_" + safe + ".txt";

        // Load config
        config.acquire();
        if (!config.conf.contains(name)) { config.conf[name] = json::object(); }
        if (config.conf[name].contains("log")) { logEnabled = config.conf[name]["log"]; }
        config.release(true);

        // Define protocols
        protocols.define("POCSAG", PROTOCOL_POCSAG);
        //protocols.define("FLEX", PROTOCOL_FLEX);

        // Initialize VFO with default values
        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, 0, 12500, 24000, 12500, 12500, true);
        vfo->setSnapInterval(1);

        // Select the protocol
        selectProtocol(PROTOCOL_POCSAG);

        gui::menu.registerEntry(name, menuHandler, this, this);
        gui::menu.setEntryIcon(name, menuicons::PAGER, ImVec4(0.85f, 0.32f, 0.72f, 1.0f)); // own sidebar/VFO icon
        core::modComManager.registerInterface("pager_decoder", name, moduleInterfaceHandler, this);
    }

    ~PagerDecoderModule() {
        core::modComManager.unregisterInterface(name);
        gui::menu.removeEntry(name);
        gui::menu.clearEntryIcon(name);
        // Stop DSP
        if (enabled) {
            decoder->stop();
            decoder.reset();
            sigpath::vfoManager.deleteVFO(vfo);
        }
        decoder.reset();
        std::lock_guard<std::mutex> lck(msgMtx);
        if (logFile.is_open()) { logFile.close(); }
    }

    void postInit() {}

    void enable() {
        if (enabled) { return; }
        double bw = gui::waterfall.getBandwidth();
        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, std::clamp<double>(0, -bw / 2.0, bw / 2.0), 12500, 24000, 12500, 12500, true);
        vfo->setSnapInterval(1);

        decoder->setVFO(vfo);
        decoder->start();

        enabled = true;
    }

    void disable() {
        if (!enabled) { return; }
        decoder->stop();
        sigpath::vfoManager.deleteVFO(vfo);
        enabled = false;
    }

    bool isEnabled() {
        return enabled;
    }

    void selectProtocol(Protocol newProto) {
        // Cannot change while disabled
        if (!enabled) { return; }

        // If the protocol hasn't changed, no need to do anything
        if (newProto == proto) { return; }

        // Delete current decoder
        std::lock_guard<std::mutex> lck(decoderMtx);
        decoder.reset();

        // Create a new decoder
        switch (newProto) {
        case PROTOCOL_POCSAG:
            decoder = std::make_unique<POCSAGDecoder>(name, vfo);
            break;
        case PROTOCOL_FLEX:
            decoder = std::make_unique<FLEXDecoder>(name, vfo);
            break;
        default:
            flog::error("Tried to select unknown pager protocol");
            return;
        }

        // Collect decoded messages
        decoder->onMessage = [this](const PagerMessage& m) { messageHandler(m); };

        // Start the new decoder
        decoder->start();

        // Save selected protocol
        proto = newProto;
    }

private:
    struct MessageEntry {
        std::string time;
        PagerMessage msg;
    };

    void messageHandler(const PagerMessage& m) {
        probeMessages++;
        time_t now = time(NULL);
        tm ltm;
        localtime_r(&now, &ltm);
        char tbuf[32];
        strftime(tbuf, sizeof(tbuf), "%H:%M:%S", &ltm);

        std::lock_guard<std::mutex> lck(msgMtx);
        if (logEnabled) {
            if (!logFile.is_open()) { logFile.open(logPath, std::ios::app); }
            if (logFile.is_open()) {
                char dbuf[32];
                strftime(dbuf, sizeof(dbuf), "%Y-%m-%d %H:%M:%S", &ltm);
                logFile << dbuf << " " << protocols.key(protoId) << " addr=" << m.address << " func=" << m.function << " " << m.type << ": " << m.text << "\n";
                logFile.flush();
            }
        }
        messages.push_front({ tbuf, m });
        while (messages.size() > PAGER_MAX_MESSAGES) { messages.pop_back(); }
    }

    // Decoder probe interface (decoder_probe.h), used by Signal Analysis.
    // Counters are the decoder's running totals minus the values at the last reset.
    static void moduleInterfaceHandler(int code, void* in, void* out, void* ctx) {
        PagerDecoderModule* _this = (PagerDecoderModule*)ctx;
        std::lock_guard<std::mutex> lck(_this->decoderMtx);
        Decoder* dec = _this->decoder.get();
        if (code == DECODER_PROBE_CMD_GET_INFO && out) {
            DecoderProbeInfo* info = (DecoderProbeInfo*)out;
            info->version = DECODER_PROBE_VERSION;
            info->system = "POCSAG";
            info->modulations = "2FSK";
            info->symbolRate = dec ? dec->getBaudrate() : 1200;
            info->bandwidth = 12500;
            info->bands = "pager bands (e.g. 439.9875, 466 MHz)";
            info->settleMs = 8000;
            info->modes = "512,1200,2400";
        }
        else if (code == DECODER_PROBE_CMD_GET_STATUS && out) {
            DecoderProbeStatus* ps = (DecoderProbeStatus*)out;
            Decoder::ProbeCounters c;
            if (dec) { c = dec->probeCounters(); }
            const uint64_t ok = c.ok >= _this->probeBaseOk ? c.ok - _this->probeBaseOk : c.ok;
            const uint64_t bad = c.bad >= _this->probeBaseBad ? c.bad - _this->probeBaseBad : c.bad;
            const int64_t now = std::chrono::steady_clock::now().time_since_epoch().count();
            const int64_t window = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::milliseconds(8000)).count();
            const int baud = dec ? dec->getBaudrate() : 0;
            ps->version = DECODER_PROBE_VERSION;
            // a sync word was followed by a batch since the reset and within the last 8 s
            ps->synced = _this->enabled && c.lastSyncTime > _this->probeResetTime && now - c.lastSyncTime < window;
            ps->framesOk = (uint32_t)ok;
            ps->framesBad = (uint32_t)bad;
            // Random bits pass the BCH(31,21) 2-bit correction ~30% of the time, a real
            // signal nearly always: scale the valid share from 50% to 95% onto 0..1, weighted
            // by the amount of evidence (two batches = 32 codewords for full weight)
            const uint64_t total = ok + bad;
            float conf = 0.0f;
            if (total > 0) {
                const float ratio = (float)ok / (float)total;
                conf = std::clamp((ratio - 0.5f) / 0.45f, 0.0f, 1.0f) * std::min(1.0f, total / 32.0f);
            }
            ps->confidence = conf;
            snprintf(ps->mode, sizeof(ps->mode), "%d", baud);
            snprintf(ps->detail, sizeof(ps->detail), "POCSAG %d Bd, %u messages", baud, (unsigned)_this->probeMessages.load());
        }
        else if (code == DECODER_PROBE_CMD_RESET_STATUS) {
            Decoder::ProbeCounters c;
            if (dec) { c = dec->probeCounters(); }
            _this->probeBaseOk = c.ok;
            _this->probeBaseBad = c.bad;
            _this->probeResetTime = std::chrono::steady_clock::now().time_since_epoch().count();
            _this->probeMessages = 0;
        }
        else if (code == DECODER_PROBE_CMD_SET_MODE && in && dec) {
            // "" = auto: keep the current baudrate
            int baud = atoi((const char*)in);
            if (baud == 512 || baud == 1200 || baud == 2400) { dec->setBaudrate(baud); }
        }
    }

    static void menuHandler(void* ctx) {
        PagerDecoderModule* _this = (PagerDecoderModule*)ctx;

        float menuWidth = ImGui::GetContentRegionAvail().x;

        if (!_this->enabled) { style::beginDisabled(); }

        ImGui::LeftLabel("Protocol");
        ImGui::FillWidth();
        if (ImGui::Combo(("##pager_decoder_proto_" + _this->name).c_str(), &_this->protoId, _this->protocols.txt)) {
            _this->selectProtocol(_this->protocols.value(_this->protoId));
        }

        if (_this->decoder) { _this->decoder->showMenu(); }

        if (ImGui::Checkbox(("Log to file##pager_decoder_log_" + _this->name).c_str(), &_this->logEnabled)) {
            {
                std::lock_guard<std::mutex> lck(_this->msgMtx);
                if (!_this->logEnabled && _this->logFile.is_open()) { _this->logFile.close(); }
            }
            config.acquire();
            config.conf[_this->name]["log"] = _this->logEnabled;
            config.release(true);
        }
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip("%s", _this->logPath.c_str()); }
        ImGui::SameLine();
        if (ImGui::Button(("Clear##pager_decoder_clear_" + _this->name).c_str(), ImVec2(ImGui::GetContentRegionAvail().x, 0))) {
            std::lock_guard<std::mutex> lck(_this->msgMtx);
            _this->messages.clear();
        }

        {
            std::lock_guard<std::mutex> lck(_this->msgMtx);
            ImGui::Text("Messages (%d)", (int)_this->messages.size());
            ImGuiTableFlags flags = ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_Resizable | ImGuiTableFlags_ScrollY | ImGuiTableFlags_ScrollX | ImGuiTableFlags_SizingFixedFit;
            if (ImGui::BeginTable(("##pager_decoder_msgs_" + _this->name).c_str(), 5, flags, ImVec2(0, 250))) {
                ImGui::TableSetupScrollFreeze(0, 1);
                ImGui::TableSetupColumn("Time");
                ImGui::TableSetupColumn("Address");
                ImGui::TableSetupColumn("Func");
                ImGui::TableSetupColumn("Type");
                ImGui::TableSetupColumn("Text");
                ImGui::TableHeadersRow();
                for (auto& e : _this->messages) {
                    ImGui::TableNextRow();
                    ImGui::TableSetColumnIndex(0);
                    ImGui::TextUnformatted(e.time.c_str());
                    ImGui::TableSetColumnIndex(1);
                    ImGui::Text("%u", e.msg.address);
                    ImGui::TableSetColumnIndex(2);
                    ImGui::Text("%d", e.msg.function);
                    ImGui::TableSetColumnIndex(3);
                    ImGui::TextUnformatted(e.msg.type.c_str());
                    ImGui::TableSetColumnIndex(4);
                    ImGui::TextUnformatted(e.msg.text.c_str());
                    if (ImGui::IsItemHovered() && !e.msg.text.empty()) { ImGui::SetTooltip("%s", e.msg.text.c_str()); }
                }
                ImGui::EndTable();
            }
        }

        if (!_this->enabled) { style::endDisabled(); }
    }

    std::string name;
    bool enabled = true;

    Protocol proto = PROTOCOL_INVALID;
    int protoId = 0;

    OptionList<std::string, Protocol> protocols;

    // DSP Chain
    VFOManager::VFO* vfo;
    std::unique_ptr<Decoder> decoder;
    std::mutex decoderMtx; // guards replacing `decoder` against the probe interface

    // Decoder probe state, only touched under decoderMtx (except the atomic message count)
    uint64_t probeBaseOk = 0;
    uint64_t probeBaseBad = 0;
    int64_t probeResetTime = 0;
    std::atomic<uint32_t> probeMessages{ 0 };

    bool showLines = false;

    std::mutex msgMtx;
    std::deque<MessageEntry> messages;
    bool logEnabled = false;
    std::string logPath;
    std::ofstream logFile;
};

MOD_EXPORT void _INIT_() {
    // Create default recording directory
    json def = json({});
    config.setPath(core::args["root"].s() + "/pager_decoder_config.json");
    config.load(def);
    config.enableAutoSave();
}

MOD_EXPORT ModuleManager::Instance* _CREATE_INSTANCE_(std::string name) {
    return new PagerDecoderModule(name);
}

MOD_EXPORT void _DELETE_INSTANCE_(void* instance) {
    delete (PagerDecoderModule*)instance;
}

MOD_EXPORT void _END_() {
    config.disableAutoSave();
    config.save();
}
