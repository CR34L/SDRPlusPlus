// ISM band live decoder: streams a VFO's IQ into an rtl_433 child process and shows the
// decoded devices (weather stations, sensors, TPMS, remotes...). Receive only.
#include <imgui.h>
#include <config.h>
#include <core.h>
#include <module.h>
#include <gui/gui.h>
#include <gui/style.h>
#include <gui/tuner.h>
#include <signal_path/signal_path.h>
#include <dsp/sink/handler_sink.h>
#include <utils/flog.h>
#include <atomic>
#include <chrono>
#include <cmath>
#include <fstream>
#include <mutex>
#include <set>
#include <thread>
#include <decoder_probe.h>
#include "rtl433_proc.h"
#include "device_table.h"

#define CONCAT(a, b) ((std::string(a) + b).c_str())

SDRPP_MOD_INFO{
    /* Name:            */ "ism_decoder",
    /* Description:     */ "ISM band live decoder (rtl_433)",
    /* Author:          */ "CR34L",
    /* Version:         */ 0, 1, 0,
    /* Max instances    */ -1
};

ConfigManager config;

static constexpr int VFO_SAMPLERATE = 250000;
static constexpr double VFO_BANDWIDTH = 200000.0;
static constexpr double VFO_SNAP = 10000.0;
static constexpr double RESTART_FREQ_DELTA = 5000.0;  // rtl_433 is restarted when the VFO moves further
static constexpr auto FREQ_SETTLE_TIME = std::chrono::milliseconds(500);
static constexpr auto RESTART_DELAY = std::chrono::seconds(3);
static constexpr size_t MAX_DEVICES = 100;

class ISMDecoderModule : public ModuleManager::Instance {
public:
    ISMDecoderModule(std::string name) : name(name), table(MAX_DEVICES) {
        config.acquire();
        if (!config.conf.contains(name)) { config.conf[name] = json::object(); }
        if (!config.conf[name].contains("protocols")) { config.conf[name]["protocols"] = ""; }
        if (!config.conf[name].contains("logJson")) { config.conf[name]["logJson"] = false; }
        std::string prot = config.conf[name]["protocols"];
        snprintf(protocols, sizeof(protocols), "%s", prot.c_str());
        logJson = config.conf[name]["logJson"];
        config.release(true);

        std::string safe;
        for (char c : name) { safe += (isalnum((unsigned char)c) || c == '-' || c == '_') ? c : '_'; }
        logPath = (std::string)core::args["root"] + "/ism_log_" + safe + ".jsonl";

        sink.init(nullptr, sinkHandler, this);
        enable();
        gui::menu.registerEntry(name, menuHandler, this, this);
        gui::menu.setEntryIcon(name, menuicons::THERMOMETER, ImVec4(0.95f, 0.70f, 0.15f, 1.0f)); // own sidebar/VFO icon
        core::modComManager.registerInterface("ism_decoder", name, moduleInterfaceHandler, this);
    }

    ~ISMDecoderModule() {
        core::modComManager.unregisterInterface(name);
        gui::menu.removeEntry(name);
        gui::menu.clearEntryIcon(name);
        if (enabled) { disable(); }
    }

    void postInit() {}

    void enable() {
        if (enabled) { return; }
        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, 0, VFO_BANDWIDTH, VFO_SAMPLERATE, VFO_BANDWIDTH, VFO_BANDWIDTH, true);
        vfo->setSnapInterval(VFO_SNAP);
        sink.setInput(vfo->output);
        sink.start();
        supervisorStop = false;
        supervisorThread = std::thread(&ISMDecoderModule::supervisorLoop, this);
        enabled = true;
    }

    void disable() {
        if (!enabled) { return; }
        enabled = false;
        supervisorStop = true;
        if (supervisorThread.joinable()) { supervisorThread.join(); }
        proc.stop();
        sink.stop();
        sigpath::vfoManager.deleteVFO(vfo);
        vfo = nullptr;
        setStatus(STATE_STOPPED, "Disabled");
        closeLog();
    }

    bool isEnabled() { return enabled; }

private:
    enum State { STATE_STOPPED, STATE_RUNNING, STATE_WAITING, STATE_MISSING };

    static void sinkHandler(dsp::complex_t* data, int count, void* ctx) {
        ISMDecoderModule* _this = (ISMDecoderModule*)ctx;
        // complex_t is two floats: the same layout as cf32
        _this->proc.push(data, (size_t)count * sizeof(dsp::complex_t));
    }

    void setStatus(State s, const std::string& text) {
        std::lock_guard<std::mutex> lck(statusMtx);
        state = s;
        statusText = text;
    }

    // Starts, watches and restarts rtl_433. Runs while the module is enabled; the VFO
    // outlives this thread (created before it starts, deleted after it is joined).
    void supervisorLoop() {
        using clock = std::chrono::steady_clock;
        auto nextStart = clock::now();
        auto nextSearch = clock::now();
        double runFreq = 0, pendingFreq = 0;
        auto pendingSince = clock::now();
        std::string bin;

        while (!supervisorStop) {
            auto now = clock::now();
            double freq = gui::waterfall.getCenterFrequency() + vfo->getOffset();
            currentFreq = freq;

            if (proc.isStarted()) {
                if (!proc.isAlive()) {
                    std::string why = proc.exitDescription();
                    auto tail = proc.stderrTail();
                    proc.stop();
                    flog::warn("ISM decoder '{}': rtl_433 {}, restarting", name, why);
                    setStatus(STATE_WAITING, "rtl_433 " + why + (tail.empty() ? "" : ": " + tail.back()) + " - restarting");
                    nextStart = now + RESTART_DELAY;
                }
                else if (restartRequest.exchange(false)) {
                    proc.stop();
                    nextStart = now;
                }
                else if (fabs(freq - runFreq) > RESTART_FREQ_DELTA) {
                    // wait until the VFO stops moving, then restart with the new frequency
                    if (fabs(freq - pendingFreq) > 1.0) {
                        pendingFreq = freq;
                        pendingSince = now;
                    }
                    else if (now - pendingSince >= FREQ_SETTLE_TIME) {
                        proc.stop();
                        nextStart = now;
                    }
                }
            }

            if (!proc.isStarted() && now >= nextStart) {
                if (bin.empty() && now >= nextSearch) {
                    bin = Rtl433Process::findBinary();
                    nextSearch = now + std::chrono::seconds(5);
                    std::lock_guard<std::mutex> lck(statusMtx);
                    binPath = bin;
                }
                if (bin.empty()) {
                    setStatus(STATE_MISSING, "rtl_433 not found (install: brew install rtl_433)");
                }
                else {
                    std::string prot;
                    {
                        std::lock_guard<std::mutex> lck(statusMtx);
                        prot = protocols;
                    }
                    auto args = Rtl433Process::makeArgs(bin, freq, VFO_SAMPLERATE, prot);
                    restartRequest = false;
                    if (proc.start(args, [this](const std::string& line) { onLine(line); })) {
                        runFreq = pendingFreq = freq;
                        setStatus(STATE_RUNNING, "rtl_433 running (pid " + std::to_string(proc.getPid()) + ")");
                        flog::info("ISM decoder '{}': started rtl_433 at {} Hz", name, (int64_t)freq);
                    }
                    else {
                        setStatus(STATE_WAITING, proc.lastError());
                        bin.clear(); // search again, it may have been moved
                        nextSearch = now;
                        nextStart = now + RESTART_DELAY;
                    }
                }
            }

            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }

    // Reader thread of rtl_433: one JSON line per decoded message
    void onLine(const std::string& line) {
        if (logJson) {
            std::lock_guard<std::mutex> lck(logMtx);
            if (!logFile.is_open()) { logFile.open(logPath, std::ios::app); }
            if (logFile.is_open()) {
                logFile << line << '\n';
                logFile.flush();
            }
        }
        if (table.addLine(line)) { probeAddMessage(line); }
    }

    // Decoder probe (decoder_probe.h): decoded messages and distinct devices since the last reset
    void probeAddMessage(const std::string& line) {
        std::string model, key;
        try {
            nlohmann::json j = nlohmann::json::parse(line);
            model = DeviceTable::valueToString(j["model"]);
            key = model + "\x1f" + (j.contains("id") ? DeviceTable::valueToString(j["id"]) : "") + "\x1f" +
                  (j.contains("channel") ? DeviceTable::valueToString(j["channel"]) : "");
        }
        catch (...) { return; }
        std::lock_guard<std::mutex> lck(probeMtx);
        probeMessages++;
        probeLastModel = model;
        if (probeDevices.size() < MAX_DEVICES) { probeDevices.insert(key); }
    }

    static void moduleInterfaceHandler(int code, void* in, void* out, void* ctx) {
        ISMDecoderModule* _this = (ISMDecoderModule*)ctx;
        if (code == DECODER_PROBE_CMD_GET_INFO && out) {
            DecoderProbeInfo* info = (DecoderProbeInfo*)out;
            info->version = DECODER_PROBE_VERSION;
            info->system = "ISM sensors (rtl_433)";
            info->modulations = "OOK,FSK";
            info->symbolRate = 0;
            info->bandwidth = VFO_BANDWIDTH;
            info->bands = "315, 433.92, 868.3, 915 MHz";
            // Sensors send every ~30-60 s, so a short probe misses many of them. 15 s is a
            // compromise between probe time and hit rate (rtl_433 also restarts after a retune).
            info->settleMs = 15000;
            info->modes = "";
        }
        else if (code == DECODER_PROBE_CMD_GET_STATUS && out) {
            DecoderProbeStatus* ps = (DecoderProbeStatus*)out;
            uint32_t msgs;
            size_t devs;
            std::string model;
            {
                std::lock_guard<std::mutex> lck(_this->probeMtx);
                msgs = _this->probeMessages;
                devs = _this->probeDevices.size();
                model = _this->probeLastModel;
            }
            ps->version = DECODER_PROBE_VERSION;
            ps->synced = msgs > 0;
            ps->confidence = std::min(1.0f, msgs / 2.0f);
            ps->framesOk = msgs;
            ps->framesBad = 0; // rtl_433 only reports messages that passed its checks
            ps->mode[0] = 0;
            if (msgs == 0) { ps->detail[0] = 0; }
            else if (devs > 1) { snprintf(ps->detail, sizeof(ps->detail), "%s, %d devices", model.c_str(), (int)devs); }
            else { snprintf(ps->detail, sizeof(ps->detail), "%s", model.c_str()); }
        }
        else if (code == DECODER_PROBE_CMD_RESET_STATUS) {
            std::lock_guard<std::mutex> lck(_this->probeMtx);
            _this->probeMessages = 0;
            _this->probeLastModel.clear();
            _this->probeDevices.clear();
        }
        // DECODER_PROBE_CMD_SET_MODE: no modes, ignored
    }

    void closeLog() {
        std::lock_guard<std::mutex> lck(logMtx);
        if (logFile.is_open()) { logFile.close(); }
    }

    static void menuHandler(void* ctx) {
        ISMDecoderModule* _this = (ISMDecoderModule*)ctx;
        float menuWidth = ImGui::GetContentRegionAvail().x;

        if (!_this->enabled) { style::beginDisabled(); }

        // Status
        State st;
        std::string text, bin;
        {
            std::lock_guard<std::mutex> lck(_this->statusMtx);
            st = _this->state;
            text = _this->statusText;
            bin = _this->binPath;
        }
        ImVec4 col = ImVec4(0.6f, 0.6f, 0.6f, 1.0f);
        if (st == STATE_RUNNING) { col = ImVec4(0.2f, 0.9f, 0.2f, 1.0f); }
        else if (st == STATE_WAITING) { col = ImVec4(0.95f, 0.75f, 0.2f, 1.0f); }
        else if (st == STATE_MISSING) { col = ImVec4(0.95f, 0.2f, 0.2f, 1.0f); }
        ImGui::PushStyleColor(ImGuiCol_Text, col);
        ImGui::TextWrapped("%s", text.c_str());
        ImGui::PopStyleColor();
        if (!bin.empty()) { ImGui::TextDisabled("%s", bin.c_str()); }
        if (_this->enabled) {
            ImGui::Text("%.3f MHz, %d kS/s cf32", _this->currentFreq / 1e6, VFO_SAMPLERATE / 1000);
        }
        double droppedSec = (double)_this->proc.droppedBytes / 8.0 / VFO_SAMPLERATE;
        ImGui::Text("Messages: %llu", (unsigned long long)_this->table.messages);
        if (droppedSec > 0.0) {
            ImGui::SameLine();
            ImGui::TextDisabled("(dropped %.1f s of IQ)", droppedSec);
        }

        // Quick tuning
        const struct { const char* label; double freq; } presets[] = {
            { "315", 315.0e6 }, { "433.92", 433.92e6 }, { "868.3", 868.3e6 }, { "915", 915.0e6 }
        };
        float bw = (menuWidth - 3 * ImGui::GetStyle().ItemSpacing.x) / 4.0f;
        for (int i = 0; i < 4; i++) {
            if (i) { ImGui::SameLine(); }
            if (ImGui::Button(CONCAT(presets[i].label, std::string("##_ism_tune_") + _this->name), ImVec2(bw, 0)) && _this->enabled) {
                tuner::tune(tuner::TUNER_MODE_NORMAL, _this->name, presets[i].freq);
            }
        }

        // Protocol filter
        ImGui::LeftLabel("Protocols");
        ImGui::SetNextItemWidth(menuWidth - ImGui::GetCursorPosX());
        {
            std::lock_guard<std::mutex> lck(_this->statusMtx);
            ImGui::InputTextWithHint(CONCAT("##_ism_prot_", _this->name), "all (e.g. 19,30 or -78)", _this->protocols, sizeof(_this->protocols));
        }
        bool protChanged = ImGui::IsItemDeactivatedAfterEdit();
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip("rtl_433 -R protocol numbers, comma separated.\nNegative numbers disable a protocol. Empty = default set.\nThe protocol number of a device is shown in its tooltip."); }
        if (protChanged) {
            std::string prot;
            {
                std::lock_guard<std::mutex> lck(_this->statusMtx);
                prot = _this->protocols;
            }
            config.acquire();
            config.conf[_this->name]["protocols"] = prot;
            config.release(true);
            _this->restartRequest = true;
        }

        bool logJson = _this->logJson;
        if (ImGui::Checkbox(CONCAT("Log JSON##_ism_log_", _this->name), &logJson)) {
            _this->logJson = logJson;
            if (!logJson) { _this->closeLog(); }
            config.acquire();
            config.conf[_this->name]["logJson"] = logJson;
            config.release(true);
        }
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Append decoded messages to\n%s", _this->logPath.c_str()); }
        ImGui::SameLine();
        if (ImGui::Button(CONCAT("Clear##_ism_clear_", _this->name))) { _this->table.clear(); }

        // Devices
        auto devices = _this->table.snapshot();
        auto now = DeviceTable::clock::now();
        ImGuiTableFlags flags = ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_NoSavedSettings;
        if (devices.empty()) {
            ImGui::TextDisabled("No devices decoded yet");
        }
        else if (ImGui::BeginTable(CONCAT("##_ism_devices_", _this->name), 5, flags)) {
            ImGui::TableSetupColumn("Device");
            ImGui::TableSetupColumn("Values", ImGuiTableColumnFlags_WidthStretch);
            ImGui::TableSetupColumn("dB");
            ImGui::TableSetupColumn("#");
            ImGui::TableSetupColumn("Age");
            ImGui::TableHeadersRow();
            for (const auto& d : devices) {
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0);
                ImGui::BeginGroup();
                ImGui::TextUnformatted(d.model.c_str());
                std::string sub;
                if (!d.id.empty()) { sub += "id " + d.id; }
                if (!d.channel.empty()) { sub += (sub.empty() ? "ch " : " ch ") + d.channel; }
                if (!sub.empty()) { ImGui::TextDisabled("%s", sub.c_str()); }
                ImGui::EndGroup();
                // tooltip with the raw message
                if (ImGui::IsItemHovered()) {
                    ImGui::BeginTooltip();
                    if (d.protocol >= 0) { ImGui::Text("Protocol %d", d.protocol); }
                    if (!std::isnan(d.freqMHz)) { ImGui::Text("%.3f MHz", d.freqMHz); }
                    if (!std::isnan(d.rssi)) { ImGui::Text("RSSI %.1f dB, SNR %.1f dB", d.rssi, d.snr); }
                    ImGui::PushTextWrapPos(ImGui::GetFontSize() * 30.0f);
                    ImGui::TextUnformatted(d.raw.c_str());
                    ImGui::PopTextWrapPos();
                    ImGui::EndTooltip();
                }
                ImGui::TableSetColumnIndex(1);
                ImGui::TextWrapped("%s", d.values.c_str());
                ImGui::TableSetColumnIndex(2);
                if (!std::isnan(d.rssi)) { ImGui::Text("%.0f", d.rssi); }
                if (!std::isnan(d.snr)) { ImGui::TextDisabled("%.0f", d.snr); }
                ImGui::TableSetColumnIndex(3);
                ImGui::Text("%llu", (unsigned long long)d.count);
                ImGui::TableSetColumnIndex(4);
                ImGui::TextUnformatted(DeviceTable::formatAge(now - d.lastSeen).c_str());
            }
            ImGui::EndTable();
        }

        if (!_this->enabled) { style::endDisabled(); }
    }

    std::string name;
    bool enabled = false;
    VFOManager::VFO* vfo = nullptr;
    dsp::sink::Handler<dsp::complex_t> sink;
    Rtl433Process proc;
    DeviceTable table;

    std::thread supervisorThread;
    std::atomic<bool> supervisorStop{ false };
    std::atomic<bool> restartRequest{ false };
    std::atomic<double> currentFreq{ 0.0 };

    std::mutex statusMtx; // guards state, statusText, binPath, protocols
    State state = STATE_STOPPED;
    std::string statusText = "Disabled";
    std::string binPath;
    char protocols[256] = "";

    std::atomic<bool> logJson{ false };

    std::mutex probeMtx; // guards the probe* fields
    uint32_t probeMessages = 0;
    std::string probeLastModel;
    std::set<std::string> probeDevices;
    std::string logPath;
    std::mutex logMtx;
    std::ofstream logFile;
};

MOD_EXPORT void _INIT_() {
    json def = json({});
    config.setPath((std::string)core::args["root"] + "/ism_decoder_config.json");
    config.load(def);
    config.enableAutoSave();
}

MOD_EXPORT ModuleManager::Instance* _CREATE_INSTANCE_(std::string name) {
    return new ISMDecoderModule(name);
}

MOD_EXPORT void _DELETE_INSTANCE_(void* instance) {
    delete (ISMDecoderModule*)instance;
}

MOD_EXPORT void _END_() {
    config.disableAutoSave();
    config.save();
}
