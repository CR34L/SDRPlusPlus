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
#include <utils/net.h>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <ctime>
#include <deque>
#include <mutex>
#include <set>
#include <thread>
#include <decoder_probe.h>
#include "adsb_dsp.h"

#define CONCAT(a, b) ((std::string(a) + b).c_str())

SDRPP_MOD_INFO{
    /* Name:            */ "adsb_decoder",
    /* Description:     */ "ADS-B / Mode S 1090 MHz decoder",
    /* Author:          */ "CR34L",
    /* Version:         */ 0, 1, 0,
    /* Max instances    */ -1
};

ConfigManager config;

#define ADSB_BANDWIDTH      2000000.0
#define ADSB_MIN_RATE       2000000.0
#define ADSB_MAX_RATE       10000000.0
#define ADSB_AIRCRAFT_TTL   300.0   // s without messages before an aircraft is dropped
#define ADSB_SBS_PORT       30003

class ADSBDecoderModule : public ModuleManager::Instance {
public:
    ADSBDecoderModule(std::string name) {
        this->name = name;

        config.acquire();
        if (!config.conf.contains(name)) { config.conf[name] = json::object(); }
        json& c = config.conf[name];
        if (c.contains("refEnabled")) { refEnabled = c["refEnabled"]; }
        if (c.contains("refLat")) { refLat = c["refLat"]; }
        if (c.contains("refLon")) { refLon = c["refLon"]; }
        if (c.contains("sbsEnabled")) { sbsEnabled = c["sbsEnabled"]; }
        if (c.contains("sbsPort")) { sbsPort = c["sbsPort"]; }
        config.release(true);

        rx.setReference(refEnabled, refLat, refLon);
        rx.onMessage = [this](const adsb::Message& m, const adsb::Aircraft& ac) { messageHandler(m, ac); };

        createVFO();

        gui::menu.registerEntry(name, menuHandler, this, this);
        gui::menu.setEntryIcon(name, menuicons::PLANE, ImVec4(0.35f, 0.70f, 1.0f, 1.0f));
        core::modComManager.registerInterface("adsb_decoder", name, moduleInterfaceHandler, this);

        if (sbsEnabled) { startSbs(); }
    }

    ~ADSBDecoderModule() {
        core::modComManager.unregisterInterface(name);
        gui::menu.removeEntry(name);
        gui::menu.clearEntryIcon(name);
        stopSbs();
        if (enabled) {
            sink.stop();
            sigpath::vfoManager.deleteVFO(vfo);
        }
    }

    void postInit() {}

    void enable() {
        if (enabled) { return; }
        createVFO();
        enabled = true;
    }

    void disable() {
        if (!enabled) { return; }
        sink.stop();
        sigpath::vfoManager.deleteVFO(vfo);
        vfo = NULL;
        enabled = false;
    }

    bool isEnabled() { return enabled; }

private:
    // VFO output rate: the source rate (all of it is needed for 0.5 us chips), integer-decimated above 10 MS/s
    static double pickRate(double srcRate) {
        if (srcRate <= 0) { return 2.4e6; }
        if (srcRate <= ADSB_MAX_RATE) { return srcRate; }
        return srcRate / std::ceil(srcRate / 8e6);
    }
    static double pickBandwidth(double rate) {
        // below ~2.6 MS/s a 2 MHz filter only costs CPU and rounds the pulses: take the whole band
        return rate < 2.6e6 ? rate : ADSB_BANDWIDTH;
    }

    void createVFO() {
        srcRate = sigpath::iqFrontEnd.getEffectiveSamplerate();
        vfoRate = pickRate(srcRate);
        double bw = pickBandwidth(vfoRate);
        pendingRate = vfoRate;
        double off = 0;
        if (gui::waterfall.getBandwidth() > 0) { off = std::clamp<double>(0, -gui::waterfall.getBandwidth() / 2.0, gui::waterfall.getBandwidth() / 2.0); }
        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, off, bw, vfoRate, bw, bw, true);
        sink.init(vfo->output, sinkHandler, this);
        sink.start();
    }

    // GUI thread: follow source sample rate changes
    void checkRate() {
        if (!enabled || !vfo) { return; }
        double sr = sigpath::iqFrontEnd.getEffectiveSamplerate();
        if (sr <= 0 || sr == srcRate) { return; }
        srcRate = sr;
        double r = pickRate(sr);
        if (r == vfoRate) { return; }
        vfoRate = r;
        double bw = pickBandwidth(r);
        vfo->setBandwidthLimits(bw, bw, true);
        vfo->setSampleRate(r, bw);
        pendingRate = r;
    }

    static void sinkHandler(dsp::complex_t* data, int count, void* ctx) {
        ADSBDecoderModule* _this = (ADSBDecoderModule*)ctx;
        std::lock_guard<std::mutex> lck(_this->rxMtx);
        double pr = _this->pendingRate.exchange(0);
        if (pr > 0 && pr != _this->rx.sampleRate()) { _this->rx.setSampleRate(pr); }
        _this->rx.process((const std::complex<float>*)data, count);
        _this->framesOk = _this->rx.framesOk;
        _this->framesBad = _this->rx.framesBad;
        // drop aircraft that went silent (once per ~second of signal)
        double now = _this->rx.time();
        if (now - _this->lastPurge > 1.0) {
            _this->lastPurge = now;
            for (auto it = _this->rx.aircraft.begin(); it != _this->rx.aircraft.end();) {
                if (now - it->second.lastSeen > ADSB_AIRCRAFT_TTL) { it = _this->rx.aircraft.erase(it); }
                else { it++; }
            }
        }
    }

    // DSP thread, rxMtx held
    void messageHandler(const adsb::Message& m, const adsb::Aircraft& ac) {
        probeOk++;
        {
            std::lock_guard<std::mutex> lck(probeMtx);
            probeAircraft.insert(m.icao);
        }
        if (sbsEnabled) { sbsMessage(m, ac); }
    }

    // ------------------------------------------------------------ SBS / BaseStation output
    void sbsMessage(const adsb::Message& m, const adsb::Aircraft& ac) {
        int type = 0;
        if (m.df == 17 || m.df == 18) {
            if (m.tc >= 1 && m.tc <= 4) { type = 1; }
            else if (m.tc >= 5 && m.tc <= 8) { type = 2; }
            else if ((m.tc >= 9 && m.tc <= 18) || (m.tc >= 20 && m.tc <= 22)) { type = 3; }
            else if (m.tc == 19) { type = 4; }
        }
        else if (m.df == 4 || m.df == 20) { type = 5; }
        else if (m.df == 5 || m.df == 21) { type = 6; }
        else if (m.df == 11) { type = 8; }
        if (!type) { return; }

        auto now = std::chrono::system_clock::now();
        time_t t = std::chrono::system_clock::to_time_t(now);
        int ms = (int)(std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count() % 1000);
        tm ltm;
        localtime_r(&t, &ltm);
        char ds[16], ts[24];
        strftime(ds, sizeof(ds), "%Y/%m/%d", &ltm);
        snprintf(ts, sizeof(ts), "%02d:%02d:%02d.%03d", ltm.tm_hour, ltm.tm_min, ltm.tm_sec, ms);

        std::string cs, alt, gs, trk, lat, lon, vr, sq, gnd;
        char b[32];
        if (type == 1) { cs = m.callsign; }
        if ((type == 3 || type == 5) && m.hasAlt) { alt = std::to_string(m.altitude); }
        if (type == 2 || type == 4) {
            if (m.hasVel) { snprintf(b, sizeof(b), "%.0f", m.gs); gs = b; }
            if (m.hasTrack) { snprintf(b, sizeof(b), "%.0f", m.track); trk = b; }
        }
        if (type == 4 && m.hasVr) { vr = std::to_string(m.vr); }
        if ((type == 2 || type == 3) && ac.hasPos && ac.posTime == ac.lastSeen) {
            snprintf(b, sizeof(b), "%.5f", ac.lat); lat = b;
            snprintf(b, sizeof(b), "%.5f", ac.lon); lon = b;
        }
        if (type == 6 && m.hasSquawk) { snprintf(b, sizeof(b), "%04d", m.squawk); sq = b; }
        if (type == 2 || type == 3 || type == 5 || type == 6) { gnd = m.onGround ? "-1" : "0"; }

        std::string line = "MSG," + std::to_string(type) + ",1,1," + adsb::icaoHex(m.icao) + ",1," + ds + "," + ts + "," + ds + "," + ts + ","
                         + cs + "," + alt + "," + gs + "," + trk + "," + lat + "," + lon + "," + vr + "," + sq + ",,,," + gnd + "\r\n";
        {
            std::lock_guard<std::mutex> lck(sbsMtx);
            if (sbsQueue.size() < 5000) { sbsQueue.push_back(std::move(line)); }
        }
        sbsCv.notify_one();
    }

    void startSbs() {
        stopSbs();
        try {
            sbsListener = net::listen("0.0.0.0", sbsPort);
        }
        catch (const std::exception& e) {
            flog::error("ADS-B: cannot listen on TCP {}: {}", sbsPort, e.what());
            sbsError = std::string("Cannot listen on port ") + std::to_string(sbsPort);
            sbsListener = NULL;
            return;
        }
        sbsError.clear();
        sbsRunning = true;
        sbsThread = std::thread(&ADSBDecoderModule::sbsWorker, this);
    }

    void stopSbs() {
        if (sbsThread.joinable()) {
            sbsRunning = false;
            sbsCv.notify_all();
            sbsThread.join();
        }
        if (sbsListener) { sbsListener->stop(); sbsListener = NULL; }
        std::lock_guard<std::mutex> lck(sbsMtx);
        for (auto& c : sbsClients) { c->close(); }
        sbsClients.clear();
        sbsQueue.clear();
        sbsClientCount = 0;
    }

    void sbsWorker() {
        while (sbsRunning) {
            // new clients (short timeout so queued lines go out quickly)
            auto c = sbsListener->accept(NULL, 50);
            std::unique_lock<std::mutex> lck(sbsMtx);
            if (c) { sbsClients.push_back(c); }
            if (sbsQueue.empty()) { sbsCv.wait_for(lck, std::chrono::milliseconds(50)); }
            std::deque<std::string> lines;
            lines.swap(sbsQueue);
            for (auto it = sbsClients.begin(); it != sbsClients.end();) {
                for (auto& l : lines) { if ((*it)->isOpen()) { (*it)->sendstr(l); } }
                if (!(*it)->isOpen()) { it = sbsClients.erase(it); }
                else { it++; }
            }
            sbsClientCount = (int)sbsClients.size();
        }
    }

    // ------------------------------------------------------------ probe interface
    static void moduleInterfaceHandler(int code, void* in, void* out, void* ctx) {
        ADSBDecoderModule* _this = (ADSBDecoderModule*)ctx;
        if (code == DECODER_PROBE_CMD_GET_INFO && out) {
            DecoderProbeInfo* info = (DecoderProbeInfo*)out;
            info->version = DECODER_PROBE_VERSION;
            info->system = "ADS-B / Mode S";
            info->modulations = "PPM,OOK/ASK";
            info->symbolRate = 1000000;
            info->bandwidth = ADSB_BANDWIDTH;
            info->bands = "1090 MHz";
            info->settleMs = 5000;
            info->modes = "";
        }
        else if (code == DECODER_PROBE_CMD_GET_STATUS && out) {
            DecoderProbeStatus* ps = (DecoderProbeStatus*)out;
            const uint32_t ok = _this->probeOk, bad = _this->probeBadBase <= (uint32_t)_this->framesBad ? (uint32_t)_this->framesBad - _this->probeBadBase : 0;
            size_t n;
            {
                std::lock_guard<std::mutex> lck(_this->probeMtx);
                n = _this->probeAircraft.size();
            }
            ps->version = DECODER_PROBE_VERSION;
            ps->synced = ok > 0;
            // CRC-24 checked frames: one is near certain, two are certain
            ps->confidence = ok >= 2 ? 1.0f : ok == 1 ? 0.8f : (bad > 0 ? 0.1f : 0.0f);
            ps->framesOk = ok;
            ps->framesBad = bad;
            ps->mode[0] = 0;
            if (n > 0) { snprintf(ps->detail, sizeof(ps->detail), "%d aircraft, %u msgs", (int)n, ok); }
            else { ps->detail[0] = 0; }
        }
        else if (code == DECODER_PROBE_CMD_RESET_STATUS) {
            _this->probeOk = 0;
            _this->probeBadBase = (uint32_t)_this->framesBad;
            std::lock_guard<std::mutex> lck(_this->probeMtx);
            _this->probeAircraft.clear();
        }
    }

    // ------------------------------------------------------------ menu
    static std::string ageString(double d) {
        char buf[32];
        if (d < 60) { snprintf(buf, sizeof(buf), "%.0fs", d); }
        else { snprintf(buf, sizeof(buf), "%dm%02ds", (int)d / 60, (int)d % 60); }
        return buf;
    }

    void saveConfig() {
        config.acquire();
        json& c = config.conf[name];
        c["refEnabled"] = refEnabled;
        c["refLat"] = refLat;
        c["refLon"] = refLon;
        c["sbsEnabled"] = sbsEnabled;
        c["sbsPort"] = sbsPort;
        config.release(true);
    }

    static void menuHandler(void* ctx) {
        ADSBDecoderModule* _this = (ADSBDecoderModule*)ctx;
        float menuWidth = ImGui::GetContentRegionAvail().x;
        _this->checkRate();

        if (!_this->enabled) { style::beginDisabled(); }

        if (ImGui::Button(CONCAT("Tune 1090 MHz##adsb_tune_", _this->name), ImVec2(menuWidth, 0)) && _this->enabled) {
            tuner::tune(tuner::TUNER_MODE_NORMAL, _this->name, 1090e6);
        }

        double sr = _this->srcRate;
        if (sr > 0 && sr < ADSB_MIN_RATE) {
            ImGui::TextColored(ImVec4(1.0f, 0.35f, 0.25f, 1.0f), "Sample rate %.2f MS/s is too low!", sr / 1e6);
            ImGui::TextColored(ImVec4(1.0f, 0.35f, 0.25f, 1.0f), "ADS-B needs >= 2 MS/s (2.4 recommended).");
        }
        else {
            ImGui::Text("Sample rate: %.2f MS/s", _this->vfoRate / 1e6);
        }

        // message rate, updated once a second
        auto now = std::chrono::steady_clock::now();
        uint64_t ok = _this->framesOk;
        double dt = std::chrono::duration<double>(now - _this->rateTime).count();
        if (dt >= 1.0) {
            _this->msgRate = (ok >= _this->rateLast) ? (ok - _this->rateLast) / dt : 0;
            _this->rateLast = ok;
            _this->rateTime = now;
        }
        ImGui::Text("Messages: %llu (%.1f/s)  CRC errors: %llu", (unsigned long long)ok, _this->msgRate, (unsigned long long)(uint64_t)_this->framesBad);

        if (ImGui::Button(CONCAT("Clear##adsb_clear_", _this->name), ImVec2(menuWidth, 0))) {
            std::lock_guard<std::mutex> lck(_this->rxMtx);
            _this->rx.clear();
            _this->framesOk = 0;
            _this->framesBad = 0;
            _this->rateLast = 0;
            _this->probeBadBase = 0;
        }

        // reference position for local CPR decoding
        if (ImGui::Checkbox(CONCAT("Reference position##adsb_ref_", _this->name), &_this->refEnabled)) {
            std::lock_guard<std::mutex> lck(_this->rxMtx);
            _this->rx.setReference(_this->refEnabled, _this->refLat, _this->refLon);
            _this->saveConfig();
        }
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Receiver location: decodes single position messages locally (within 180 NM)\nand surface positions; without it positions need an even/odd pair."); }
        if (_this->refEnabled) {
            float w = (menuWidth - ImGui::GetStyle().ItemSpacing.x) / 2.0f;
            ImGui::SetNextItemWidth(w);
            bool ch = ImGui::InputDouble(CONCAT("##adsb_reflat_", _this->name), &_this->refLat, 0, 0, "Lat %.4f");
            ImGui::SameLine();
            ImGui::SetNextItemWidth(w);
            ch |= ImGui::InputDouble(CONCAT("##adsb_reflon_", _this->name), &_this->refLon, 0, 0, "Lon %.4f");
            if (ch) {
                _this->refLat = std::clamp<double>(_this->refLat, -90, 90);
                _this->refLon = std::clamp<double>(_this->refLon, -180, 180);
                std::lock_guard<std::mutex> lck(_this->rxMtx);
                _this->rx.setReference(_this->refEnabled, _this->refLat, _this->refLon);
                _this->saveConfig();
            }
        }

        // SBS / BaseStation output
        if (ImGui::Checkbox(CONCAT("SBS output (TCP)##adsb_sbs_", _this->name), &_this->sbsEnabled)) {
            if (_this->sbsEnabled) { _this->startSbs(); }
            else { _this->stopSbs(); }
            _this->saveConfig();
        }
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip("BaseStation format (port 30003) for Virtual Radar Server, tar1090, PlanePlotter ..."); }
        ImGui::SameLine();
        ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
        if (_this->sbsEnabled) { style::beginDisabled(); }
        if (ImGui::InputInt(CONCAT("##adsb_sbsport_", _this->name), &_this->sbsPort, 0, 0)) {
            _this->sbsPort = std::clamp<int>(_this->sbsPort, 1, 65535);
            _this->saveConfig();
        }
        if (_this->sbsEnabled) { style::endDisabled(); }
        if (_this->sbsEnabled) {
            if (!_this->sbsError.empty()) { ImGui::TextColored(ImVec4(1.0f, 0.35f, 0.25f, 1.0f), "%s", _this->sbsError.c_str()); }
            else { ImGui::Text("SBS clients: %d", (int)_this->sbsClientCount); }
        }

        // aircraft table (copied under the lock)
        std::vector<adsb::Aircraft> list;
        double rxNow;
        {
            std::lock_guard<std::mutex> lck(_this->rxMtx);
            rxNow = _this->rx.time();
            for (auto& [k, ac] : _this->rx.aircraft) { list.push_back(ac); }
        }
        std::sort(list.begin(), list.end(), [](const adsb::Aircraft& a, const adsb::Aircraft& b) { return a.lastSeen > b.lastSeen; });

        ImGui::Text("Aircraft (%d)", (int)list.size());
        ImGuiTableFlags flags = ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_Resizable | ImGuiTableFlags_ScrollY | ImGuiTableFlags_ScrollX | ImGuiTableFlags_SizingFixedFit;
        if (ImGui::BeginTable(CONCAT("##adsb_aircraft_", _this->name), 10, flags, ImVec2(0, 300))) {
            ImGui::TableSetupScrollFreeze(1, 1);
            ImGui::TableSetupColumn("ICAO");
            ImGui::TableSetupColumn("Callsign");
            ImGui::TableSetupColumn("Alt ft");
            ImGui::TableSetupColumn("Spd kt");
            ImGui::TableSetupColumn("Trk");
            ImGui::TableSetupColumn("Lat");
            ImGui::TableSetupColumn("Lon");
            ImGui::TableSetupColumn("Squawk");
            ImGui::TableSetupColumn("Msgs");
            ImGui::TableSetupColumn("Seen");
            ImGui::TableHeadersRow();
            for (auto& ac : list) {
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0);
                ImGui::TextUnformatted(adsb::icaoHex(ac.icao).c_str());
                ImGui::TableSetColumnIndex(1);
                ImGui::TextUnformatted(ac.callsign.c_str());
                ImGui::TableSetColumnIndex(2);
                if (ac.onGround) { ImGui::TextUnformatted("ground"); }
                else if (ac.hasAlt) { ImGui::Text("%d", ac.altitude); }
                ImGui::TableSetColumnIndex(3);
                if (ac.hasVel) { ImGui::Text("%.0f", ac.gs); }
                ImGui::TableSetColumnIndex(4);
                if (ac.hasVel) { ImGui::Text("%.0f", ac.track); }
                ImGui::TableSetColumnIndex(5);
                if (ac.hasPos) { ImGui::Text("%.4f", ac.lat); }
                ImGui::TableSetColumnIndex(6);
                if (ac.hasPos) { ImGui::Text("%.4f", ac.lon); }
                ImGui::TableSetColumnIndex(7);
                if (ac.hasSquawk) {
                    bool emerg = ac.squawk == 7500 || ac.squawk == 7600 || ac.squawk == 7700;
                    if (emerg) { ImGui::TextColored(ImVec4(1.0f, 0.3f, 0.3f, 1.0f), "%04d", ac.squawk); }
                    else { ImGui::Text("%04d", ac.squawk); }
                }
                ImGui::TableSetColumnIndex(8);
                ImGui::Text("%d", ac.msgs);
                ImGui::TableSetColumnIndex(9);
                ImGui::TextUnformatted(ageString(std::max(0.0, rxNow - ac.lastSeen)).c_str());
                if (ac.hasVr && ImGui::IsItemHovered()) { ImGui::SetTooltip("Vertical rate %d ft/min", ac.vr); }
            }
            ImGui::EndTable();
        }

        if (!_this->enabled) { style::endDisabled(); }
    }

    std::string name;
    bool enabled = true;

    VFOManager::VFO* vfo = NULL;
    dsp::sink::Handler<dsp::complex_t> sink;
    double srcRate = 0, vfoRate = 0;
    std::atomic<double> pendingRate{ 0 };

    std::mutex rxMtx; // guards rx (DSP thread vs GUI)
    adsb::Receiver rx;
    double lastPurge = 0;
    std::atomic<uint64_t> framesOk{ 0 };
    std::atomic<uint64_t> framesBad{ 0 };

    // message rate (GUI thread)
    std::chrono::steady_clock::time_point rateTime = std::chrono::steady_clock::now();
    uint64_t rateLast = 0;
    double msgRate = 0;

    // reference position
    bool refEnabled = false;
    double refLat = 0, refLon = 0;

    // SBS output
    bool sbsEnabled = false;
    int sbsPort = ADSB_SBS_PORT;
    std::string sbsError;
    std::shared_ptr<net::Listener> sbsListener;
    std::thread sbsThread;
    std::atomic<bool> sbsRunning{ false };
    std::mutex sbsMtx;
    std::condition_variable sbsCv;
    std::deque<std::string> sbsQueue;
    std::vector<std::shared_ptr<net::Socket>> sbsClients;
    std::atomic<int> sbsClientCount{ 0 };

    // Decoder probe state since the last DECODER_PROBE_CMD_RESET_STATUS
    std::atomic<uint32_t> probeOk{ 0 };
    std::atomic<uint32_t> probeBadBase{ 0 };
    std::mutex probeMtx;
    std::set<uint32_t> probeAircraft;
};

MOD_EXPORT void _INIT_() {
    json def = json({});
    config.setPath(core::args["root"].s() + "/adsb_decoder_config.json");
    config.load(def);
    config.enableAutoSave();
}

MOD_EXPORT ModuleManager::Instance* _CREATE_INSTANCE_(std::string name) {
    return new ADSBDecoderModule(name);
}

MOD_EXPORT void _DELETE_INSTANCE_(void* instance) {
    delete (ADSBDecoderModule*)instance;
}

MOD_EXPORT void _END_() {
    config.disableAutoSave();
    config.save();
}
