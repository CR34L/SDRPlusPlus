#define GImGui (ImGui::GetCurrentContext())

#include <imgui.h>
#include <chrono>
#include <config.h>
#include <core.h>
#include <gui/style.h>
#include <gui/gui.h>
#include <signal_path/signal_path.h>
#include <module.h>
// #include <unistd.h>
#include <fstream>

#include <dsp/demod/psk.h>
#include <dsp/buffer/packer.h>
#include <dsp/routing/splitter.h>
#include <dsp/stream.h>
#include <dsp/convert/mono_to_stereo.h>

#include <gui/widgets/constellation_diagram.h>
#include <gui/widgets/file_select.h>
#include <gui/widgets/volume_meter.h>

#include <utils/flog.h>
#include <utils/net.h>
#include <decoder_probe.h>

#include "dsp/bit_unpacker.h"
#include "dsp/dqpsk_sym_extr.h"
#include "dsp/pi4dqpsk.h"
#include "dsp/osmotetra_dec.h"
#include "gui_widgets.h"


#define CONCAT(a, b)    ((std::string(a) + b).c_str())

#define VFO_SAMPLERATE 36000
#define VFO_BANDWIDTH 30000
#define CLOCK_RECOVERY_BW 0.00628f
#define CLOCK_RECOVERY_DAMPN_F 0.707f
#define CLOCK_RECOVERY_REL_LIM 0.02f
#define RRC_TAP_COUNT 65
#define RRC_ALPHA 0.35f
#define AGC_RATE 0.02f
#define COSTAS_LOOP_BANDWIDTH 0.01f
#define FLL_LOOP_BANDWIDTH 0.006f

SDRPP_MOD_INFO {
    /* Name:            */ "tetra_demodulator",
    /* Description:     */ "Tetra demodulator for SDR++(output can be fed to tetra-rx from osmo-tetra)",
    /* Author:          */ "cropinghigh",
    /* Version:         */ 0, 2, 0,
    /* Max instances    */ -1
};

ConfigManager config;

class TetraDemodulatorModule : public ModuleManager::Instance {
public:
    TetraDemodulatorModule(std::string name) {
        this->name = name;

        // Load config
        config.acquire();
        if (!config.conf.contains(name) || !config.conf[name].contains("mode")) {
            config.conf[name]["mode"] = decoder_mode;
            config.conf[name]["hostname"] = "localhost";
            config.conf[name]["port"] = 8355;
            config.conf[name]["sending"] = false;
        }
        decoder_mode = config.conf[name]["mode"];
        strcpy(hostname, std::string(config.conf[name]["hostname"]).c_str());
        port = config.conf[name]["port"];
        bool startNow = config.conf[name]["sending"];
        showDetails = config.conf[name].contains("details") ? (bool)config.conf[name]["details"] : true;
        config.conf[name].erase("infoWindow"); // obsolete: the info window is now part of the menu
        config.release(true);

        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, 0, VFO_BANDWIDTH, VFO_SAMPLERATE, VFO_BANDWIDTH, VFO_BANDWIDTH, true);

        //Clock recov coeffs
        float recov_bandwidth = CLOCK_RECOVERY_BW;
        float recov_dampningFactor = CLOCK_RECOVERY_DAMPN_F;
        float recov_denominator = (1.0f + 2.0*recov_dampningFactor*recov_bandwidth + recov_bandwidth*recov_bandwidth);
        float recov_mu = (4.0f * recov_dampningFactor * recov_bandwidth) / recov_denominator;
        float recov_omega = (4.0f * recov_bandwidth * recov_bandwidth) / recov_denominator;

        mainDemodulator.init(vfo->output, 18000, VFO_SAMPLERATE, RRC_TAP_COUNT, RRC_ALPHA, AGC_RATE, COSTAS_LOOP_BANDWIDTH, FLL_LOOP_BANDWIDTH, recov_omega, recov_mu, CLOCK_RECOVERY_REL_LIM);
        constDiagSplitter.init(&mainDemodulator.out);
        constDiagSplitter.bindStream(&constDiagStream);
        constDiagSplitter.bindStream(&demodStream);
        constDiagReshaper.init(&constDiagStream, 1024, 0);
        constDiagSink.init(&constDiagReshaper.out, _constDiagSinkHandler, this);
        symbolExtractor.init(&demodStream);
        bitsUnpacker.init(&symbolExtractor.out);

        demodSink.init(&bitsUnpacker.out, _demodSinkHandler, this);

        osmotetradecoder.init(&bitsUnpacker.out);
        resamp.init(&osmotetradecoder.out, 8000.0, audioSampleRate);
        outconv.init(&resamp.out);

        // Initialize the sink
        srChangeHandler.ctx = this;
        srChangeHandler.handler = sampleRateChangeHandler;
        stream.init(&outconv.out, &srChangeHandler, audioSampleRate);
        sigpath::sinkManager.registerStream(name, &stream);

        mainDemodulator.start();
        constDiagSplitter.start();
        constDiagReshaper.start();
        constDiagSink.start();
        symbolExtractor.start();
        bitsUnpacker.start();
        setMode();
        resamp.start();
        outconv.start();
        stream.start();
        gui::menu.registerEntry(name, menuHandler, this, this);
        gui::menu.setEntryIcon(name, menuicons::TOWER, ImVec4(0.93f, 0.53f, 0.13f, 1.0f)); // own sidebar/VFO icon

        if(startNow) {
            startNetwork();
        }

        core::modComManager.registerInterface("tetra_demodulator", name, moduleInterfaceHandler, this);
    }

    ~TetraDemodulatorModule() {
        core::modComManager.unregisterInterface(name);
        if(isEnabled()) {
            disable();
        }
        gui::menu.removeEntry(name);
        gui::menu.clearEntryIcon(name);
        sigpath::sinkManager.unregisterStream(name);
    }

    void postInit() {}

    void enable() {
        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, 0, VFO_BANDWIDTH, VFO_SAMPLERATE, VFO_BANDWIDTH, VFO_BANDWIDTH, true);
        mainDemodulator.setInput(vfo->output);
        mainDemodulator.start();
        constDiagSplitter.start();
        constDiagReshaper.start();
        constDiagSink.start();
        symbolExtractor.start();
        bitsUnpacker.start();
        setMode();
        resamp.start();
        outconv.start();
        stream.start();

        enabled = true;
    }

    void disable() {
        mainDemodulator.stop();
        constDiagSplitter.stop();
        constDiagReshaper.stop();
        constDiagSink.stop();
        symbolExtractor.stop();
        bitsUnpacker.stop();
        osmotetradecoder.stop();
        demodSink.stop();
        resamp.stop();
        outconv.stop();
        stream.stop();
        sigpath::vfoManager.deleteVFO(vfo);
        enabled = false;
    }

    bool isEnabled() {
        return enabled;
    }

private:

    void startNetwork() {
        stopNetwork();
        try {
            conn = net::openudp(hostname, port);
        } catch (std::runtime_error& e) {
            flog::error("Network error: %s\n", e.what());
        }
    }

    void stopNetwork() {
        if (conn) { conn->close(); }
    }

    void setMode() {
        if(decoder_mode == 0) {
            //osmo-tetra
            demodSink.stop();
            osmotetradecoder.start();
        } else {
            //network syms
            osmotetradecoder.stop();
            demodSink.start();
        }
        config.acquire();
        config.conf[name]["mode"] = decoder_mode;
        config.release(true);
    }

    static void menuHandler(void* ctx) {
        TetraDemodulatorModule* _this = (TetraDemodulatorModule*)ctx;
        float menuWidth = ImGui::GetContentRegionAvail().x;

        if(!_this->enabled) {
            style::beginDisabled();
        }

        ImGui::Text("Signal constellation: ");
        ImGui::SetNextItemWidth(menuWidth);
        _this->constDiag.draw();

        float avg = 1.0f - _this->symbolExtractor.standarderr;
        ImGui::Text("Signal quality: ");
        ImGui::SameLine();
        ImGui::SigQualityMeter(avg, 0.5f, 1.0f);
        ImGui::BoxIndicator(ImGui::GetFontSize()*2, _this->symbolExtractor.sync ? IM_COL32(5, 230, 5, 255) : IM_COL32(230, 5, 5, 255));
        ImGui::SameLine();
        ImGui::Text(" Sync");

        ImGui::BeginGroup();
        ImGui::Columns(2, CONCAT("TetraModeColumns##_", _this->name), false);
        if (ImGui::RadioButton(CONCAT("OSMO-TETRA##_", _this->name), _this->decoder_mode == 0) && _this->decoder_mode != 0) {
            _this->decoder_mode = 0; //osmo-tetra
            _this->setMode();
        }
        ImGui::NextColumn();
        if (ImGui::RadioButton(CONCAT("NETSYMS##_", _this->name), _this->decoder_mode == 1) && _this->decoder_mode != 1) {
            _this->decoder_mode = 1; //network symbol streaming
            _this->setMode();
        }
        ImGui::Columns(1, CONCAT("EndTetraModeColumns##_", _this->name), false);
        ImGui::EndGroup();

        if(_this->decoder_mode == 0) {
            //OSMO-TETRA: plain-words summary, full decoder state below it
            if (!_this->osmotetradecoder.decoderLoaded()) {
                ImGui::TextColored(ImVec4(0.95f, 0.2f, 0.2f, 1.0f), "Decoder library (libtetradec) not found");
            }
            _this->drawSummary();
            ImGui::SetNextItemOpen(_this->showDetails, ImGuiCond_Once);
            bool detailsOpen = ImGui::TreeNodeEx(CONCAT("Details##_tetrademod_details_", _this->name), ImGuiTreeNodeFlags_NoTreePushOnOpen | ImGuiTreeNodeFlags_SpanAvailWidth);
            if (detailsOpen != _this->showDetails) {
                _this->showDetails = detailsOpen;
                config.acquire();
                config.conf[_this->name]["details"] = detailsOpen;
                config.release(true);
            }
            if (detailsOpen) { _this->drawDetails(); }
        } else {
            //NETWORK SYM STREAMING
            ImGui::BoxIndicator(menuWidth, _this->tsfound ? IM_COL32(5, 230, 5, 255) : IM_COL32(230, 5, 5, 255));
            ImGui::SameLine();
            ImGui::Text(" Training sequences");

            bool netActive = (_this->conn && _this->conn->isOpen());
            if(netActive) { style::beginDisabled(); }
            if (ImGui::InputText(CONCAT("UDP ##_tetrademod_host_", _this->name), _this->hostname, 1023)) {
                config.acquire();
                config.conf[_this->name]["hostname"] = _this->hostname;
                config.release(true);
            }
            ImGui::SameLine();
            ImGui::SetNextItemWidth(menuWidth - ImGui::GetCursorPosX());
            if (ImGui::InputInt(CONCAT("##_tetrademod_port_", _this->name), &(_this->port), 0, 0)) {
                config.acquire();
                config.conf[_this->name]["port"] = _this->port;
                config.release(true);
            }
            if(netActive) { style::endDisabled(); }

            if (netActive && ImGui::Button(CONCAT("Net stop##_tetrademod_net_stop_", _this->name), ImVec2(menuWidth, 0))) {
                _this->stopNetwork();
                config.acquire();
                config.conf[_this->name]["sending"] = false;
                config.release(true);
            } else if (!netActive && ImGui::Button(CONCAT("Net start##_tetrademod_net_stop_", _this->name), ImVec2(menuWidth, 0))) {
                _this->startNetwork();
                config.acquire();
                config.conf[_this->name]["sending"] = true;
                config.release(true);
            }

            ImGui::TextUnformatted("Net status:");
            ImGui::SameLine();
            if (netActive) {
                ImGui::TextColored(ImVec4(0.0, 1.0, 0.0, 1.0), "Sending");
            } else {
                ImGui::TextUnformatted("Idle");
            }
        }
        if(!_this->enabled) {
            style::endDisabled();
        }
    }

    // CR34L: the most important facts in plain words
    // fixed height and the last network data held for a few seconds, so the sidebar
    // doesn't jump or flicker when the sync comes and goes
    void drawSummary() {
        const auto now = std::chrono::steady_clock::now();
        if (osmotetradecoder.getRxState() == 2 && osmotetradecoder.getMcc() >= 0) { // mcc < 0: cleared by a probe reset, not decoded again yet
            sumMcc = osmotetradecoder.getMcc();
            sumMnc = osmotetradecoder.getMnc();
            sumCc = osmotetradecoder.getCc();
            sumEnc = osmotetradecoder.getAirEncryption();
            sumDl = osmotetradecoder.getDlFreq();
            sumUl = osmotetradecoder.getUlFreq();
            sumSeen = now;
            sumValid = true;
        }
        // is this carrier carrying a traffic (voice/data) channel right now, or is it
        // the control channel? dl_usage 4 = traffic; a VOICE timeslot (content 4) also
        // means a traffic channel is up. Held briefly so a single frame doesn't flicker.
        if (osmotetradecoder.getRxState() == 2) {
            bool voiceTs = false;
            for (int i = 0; i < 4; i++) { if (osmotetradecoder.getTimeslotContent(i) == 4) { voiceTs = true; } }
            const int dl = osmotetradecoder.getDlUsage();
            if (dl == 4 || voiceTs) { sumTrafficSeen = now; }  // TETRA_DL_US_TRAFFIC
        }
        const double age = std::chrono::duration<double>(now - sumSeen).count();
        const float lh = ImGui::GetTextLineHeightWithSpacing();
        ImGui::BeginChild(CONCAT("##_tetrademod_sum_", name), ImVec2(0, lh * 5.3f), false, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
        ImGui::PushTextWrapPos(0);
        if (!sumValid || age > 10.0) {
            ImGui::TextColored(ImVec4(0.9f, 0.6f, 0.1f, 1.0f), "%s", symbolExtractor.sync ? "Synchronising..." : "No TETRA signal (put the VFO on a carrier)");
        }
        else {
            const int mcc = sumMcc;
            const char* country = mcc == 262 ? "Germany" : mcc == 232 ? "Austria" : mcc == 228 ? "Switzerland" : mcc == 204 ? "Netherlands" :
                                  mcc == 208 ? "France" : mcc == 260 ? "Poland" : mcc == 230 ? "Czechia" : mcc == 238 ? "Denmark" : mcc == 901 ? "International" : "";
            ImGui::Text("MCC %03d %s, MNC %d, CC 0x%02x", mcc, country, sumMnc, sumCc);
            if (sumEnc) { ImGui::TextColored(ImVec4(0.95f, 0.3f, 0.3f, 1.0f), "Encrypted network"); }
            else { ImGui::TextColored(ImVec4(0.3f, 0.95f, 0.3f, 1.0f), "No air encryption"); }
            ImGui::Text("DL %.4f / UL %.4f MHz", sumDl / 1e6, sumUl / 1e6);
            // control vs traffic channel
            const double tAge = std::chrono::duration<double>(now - sumTrafficSeen).count();
            if (tAge < 1.5) { ImGui::TextColored(ImVec4(1.0f, 0.75f, 0.2f, 1.0f), "Traffic channel (voice/data active now)"); }
            else { ImGui::TextColored(ImVec4(0.3f, 0.95f, 0.3f, 1.0f), "Control channel (signalling)"); }
            if (age > 2.0) { ImGui::TextDisabled("(last seen %.0f s ago)", age); }
        }
        ImGui::PopTextWrapPos();
        ImGui::EndChild();
    }
    int sumMcc = 0, sumMnc = 0, sumCc = 0;
    bool sumEnc = false, sumValid = false;
    double sumDl = 0, sumUl = 0;
    std::chrono::steady_clock::time_point sumSeen, sumTrafficSeen;

    // Small coloured status square, safe to use inside table cells
    static void statusBox(ImU32 color) {
        float sz = ImGui::GetTextLineHeight() * 0.7f;
        ImVec2 p = ImGui::GetCursorScreenPos();
        float pad = (ImGui::GetTextLineHeight() - sz) * 0.5f;
        ImGui::GetWindowDrawList()->AddRectFilled(ImVec2(p.x, p.y + pad), ImVec2(p.x + sz, p.y + pad + sz), color, 2.0f);
        ImGui::Dummy(ImVec2(sz, ImGui::GetTextLineHeight()));
    }

    // CR34L: everything the decoder knows that the summary doesn't already show
    void drawDetails() {
        const ImVec4 valCol(0.95f, 0.95f, 0.05f, 1.0f);
        const ImVec4 onCol(0.05f, 0.95f, 0.05f, 1.0f);
        const ImVec4 dimCol = ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled);
        const ImU32 red = IM_COL32(230, 5, 5, 255), yellow = IM_COL32(230, 230, 5, 255), green = IM_COL32(5, 230, 5, 255);
        const ImGuiTableFlags tblFlags = ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_NoSavedSettings;

        const int decSt = osmotetradecoder.getRxState();
        const bool locked = (decSt == 2);
        const bool crcFail = osmotetradecoder.getLastCrcFail();

        // Decoder lock and last CRC
        if (ImGui::BeginTable(CONCAT("##_tetrademod_status_", name), 2, tblFlags)) {
            ImGui::TableNextColumn();
            statusBox(decSt == 0 ? red : (locked ? green : yellow));
            ImGui::SameLine();
            ImGui::TextUnformatted(decSt == 0 ? "Unlocked" : (locked ? "Locked" : "Know next start"));
            ImGui::TableNextColumn();
            statusBox(crcFail ? red : green);
            ImGui::SameLine();
            ImGui::Text("CRC %s", crcFail ? "FAIL" : "PASS");
            ImGui::EndTable();
        }

        if (!locked) { style::beginDisabled(); }

        // TDMA time
        ImGui::Text("Time");
        ImGui::SameLine();
        ImGui::TextColored(valCol, "HF %05d  MF %02d  F %02d", osmotetradecoder.getCurrHyperframe(), osmotetradecoder.getCurrMultiframe(), osmotetradecoder.getCurrFrame());

        // Timeslot contents
        if (ImGui::BeginTable(CONCAT("##_tetrademod_ts_", name), 4, ImGuiTableFlags_SizingStretchSame | ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_NoSavedSettings)) {
            for (int i = 0; i < 4; i++) {
                ImGui::TableNextColumn();
                ImGui::TextDisabled("TS%d", i + 1);
            }
            for (int i = 0; i < 4; i++) {
                ImGui::TableNextColumn();
                switch (osmotetradecoder.getTimeslotContent(i)) {
                    case 1:  ImGui::TextColored(ImVec4(0.95f, 0.05f, 0.95f, 1.0f), "DATA"); break;
                    case 2:  ImGui::TextColored(ImVec4(0.95f, 0.95f, 0.05f, 1.0f), "NDB"); break;
                    case 3:  ImGui::TextColored(ImVec4(0.05f, 0.95f, 0.95f, 1.0f), "SYNC"); break;
                    case 4:  ImGui::TextColored(onCol, "VOICE"); break;
                    default: ImGui::TextColored(dimCol, "UL"); break;
                }
            }
            ImGui::EndTable();
        }

        // Carrier usage and random access parameters
        const int dlUsg = osmotetradecoder.getDlUsage();
        const int ulUsg = osmotetradecoder.getUlUsage();
        const char* dlTxt = dlUsg == 0 ? "Unallocated" : dlUsg == 1 ? "Assigned control" : dlUsg == 2 ? "Common control" : dlUsg == 3 ? "Reserved" : "Traffic";
        if (ImGui::BeginTable(CONCAT("##_tetrademod_usage_", name), 2, tblFlags)) {
            ImGui::TableSetupColumn("k", ImGuiTableColumnFlags_WidthFixed);
            ImGui::TableSetupColumn("v", ImGuiTableColumnFlags_WidthStretch);
            ImGui::TableNextColumn(); ImGui::TextUnformatted("DL usage");
            ImGui::TableNextColumn(); ImGui::TextColored(valCol, "%s", dlTxt);
            ImGui::TableNextColumn(); ImGui::TextUnformatted("UL usage");
            ImGui::TableNextColumn(); ImGui::TextColored(valCol, "%s", ulUsg == 0 ? "Unallocated" : "Traffic");
            ImGui::TableNextColumn(); ImGui::TextUnformatted("Access");
            ImGui::TableNextColumn(); ImGui::TextColored(valCol, "%c/%d  %c/%d", osmotetradecoder.getAccess1Code(), osmotetradecoder.getAccess1(),
                                                         osmotetradecoder.getAccess2Code(), osmotetradecoder.getAccess2());
            ImGui::EndTable();
        }

        // Cell capabilities from the SYSINFO: lit when set, greyed out when not
        struct Flag { const char* label; bool on; };
        const Flag flags[] = {
            { "Voice", osmotetradecoder.getVoiceService() },
            { "Circuit data", osmotetradecoder.getCircuitData() },
            { "SNDCP", osmotetradecoder.getSndcpData() },
            { "Adv. link", osmotetradecoder.getAdvancedLink() },
            { "Normal mode", osmotetradecoder.getNormalMode() },
            { "Never min.", osmotetradecoder.getNeverMinimumMode() },
            { "Migration", osmotetradecoder.getMigrationSupported() },
            { "Priority cell", osmotetradecoder.getPriorityCell() },
            { "Reg. req.", osmotetradecoder.getRegMandatory() },
            { "Dereg. req.", osmotetradecoder.getDeregMandatory() },
        };
        if (ImGui::BeginTable(CONCAT("##_tetrademod_flags_", name), 3, ImGuiTableFlags_SizingStretchSame | ImGuiTableFlags_NoSavedSettings)) {
            for (const Flag& f : flags) {
                ImGui::TableNextColumn();
                ImGui::TextColored(f.on ? onCol : dimCol, "%s", f.label);
            }
            ImGui::EndTable();
        }

        if (!locked) { style::endDisabled(); }
    }

    // Decoder probe interface (decoder_probe.h), used by Signal Analysis
    static void moduleInterfaceHandler(int code, void* in, void* out, void* ctx) {
        TetraDemodulatorModule* _this = (TetraDemodulatorModule*)ctx;
        if (code == DECODER_PROBE_CMD_GET_INFO && out) {
            DecoderProbeInfo* info = (DecoderProbeInfo*)out;
            info->version = DECODER_PROBE_VERSION;
            info->system = "TETRA";
            info->modulations = "pi/4-DQPSK";
            info->symbolRate = 18000;
            info->bandwidth = VFO_BANDWIDTH;
            info->bands = "380-470 MHz, 870-876 MHz";
            info->settleMs = 2000;
            info->modes = "";
        }
        else if (code == DECODER_PROBE_CMD_GET_STATUS && out) {
            DecoderProbeStatus* ps = (DecoderProbeStatus*)out;
            const bool decoding = _this->enabled && _this->decoder_mode == 0 && _this->osmotetradecoder.decoderLoaded();
            dsp::osmotetradec::ProbeStats st = _this->osmotetradecoder.getProbeStats();
            ps->version = DECODER_PROBE_VERSION;
            ps->synced = decoding && st.locked;
            ps->framesOk = st.burstsOk;
            ps->framesBad = st.burstsBad;
            // half from the burst lock, half from the share of bursts that passed the CRC
            const uint32_t total = st.burstsOk + st.burstsBad;
            const float ratio = total ? (float)st.burstsOk / (float)total : 0.0f;
            float conf = ps->synced ? 0.5f + 0.5f * ratio : 0.5f * ratio * std::min(1.0f, st.burstsOk / 20.0f);
            if (!decoding) { conf = 0.0f; }
            ps->confidence = conf;
            ps->mode[0] = 0;
            if (!_this->enabled) { snprintf(ps->detail, sizeof(ps->detail), "disabled"); }
            else if (_this->decoder_mode != 0) { snprintf(ps->detail, sizeof(ps->detail), "NETSYMS mode, not decoding"); }
            else if (!_this->osmotetradecoder.decoderLoaded()) { snprintf(ps->detail, sizeof(ps->detail), "decoder library missing"); }
            else if (st.mcc >= 0) {
                snprintf(ps->detail, sizeof(ps->detail), "MCC %d MNC %d CC %d%s", st.mcc, st.mnc, st.cc, st.encrypted ? " encrypted" : "");
            }
            else { snprintf(ps->detail, sizeof(ps->detail), "%s", st.locked ? "burst sync, no cell ids yet" : ""); }
        }
        else if (code == DECODER_PROBE_CMD_RESET_STATUS) {
            _this->osmotetradecoder.resetProbe();
        }
        // DECODER_PROBE_CMD_SET_MODE: single mode, nothing to switch
    }

    static void _constDiagSinkHandler(dsp::complex_t* data, int count, void* ctx) {
        TetraDemodulatorModule* _this = (TetraDemodulatorModule*)ctx;
        dsp::complex_t* cdBuff = _this->constDiag.acquireBuffer();
        if(count == 1024) {
            memcpy(cdBuff, data, count * sizeof(dsp::complex_t));
        }
        _this->constDiag.releaseBuffer();
    }

    static void _demodSinkHandler(uint8_t* data, int count, void* ctx) {
        TetraDemodulatorModule* _this = (TetraDemodulatorModule*)ctx;
        if(_this->conn && _this->conn->isOpen()) {
            _this->conn->send(data, count);
        }
        for(int j = 0; j < count; j++) {
            for(int i = 0; i < 44; i++) {
                _this->tsfind_buffer[i] = _this->tsfind_buffer[i+1];
            }
            _this->tsfind_buffer[44] = data[j];
            if(!memcmp(_this->tsfind_buffer, training_seq_n, sizeof(training_seq_n)) ||
                !memcmp(_this->tsfind_buffer, training_seq_p, sizeof(training_seq_p)) ||
                !memcmp(_this->tsfind_buffer, training_seq_q, sizeof(training_seq_q)) ||
                !memcmp(_this->tsfind_buffer, training_seq_N, sizeof(training_seq_N)) ||
                !memcmp(_this->tsfind_buffer, training_seq_P, sizeof(training_seq_P)) ||
                !memcmp(_this->tsfind_buffer, training_seq_x, sizeof(training_seq_x)) ||
                !memcmp(_this->tsfind_buffer, training_seq_X, sizeof(training_seq_X)) ||
                !memcmp(_this->tsfind_buffer, training_seq_y, sizeof(training_seq_y))
            ) {
                _this->tsfound = true;
                _this->symsbeforeexpire = 2048;
            }
            if(_this->symsbeforeexpire > 0) {
                _this->symsbeforeexpire--;
                if(_this->symsbeforeexpire == 0) {
                    _this->tsfound = false;
                }
            }
        }
    }

    static void sampleRateChangeHandler(float sampleRate, void* ctx) {
        TetraDemodulatorModule* _this = (TetraDemodulatorModule*)ctx;
        _this->audioSampleRate = sampleRate;
        _this->resamp.stop();
        _this->resamp.setOutSamplerate(_this->audioSampleRate);
        _this->resamp.start();
    }

    std::string name;
    bool enabled = true;

    VFOManager::VFO* vfo;

    dsp::demod::PI4DQPSK mainDemodulator;
    dsp::routing::Splitter<dsp::complex_t> constDiagSplitter;
    dsp::stream<dsp::complex_t> constDiagStream;
    dsp::buffer::Reshaper<dsp::complex_t> constDiagReshaper;
    dsp::sink::Handler<dsp::complex_t> constDiagSink;
    ImGui::ConstellationDiagram constDiag;

    dsp::stream<dsp::complex_t> demodStream;

    dsp::DQPSKSymbolExtractor symbolExtractor;
    dsp::BitUnpacker bitsUnpacker;

    dsp::sink::Handler<uint8_t> demodSink;

    dsp::osmotetradec osmotetradecoder;

    EventHandler<float> srChangeHandler;
    dsp::multirate::RationalResampler<float> resamp;
    dsp::convert::MonoToStereo outconv;
    SinkManager::Stream stream;
    double audioSampleRate = 48000.0;


    int decoder_mode = 0;
    bool showDetails = true;  // CR34L: details section in the menu open/closed


    //Sequences from osmo-tetra-sq5bpf source
    /* 9.4.4.3.2 Normal Training Sequence */
    static const constexpr uint8_t training_seq_n[22] = { 1,1, 0,1, 0,0, 0,0, 1,1, 1,0, 1,0, 0,1, 1,1, 0,1, 0,0 };
    static const constexpr uint8_t training_seq_p[22] = { 0,1, 1,1, 1,0, 1,0, 0,1, 0,0, 0,0, 1,1, 0,1, 1,1, 1,0 };
    static const constexpr uint8_t training_seq_q[22] = { 1,0, 1,1, 0,1, 1,1, 0,0, 0,0, 0,1, 1,0, 1,0, 1,1, 0,1 };
    static const constexpr uint8_t training_seq_N[33] = { 1,1,1, 0,0,1, 1,0,1, 1,1,1, 0,0,0, 1,1,1, 1,0,0, 0,1,1, 1,1,0, 0,0,0, 0,0,0 };
    static const constexpr uint8_t training_seq_P[33] = { 1,0,1, 0,1,1, 1,1,1, 1,0,1, 0,1,0, 1,0,1, 1,1,0, 0,0,1, 1,0,0, 0,1,0, 0,1,0 };

    /* 9.4.4.3.3 Extended training sequence */
    static const constexpr uint8_t training_seq_x[30] = { 1,0, 0,1, 1,1, 0,1, 0,0, 0,0, 1,1, 1,0, 1,0, 0,1, 1,1, 0,1, 0,0, 0,0, 1,1 };
    static const constexpr uint8_t training_seq_X[45] = { 0,1,1,1,0,0,1,1,0,1,0,0,0,0,1,0,0,0,1,1,1,0,1,1,0,1,0,1,0,1,1,1,1,1,0,1,0,0,0,0,0,1,1,1,0 };

    /* 9.4.4.3.4 Synchronization training sequence */
    static const constexpr uint8_t training_seq_y[38] = { 1,1, 0,0, 0,0, 0,1, 1,0, 0,1, 1,1, 0,0, 1,1, 1,0, 1,0, 0,1, 1,1, 0,0, 0,0, 0,1, 1,0, 0,1, 1,1 };
    uint8_t tsfind_buffer[45];
    bool tsfound = false;
    int symsbeforeexpire = 0;

    char hostname[1024];
    int port = 8355;

    std::shared_ptr<net::Socket> conn;

};

MOD_EXPORT void _INIT_() {
    std::string root = (std::string)core::args["root"];
    json def = json({});
    config.setPath(root + "/tetra_demodulator_config.json");
    config.load(def);
    config.enableAutoSave();
}

MOD_EXPORT ModuleManager::Instance* _CREATE_INSTANCE_(std::string name) {
    return new TetraDemodulatorModule(name);
}

MOD_EXPORT void _DELETE_INSTANCE_(void* instance) {
    delete (TetraDemodulatorModule*)instance;
}

MOD_EXPORT void _END_() {
    config.disableAutoSave();
    config.save();
}
