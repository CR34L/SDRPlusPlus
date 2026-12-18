#include <imgui.h>
#include <module.h>
#include <gui/gui.h>
#include <gui/style.h>
#include <gui/smgui.h>
#include <gui/main_window.h>
#include <gui/auto_lock.h>
#include <gui/widgets/menu_icons.h>
#include <signal_path/signal_path.h>
#include <config.h>
#include <core.h>
#include <radio_interface.h>
#include <recorder_interface.h>
#include <frequency_manager_interface.h>
#include <chrono>
#include <map>
#include <signal_analysis_interface.h>
#include <ctime>
#include <vector>
#include <algorithm>
#include <cmath>

SDRPP_MOD_INFO{
    /* Name:            */ "scanner",
    /* Description:     */ "Frequency and band scanner for SDR++",
    /* Author:          */ "Ryzerth; band scanner: CR34L",
    /* Version:         */ 0, 2, 0,
    /* Max instances    */ 1
};

ConfigManager config;

// demodulator IDs of the radio module (RadioModule::DemodID, not exported)
enum { RADIO_DEMOD_NFM = 0, RADIO_DEMOD_WFM = 1, RADIO_DEMOD_AM = 2 };
// squelch modes and range of the radio module (SquelchMode in demod.h, MIN/MAX_SQUELCH)
enum { RADIO_SQUELCH_OFF = 0, RADIO_SQUELCH_POWER = 1 };
static const float SQUELCH_OPEN = -100.0f;
static const float SQUELCH_SHUT = 0.0f;

// Bands the scanner knows, the same plan as the CR34L UV-K5 firmware, as far as an
// RTL-SDR (from ~24 MHz) receives them. Step = channel raster, mode/bandwidth =
// what the radio module is set to when the band is chosen.
struct Band {
    const char* name;
    double start, stop, step;
    int mode;
    float bandwidth;
};

static const Band BANDS[] = {
    { "11m CB",        26565000.0,   27405000.0,  10000.0,   RADIO_DEMOD_NFM, 10000.0f },
    { "10m",           28000000.0,   29700000.0,  10000.0,   RADIO_DEMOD_NFM, 12500.0f },
    { "6m",            50000000.0,   52000000.0,  10000.0,   RADIO_DEMOD_NFM, 12500.0f },
    { "4m",            70000000.0,   70500000.0,  12500.0,   RADIO_DEMOD_NFM, 12500.0f },
    { "BOS 4m",        84015000.0,   87275000.0,  20000.0,   RADIO_DEMOD_NFM, 12500.0f },
    { "FM broadcast",  87500000.0,  108000000.0, 100000.0,   RADIO_DEMOD_WFM, 150000.0f },
    { "NAV",          108000000.0,  118000000.0,  50000.0,   RADIO_DEMOD_AM,  10000.0f },
    { "AIR",          118000000.0,  137000000.0,  25000.0 / 3.0, RADIO_DEMOD_AM, 8000.0f },
    { "Weather SAT",  137000000.0,  138000000.0,   5000.0,   RADIO_DEMOD_NFM, 38000.0f },
    { "2m",           144000000.0,  146000000.0,  12500.0,   RADIO_DEMOD_NFM, 12500.0f },
    { "Freenet",      149025000.0,  149100000.0,  12500.0,   RADIO_DEMOD_NFM, 12500.0f },
    { "Marine",       156000000.0,  162050000.0,  25000.0,   RADIO_DEMOD_NFM, 12500.0f },
    { "BOS 2m",       165210000.0,  174000000.0,  20000.0,   RADIO_DEMOD_NFM, 12500.0f },
    { "MIL air",      225000000.0,  380000000.0,  25000.0,   RADIO_DEMOD_AM,  8000.0f },
    { "TETRA",        380012500.0,  399987500.0,  25000.0,   RADIO_DEMOD_NFM, 25000.0f },
    { "70cm",         430000000.0,  440000000.0,  12500.0,   RADIO_DEMOD_NFM, 12500.0f },
    { "PMR446",       446006250.0,  446193750.0,  12500.0,   RADIO_DEMOD_NFM, 12500.0f },
    { "SRD 868",      863000000.0,  870000000.0,  25000.0,   RADIO_DEMOD_NFM, 25000.0f },
    { "23cm",        1240000000.0, 1300000000.0,  25000.0,   RADIO_DEMOD_NFM, 12500.0f },
};
static const int BAND_COUNT = sizeof(BANDS) / sizeof(BANDS[0]);
static const int MAX_ACTIVITY = 100;
enum { RESUME_TIME = 0, RESUME_SILENCE = 1 };
static inline float BTN_H() { return ImGui::GetFrameHeight() * 1.8f; }  // big, easy to hit
static const int STOP_BACK_MS = 5000;  // Stop this soon after a signal: go back to it
static const char* MODE_NAMES[8] = { "NFM", "WFM", "AM", "DSB", "USB", "CW", "LSB", "RAW" };
static const float NOISE_MARGIN = 3.0f;       // dB above the noise for the Noise button
static const float AUTO_LEVEL_MARGIN = 10.0f;  // dB above the noise floor

class ScannerModule : public ModuleManager::Instance {
public:
    ScannerModule(std::string name) {
        this->name = name;

        // band list for the combo: "Custom" first, then the bands
        bandTxt = std::string("Custom range") + '\0';
        for (int i = 0; i < BAND_COUNT; i++) { bandTxt += std::string(BANDS[i].name) + '\0'; }

        loadConfig();
        gui::menu.registerEntry(name, menuHandler, this, NULL);
        gui::menu.setEntryIcon(name, headerIcon, this, ImVec4(0.85f, 0.32f, 0.72f, 1.0f));
        monitorRun = true;
        monitorThread = std::thread(&ScannerModule::monitor, this);
        fftRedrawHandler.ctx = this;
        fftRedrawHandler.handler = fftRedraw;
        gui::waterfall.onFFTRedraw.bindHandler(&fftRedrawHandler);
    }

    ~ScannerModule() {
        gui::menu.removeEntry(name);
        gui::menu.clearEntryIcon(name);
        gui::waterfall.onFFTRedraw.unbindHandler(&fftRedrawHandler);
        stop();
        monitorRun = false;
        if (monitorThread.joinable()) { monitorThread.join(); }
        std::lock_guard<std::mutex> lck(scanMtx);
        squelchRestore();
    }

    void postInit() {}

    void enable() {
        enabled = true;
    }

    void disable() {
        enabled = false;
    }

    bool isEnabled() {
        return enabled;
    }

private:
    struct Activity {
        double freq;
        int count;
        time_t last;
    };

    static void menuHandler(void* ctx) {
        ScannerModule* _this = (ScannerModule*)ctx;
        float menuWidth = ImGui::GetContentRegionAvail().x;

        if (_this->running) { ImGui::BeginDisabled(); }
        ImGui::LeftLabel("Band");
        ImGui::SetNextItemWidth(menuWidth - ImGui::GetCursorPosX());
        if (ImGui::Combo(("##scanner_band_" + _this->name).c_str(), &_this->bandId, _this->bandTxt.c_str())) {
            _this->applyBand();
            _this->saveConfig();
            // show the chosen band, so display and band agree and Play scans it
            if (_this->bandId > 0) { _this->showBand(); }
            _this->bandPicked = true;
        }
        const bool custom = (_this->bandId == 0);
        if (!custom) { ImGui::BeginDisabled(); }
        ImGui::LeftLabel("Start");
        ImGui::SetNextItemWidth(menuWidth - ImGui::GetCursorPosX());
        if (ImGui::InputDouble("##start_freq_scanner", &_this->startFreq, 100.0, 100000.0, "%0.0f")) {
            _this->startFreq = round(_this->startFreq);
            _this->saveConfig();
        }
        ImGui::LeftLabel("Stop");
        ImGui::SetNextItemWidth(menuWidth - ImGui::GetCursorPosX());
        if (ImGui::InputDouble("##stop_freq_scanner", &_this->stopFreq, 100.0, 100000.0, "%0.0f")) {
            _this->stopFreq = round(_this->stopFreq);
            _this->saveConfig();
        }
        ImGui::LeftLabel("Interval");
        ImGui::SetNextItemWidth(menuWidth - ImGui::GetCursorPosX());
        if (ImGui::InputDouble("##interval_scanner", &_this->interval, 100.0, 100000.0, "%0.0f")) {
            _this->interval = std::max<double>(round(_this->interval), 100.0);
            _this->saveConfig();
        }
        if (!custom) { ImGui::EndDisabled(); }
        ImGui::LeftLabel("Passband Ratio (%)");
        ImGui::SetNextItemWidth(menuWidth - ImGui::GetCursorPosX());
        if (ImGui::InputDouble("##pb_ratio_scanner", &_this->passbandRatio, 1.0, 10.0, "%0.0f")) {
            _this->passbandRatio = std::clamp<double>(round(_this->passbandRatio), 1.0, 100.0);
        }
        ImGui::LeftLabel("Tuning Time (ms)");
        ImGui::SetNextItemWidth(menuWidth - ImGui::GetCursorPosX());
        if (ImGui::InputInt("##tuning_time_scanner", &_this->tuningTime, 100, 1000)) {
            _this->tuningTime = std::clamp<int>(_this->tuningTime, 100, 10000.0);
        }
        if (_this->running) { ImGui::EndDisabled(); }

        // when to go on: the same rules as auto tune
        {
            const float w = ImGui::GetContentRegionAvail().x;
            ImGui::TextUnformatted("Minimum time per signal");
            ImGui::SetNextItemWidth(w);
            if (ImGui::SliderFloat(("##scanner_dwell_" + _this->name).c_str(), &_this->minDwell, 1.0f, 60.0f, "%.0f s")) { _this->saveConfig(); }
            SmGui::Hint("Stays at least this long on a signal. Then a new transmission in view takes over, else the scan goes on once the signal has ended.\n"
                        "Bleibt mindestens so lange auf einem Signal. Danach übernimmt eine neue Sendung im Bild, sonst geht der Scan weiter, sobald das Signal vorbei ist.");
            ImGui::TextUnformatted("Wait after the signal ends");
            ImGui::SetNextItemWidth(w);
            if (ImGui::SliderFloat(("##scanner_hold_" + _this->name).c_str(), &_this->holdSec, 0.2f, 30.0f, "%.1f s")) { _this->saveConfig(); }
            SmGui::Hint("Keeps listening after a transmission stops, so the answer on the same frequency is heard too.\n"
                        "Hört nach dem Ende einer Sendung weiter zu, damit auch die Antwort auf derselben Frequenz zu hören ist.");
            ImGui::TextUnformatted("Ignore steady signals after");
            ImGui::SetNextItemWidth(w);
            if (ImGui::SliderFloat(("##scanner_steady_" + _this->name).c_str(), &_this->staticSec, 0.0f, 300.0f, _this->staticSec > 0 ? "%.0f s on air" : "off")) { _this->saveConfig(); }
            SmGui::Hint("A channel on air longer than this without a pause (carrier, beacon, interference) is skipped until it goes quiet.\n"
                        "Ein Kanal, der länger ohne Pause sendet (Träger, Bake, Störung), wird übersprungen, bis er verstummt.");
        }

        ImGui::LeftLabel("Level");
        {
            // button behind the slider: the noise heard right now becomes the level
            const char* nbtn = "Noise";
            const float bw = ImGui::CalcTextSize(nbtn).x + ImGui::GetStyle().FramePadding.x * 2 + 8;
            const float gap = ImGui::GetStyle().ItemSpacing.x;
            ImGui::SetNextItemWidth(menuWidth - ImGui::GetCursorPosX() - bw - gap);
            if (ImGui::SliderFloat("##scanner_level", &_this->level, -150.0, 0.0, "%.1f dB")) {
                _this->userSquelch = false;  // the scanner level is the squelch again
                _this->saveConfig();
            }
            ImGui::SameLine(0, gap);
            const bool canMeasure = _this->squelchTaken || _this->userSquelch;
            if (!canMeasure) { ImGui::BeginDisabled(); }
            if (ImGui::Button((std::string(nbtn) + "##scanner_noise_" + _this->name).c_str(), ImVec2(bw, 0))) {
                // just above the noise on the tuned channel, so that noise is muted
                _this->level = std::clamp<float>(_this->measured + NOISE_MARGIN, -150.0f, 0.0f);
                _this->noiseFloor = _this->measured;
                _this->userSquelch = false;
                _this->saveConfig();
            }
            if (!canMeasure) { ImGui::EndDisabled(); }
        }
        if (_this->userSquelch) {
            ImGui::PushTextWrapPos(0);
            ImGui::TextDisabled("Squelch: your setting in the radio menu. Move the level or start a scan to let the scanner drive it again.");
            ImGui::PopTextWrapPos();
        }
        else if (_this->squelchTaken) {
            // what the level is compared with, so it can be set by ear and by eye
            const bool open = _this->measured >= _this->level;
            ImGui::TextColored(open ? ImVec4(0, 1, 0, 1) : ImVec4(0.6f, 0.6f, 0.6f, 1),
                               "Signal %.1f dB  |  Noise %.1f dB  %s", _this->measured, _this->noiseFloor, open ? "OPEN" : "muted");
        }
        SmGui::Hint("The level is the squelch, while scanning and when stopped: below it the audio is muted, above it you hear the signal. Put it just above the noise. \"Noise\": press on a channel with only noise to make that noise the level.\n"
                    "Der Pegel ist die Rauschsperre, beim Scannen und im Stand: darunter ist der Ton stumm, darüber hörst du das Signal. Knapp über das Rauschen stellen. \"Noise\": auf einem Kanal mit nur Rauschen drücken, dann wird das Rauschen zum Pegel.");

        if (ImGui::Checkbox(("Record transmissions##scanner_rec_" + _this->name).c_str(), &_this->recordEnabled)) {
            if (!_this->recordEnabled) { _this->recordStop(); }
            _this->saveConfig();
        }

        // transport row: << | play/stop | >>, drawn as big symbols like a player
        {
            const float gap = ImGui::GetStyle().ItemSpacing.x;
            const float h = ImGui::GetFrameHeight() * 2.2f;
            const float side = (menuWidth - 2 * gap) * 0.28f;
            const float mid = menuWidth - 2 * gap - 2 * side;
            if (_this->symbolButton("##scanner_back", SYM_BACK, ImVec2(side, h))) {
                std::lock_guard<std::mutex> lck(_this->scanMtx);
                _this->reverseLock = true;
                _this->setReceiving(false);
                _this->scanUp = false;
            }
            ImGui::SameLine(0, gap);
            if (!_this->running) {
                if (_this->symbolButton("##scanner_start", SYM_PLAY, ImVec2(mid, h))) { _this->start(); }
            }
            else {
                // Stop stays on what is heard; heard just before (the scan moved on
                // while the user reached for the button): back to that frequency
                if (_this->symbolButton("##scanner_start", SYM_STOP, ImVec2(mid, h))) { _this->stopAndStay(); }
            }
            ImGui::SameLine(0, gap);
            if (_this->symbolButton("##scanner_forw", SYM_FORW, ImVec2(side, h))) {
                std::lock_guard<std::mutex> lck(_this->scanMtx);
                _this->reverseLock = true;
                _this->setReceiving(false);
                _this->scanUp = true;
            }
        }

        if (!_this->running) {
            SmGui::Hint("Play scans the band shown now and sets the level from its noise.\nPlay scannt das gerade angezeigte Band und setzt den Pegel nach dessen Rauschen.");
            // second pass: only the frequencies found so far (the temporary list)
            if (_this->activity.empty()) { ImGui::BeginDisabled(); }
            if (ImGui::Button("Scan list##scanner_list_start", ImVec2(menuWidth, BTN_H()))) {
                _this->startList();
            }
            if (_this->activity.empty()) { ImGui::EndDisabled(); }
            if (!_this->statusMsg.empty()) {
                ImGui::TextColored(ImVec4(1, 0.4f, 0.4f, 1), "%s", _this->statusMsg.c_str());
            }
            else {
                ImGui::TextUnformatted("Status: Idle");
            }
            // stopped on something worth keeping: the tuned frequency
            if (gui::mainWindow.isPlaying()) {
                double f = _this->vfoFreq();
                if (_this->iconButton("##scanner_add_idle", ICON_SAVE, (std::string("Save ") + _this->bandName(f)).c_str(), ImVec2(menuWidth, BTN_H()))) {
                    _this->saveToFreqMan(f);
                }
            }
        }
        else {
            SmGui::Hint("Stop stays on the frequency heard last.\nStop bleibt auf der zuletzt gehörten Frequenz.");
            if (_this->receiving) {
                ImGui::TextColored(ImVec4(0, 1, 0, 1), "Status: Receiving %.4f MHz", _this->current / 1e6);
                // a carrier or interferer: skip it now and from now on
                // one row: block (red) | save to the frequency manager (green)
                const float gap = ImGui::GetStyle().ItemSpacing.x;
                const float half = (menuWidth - gap) * 0.5f;
                if (_this->iconButton("##scanner_block", ICON_BLOCK, "Block", ImVec2(half, BTN_H()))) {
                    std::lock_guard<std::mutex> lck(_this->scanMtx);
                    _this->blockFreq(_this->current);
                }
                ImGui::SameLine(0, gap);
                if (_this->iconButton("##scanner_add", ICON_SAVE, (std::string("Save ") + _this->bandName(_this->current)).c_str(), ImVec2(half, BTN_H()))) {
                    _this->saveToFreqMan(_this->current);
                }
            }
            else if (_this->tuning) {
                ImGui::TextColored(ImVec4(0, 1, 1, 1), "Status: Tuning");
            }
            else if (_this->listMode) {
                ImGui::TextColored(ImVec4(1, 1, 0, 1), "Status: Scanning list (%d)", (int)_this->listFreqs.size());
            }
            else {
                ImGui::TextColored(ImVec4(1, 1, 0, 1), "Status: Scanning");
            }
        }

        _this->drawActivity(menuWidth);
        _this->drawBlacklist(menuWidth);
    }

    // frequencies a signal was found on, most recent first; a click tunes there
    void drawActivity(float menuWidth) {
        std::lock_guard<std::mutex> lck(scanMtx);
        if (!ImGui::CollapsingHeader(("Activity (" + std::to_string(activity.size()) + ")###scanner_act_" + name).c_str(), ImGuiTreeNodeFlags_DefaultOpen)) { return; }
        if (activity.empty()) {
            ImGui::TextDisabled("Nothing heard yet");
            return;
        }
        if (ImGui::BeginTable(("scanner_act_tbl_" + name).c_str(), 5, ImGuiTableFlags_RowBg | ImGuiTableFlags_Borders)) {
            ImGui::TableSetupColumn("MHz");
            ImGui::TableSetupColumn("Mode");
            ImGui::TableSetupColumn("Hits");
            ImGui::TableSetupColumn("Last");
            ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed);
            ImGui::TableHeadersRow();
            double tuneTo = 0;
            int remove = -1;
            for (int i = 0; i < (int)activity.size(); i++) {
                const Activity& a = activity[i];
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0);
                char label[64];
                snprintf(label, sizeof(label), "%.4f##scanner_act_%.0f", a.freq / 1e6, a.freq);
                if (ImGui::Selectable(label, false, ImGuiSelectableFlags_SpanAllColumns)) { tuneTo = a.freq; }
                // right click: what to do with this frequency
                if (ImGui::BeginPopupContextItem()) {
                    ImGui::TextDisabled("%.4f MHz", a.freq / 1e6);
                    ImGui::Separator();
                    if (ImGui::MenuItem("Tune here")) { tuneTo = a.freq; }
                    if (ImGui::MenuItem(saveLabel(a.freq).c_str())) { saveToFreqMan(a.freq); }
                    if (ImGui::MenuItem("Copy frequency")) { copyFreq(a.freq); }
                    if (ImGui::MenuItem("Block frequency")) { blockFreq(a.freq); }
                    if (ImGui::MenuItem("Remove from list")) { remove = i; }
                    ImGui::EndPopup();
                }
                ImGui::TableSetColumnIndex(1);
                {
                    int rm = savedMode(a.freq);
                    ImGui::TextUnformatted(rm >= 0 ? MODE_NAMES[rm] : "");
                }
                ImGui::TableSetColumnIndex(2);
                ImGui::Text("%d", a.count);
                ImGui::TableSetColumnIndex(3);
                char t[16];
                strftime(t, sizeof(t), "%H:%M:%S", localtime(&a.last));
                ImGui::TextUnformatted(t);
                ImGui::TableSetColumnIndex(4);
                snprintf(label, sizeof(label), "x##scanner_act_rm_%d", i);
                if (ImGui::SmallButton(label)) { remove = i; }  // refine: drop what isn't wanted
            }
            ImGui::EndTable();
            if (remove >= 0) {
                listForget(activity[remove].freq);
                activity.erase(activity.begin() + remove);
            }
            if (tuneTo != 0) {
                // listen there: the scan stops
                if (running) { stopLocked(); }
                if (!gui::waterfall.selectedVFO.empty()) { tuner::normalTuning(gui::waterfall.selectedVFO, tuneTo); }
            }
        }
        if (ImGui::Button(("Clear list##scanner_act_clr_" + name).c_str(), ImVec2(menuWidth, BTN_H()))) {
            if (listMode) { stopLocked(); }
            activity.clear();
        }
    }

    // demodulator remembered for a frequency by the Signal Analysis module, -1 if none
    int savedMode(double f) {
        int md = -1;
        if (core::modComManager.interfaceExists("Signal Analysis")) {
            core::modComManager.callInterface("Signal Analysis", SIGANA_IFACE_CMD_GET_SAVED_MODE, &f, &md);
        }
        return md;
    }

    // band of a frequency: its list name in the frequency manager
    const char* bandName(double freq) {
        for (int i = 0; i < BAND_COUNT; i++) {
            if (freq >= BANDS[i].start && freq < BANDS[i].stop) { return BANDS[i].name; }
        }
        return "Scanner";
    }

    std::string saveLabel(double freq) {
        return std::string("Save to Frequency Manager (") + bandName(freq) + ")";
    }

    // store as a bookmark in the frequency manager, in the list named after the
    // band, with the radio's current mode and bandwidth
    void saveToFreqMan(double freq) {
        if (!core::modComManager.interfaceExists("Frequency Manager")) {
            statusMsg = "Frequency Manager is not loaded";
            return;
        }
        int mode = RADIO_DEMOD_NFM;
        float bw = 12500.0f;
        for (int i = 0; i < BAND_COUNT; i++) {
            if (freq >= BANDS[i].start && freq < BANDS[i].stop) { mode = BANDS[i].mode; bw = BANDS[i].bandwidth; break; }
        }
        std::string vfo;
        if (radioVfo(vfo)) {
            core::modComManager.callInterface(vfo, RADIO_IFACE_CMD_GET_MODE, NULL, &mode);
            core::modComManager.callInterface(vfo, RADIO_IFACE_CMD_GET_BANDWIDTH, NULL, &bw);
        }
        char nm[32];
        snprintf(nm, sizeof(nm), "%.4f", freq / 1e6);
        FreqManBookmark b{ bandName(freq), nm, freq, (double)bw, mode };
        core::modComManager.callInterface("Frequency Manager", FREQMAN_IFACE_CMD_ADD_BOOKMARK, &b, NULL);
    }

    void copyFreq(double freq) {
        char t[32];
        snprintf(t, sizeof(t), "%.0f", freq);
        ImGui::SetClipboardText(t);
    }

    void blockFreq(double freq) {
        if (!isBlockedList(freq)) { blacklist.push_back(freq); }
        if (receiving && fabs(current - freq) < interval / 2.0) { setReceiving(false); }
        saveConfig();
    }

    bool isBlockedList(double freq) {
        for (double b : blacklist) {
            if (fabs(b - freq) < interval / 2.0) { return true; }
        }
        return false;
    }

    void drawBlacklist(float menuWidth) {
        std::lock_guard<std::mutex> lck(scanMtx);
        if (!ImGui::CollapsingHeader(("Blocked (" + std::to_string(blacklist.size()) + ")###scanner_bl_" + name).c_str())) { return; }
        if (blacklist.empty()) {
            ImGui::TextDisabled("No blocked frequencies");
            return;
        }
        int remove = -1;
        for (int i = 0; i < (int)blacklist.size(); i++) {
            char label[64];
            snprintf(label, sizeof(label), "x##scanner_bl_rm_%d", i);
            if (ImGui::SmallButton(label)) { remove = i; }
            ImGui::SameLine();
            ImGui::Text("%.4f MHz", blacklist[i] / 1e6);
        }
        if (remove >= 0) {
            blacklist.erase(blacklist.begin() + remove);
            saveConfig();
        }
    }

    enum Icon { ICON_BLOCK, ICON_SAVE };

    // colored button with a drawn icon left of the text
    bool iconButton(const char* id, Icon icon, const char* text, ImVec2 size) {
        ImVec4 base = (icon == ICON_BLOCK) ? ImVec4(0.70f, 0.16f, 0.16f, 1.0f) : ImVec4(0.13f, 0.52f, 0.25f, 1.0f);
        ImVec4 hover(base.x * 1.25f, base.y * 1.25f, base.z * 1.25f, 1.0f);
        ImGui::PushStyleColor(ImGuiCol_Button, base);
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, hover);
        ImGui::PushStyleColor(ImGuiCol_ButtonActive, base);
        bool hit = ImGui::Button((std::string(id) + "_" + name).c_str(), size);
        ImGui::PopStyleColor(3);
        ImDrawList* dl = ImGui::GetWindowDrawList();
        ImVec2 a = ImGui::GetItemRectMin(), b = ImGui::GetItemRectMax();
        const float r = (b.y - a.y) * 0.22f;
        ImVec2 ts = ImGui::CalcTextSize(text);
        const float w = 2 * r + 8 + ts.x;
        const float x0 = a.x + std::max(6.0f, ((b.x - a.x) - w) * 0.5f);
        ImVec2 c(x0 + r, (a.y + b.y) * 0.5f);
        const ImU32 white = IM_COL32(255, 255, 255, 255);
        if (icon == ICON_BLOCK) {
            dl->AddCircle(c, r, white, 20, 2.0f);
            dl->AddLine(ImVec2(c.x - r * 0.7f, c.y + r * 0.7f), ImVec2(c.x + r * 0.7f, c.y - r * 0.7f), white, 2.0f);
        }
        else {
            dl->AddLine(ImVec2(c.x - r, c.y), ImVec2(c.x + r, c.y), white, 2.5f);
            dl->AddLine(ImVec2(c.x, c.y - r), ImVec2(c.x, c.y + r), white, 2.5f);
        }
        dl->PushClipRect(a, b, true);
        dl->AddText(ImVec2(x0 + 2 * r + 8, c.y - ts.y * 0.5f), white, text);
        dl->PopClipRect();
        return hit;
    }

    // badges in the spectrum on frequencies the scanner skips, so it's clear why
    // it doesn't stop there: red = blocked, grey = skipped for this pass
    static void fftRedraw(ImGui::WaterFall::FFTRedrawArgs args, void* ctx) {
        ScannerModule* _this = (ScannerModule*)ctx;
        for (double f : _this->blacklist) { _this->drawBadge(args, f, "blocked", IM_COL32(200, 40, 40, 230)); }
        double left = _this->leftFreq;
        if (_this->running && left != 0) { _this->drawBadge(args, left, "skipped", IM_COL32(110, 110, 110, 230)); }
    }

    void drawBadge(const ImGui::WaterFall::FFTRedrawArgs& args, double f, const char* text, ImU32 col) {
        if (f < args.lowFreq || f > args.highFreq) { return; }
        float x = args.min.x + std::round((f - args.lowFreq) * args.freqToPixelRatio);
        ImDrawList* dl = args.window->DrawList;
        dl->AddLine(ImVec2(x, args.min.y), ImVec2(x, args.max.y), (col & 0x00FFFFFF) | 0x70000000, 1.0f);
        ImGui::PushFont(style::smallFont);
        ImVec2 ts = ImGui::CalcTextSize(text);
        const float padX = 4, padY = 1;
        float y1 = args.max.y - 4, y0 = y1 - ts.y - 2 * padY;
        float x0 = std::clamp<float>(x - ts.x * 0.5f - padX, args.min.x, args.max.x - ts.x - 2 * padX);
        dl->AddRectFilled(ImVec2(x0, y0), ImVec2(x0 + ts.x + 2 * padX, y1), col, 4.0f);
        dl->AddText(ImVec2(x0 + padX, y0 + padY), IM_COL32(255, 255, 255, 255), text);
        ImGui::PopFont();
    }

    enum Symbol { SYM_BACK, SYM_PLAY, SYM_STOP, SYM_FORW };

    // a button with a drawn symbol instead of text (the menu font has no media glyphs)
    bool symbolButton(const char* id, Symbol sym, ImVec2 size) {
        bool hit = ImGui::Button((std::string(id) + "_" + name).c_str(), size);
        ImDrawList* dl = ImGui::GetWindowDrawList();
        ImVec2 a = ImGui::GetItemRectMin(), b = ImGui::GetItemRectMax();
        ImVec2 c((a.x + b.x) * 0.5f, (a.y + b.y) * 0.5f);
        float r = (b.y - a.y) * 0.28f;
        ImU32 col = ImGui::GetColorU32(ImGuiCol_Text);
        switch (sym) {
        case SYM_PLAY:
            dl->AddTriangleFilled(ImVec2(c.x - r * 0.8f, c.y - r), ImVec2(c.x - r * 0.8f, c.y + r), ImVec2(c.x + r, c.y), IM_COL32(80, 220, 100, 255));
            break;
        case SYM_STOP:
            dl->AddRectFilled(ImVec2(c.x - r * 0.85f, c.y - r * 0.85f), ImVec2(c.x + r * 0.85f, c.y + r * 0.85f), IM_COL32(235, 70, 70, 255), 2.0f);
            break;
        case SYM_BACK:
        case SYM_FORW: {
            float d = (sym == SYM_FORW) ? 1.0f : -1.0f;
            for (int k = 0; k < 2; k++) {
                float x0 = c.x + d * (k == 0 ? -r : 0.0f);
                dl->AddTriangleFilled(ImVec2(x0, c.y - r * 0.8f), ImVec2(x0, c.y + r * 0.8f), ImVec2(x0 + d * r, c.y), col);
            }
            break;
        }
        }
        return hit;
    }

    // band chosen: take its range and raster, and set the radio to its mode
    void applyBand() {
        if (bandId <= 0 || bandId > BAND_COUNT) { return; }
        const Band& b = BANDS[bandId - 1];
        startFreq = b.start;
        stopFreq = b.stop;
        interval = b.step;
        setRadioMode(b);
    }

    // put the band on the screen: centred, and zoomed in so it fills the display
    // when it is narrower than what the receiver covers (e.g. CB); a wider band
    // is shown with the full receiver bandwidth and scanned window by window
    void showBand() {
        std::string vfo = gui::waterfall.selectedVFO;
        if (vfo.empty()) { return; }
        const double span = stopFreq - startFreq;
        const double rxBw = gui::waterfall.getBandwidth();
        if (span <= 0 || rxBw <= 0) { return; }
        if (span * 1.1 < rxBw) {
            const double center = (startFreq + stopFreq) / 2.0;
            const double viewBw = span * 1.1;
            gui::waterfall.setCenterFrequency(center);
            sigpath::sourceManager.tune(center);
            gui::waterfall.setViewBandwidth(viewBw);
            gui::waterfall.setViewOffset(0);
            // keep the zoom slider in step (it maps 0..1 squared onto 1 kHz..rxBw)
            gui::mainWindow.setViewBandwidthSlider((float)sqrt(std::max(0.0, (viewBw - 1000.0) / (rxBw - 1000.0))));
        }
        else {
            gui::waterfall.setViewBandwidth(rxBw);
            gui::waterfall.setViewOffset(0);
            gui::mainWindow.setViewBandwidthSlider(1.0f);
        }
        tuner::normalTuning(vfo, startFreq);
    }

    void setRadioMode(const Band& b) {
        std::string vfo = gui::waterfall.selectedVFO;
        if (vfo.empty() || !core::modComManager.interfaceExists(vfo)) { return; }
        if (core::modComManager.getModuleName(vfo) != "radio") { return; }
        int mode = b.mode;
        float bw = b.bandwidth;
        core::modComManager.callInterface(vfo, RADIO_IFACE_CMD_SET_MODE, &mode, NULL);
        core::modComManager.callInterface(vfo, RADIO_IFACE_CMD_SET_BANDWIDTH, &bw, NULL);
    }

    // scan only the frequencies of the activity list, one after the other
    void startList() {
        if (running || activity.empty()) { return; }
        if (workerThread.joinable()) { workerThread.join(); }
        if (!ensureSource()) { return; }
        if (bandId > 0 && bandId <= BAND_COUNT) { setRadioMode(BANDS[bandId - 1]); }
        squelchTakeOver();
        listFreqs.clear();
        for (const auto& a : activity) { listFreqs.push_back(a.freq); }
        std::sort(listFreqs.begin(), listFreqs.end());
        listIdx = 0;
        current = listFreqs[0];
        chans.clear();
        claimedVfo = gui::waterfall.selectedVFO;
        if (!claimedVfo.empty()) { autolock::claim(claimedVfo, name); }
        listMode = true;
        receiving = false;
        tuning = true;
        lastTuneTime = std::chrono::high_resolution_clock::now();
        running = true;
        workerThread = std::thread(&ScannerModule::worker, this);
    }

    // an entry removed while the list is scanned: leave it out from now on
    void listForget(double freq) {
        for (int i = 0; i < (int)listFreqs.size(); i++) {
            if (fabs(listFreqs[i] - freq) < interval / 2.0) {
                listFreqs.erase(listFreqs.begin() + i);
                if (listIdx >= i && listIdx > 0) { listIdx--; }
                break;
            }
        }
        if (listMode && listFreqs.empty()) { stopLocked(); }
    }

    // the band the receiver is tuned to right now (VFO frequency), 0 if none
    int bandOfDisplay() {
        std::string vfo = gui::waterfall.selectedVFO;
        double f = gui::waterfall.getCenterFrequency();
        if (!vfo.empty()) { f += sigpath::vfoManager.getOffset(vfo); }
        for (int i = 0; i < BAND_COUNT; i++) {
            if (f >= BANDS[i].start && f < BANDS[i].stop) { return i + 1; }
        }
        return 0;
    }

    // scanning needs a running source: start it (like the play button), else refuse
    bool ensureSource() {
        if (!gui::mainWindow.isPlaying()) { gui::mainWindow.setPlayState(true); }
        if (!gui::mainWindow.isPlaying()) {
            statusMsg = "No source running - select a device under Source";
            return false;
        }
        statusMsg.clear();
        scannerTuned = 0;
        return true;
    }

    void start() {
        if (running) { return; }
        if (workerThread.joinable()) { workerThread.join(); }
        if (!ensureSource()) { return; }
        // the band picked in the menu wins; otherwise the band shown now (outside
        // the known bands keep the selection)
        int shown = bandPicked ? 0 : bandOfDisplay();
        bandPicked = false;
        if (shown) {
            bandId = shown;
            applyBand();
            saveConfig();
        }
        showBand();
        autoLevelPending = true;
        if (bandId > 0 && bandId <= BAND_COUNT) { setRadioMode(BANDS[bandId - 1]); }
        userSquelch = false;
        squelchTakeOver();
        chans.clear();
        claimedVfo = gui::waterfall.selectedVFO;
        if (!claimedVfo.empty()) { autolock::claim(claimedVfo, name); }
        listMode = false;
        current = startFreq;
        receiving = false;
        tuning = false;
        running = true;
        workerThread = std::thread(&ScannerModule::worker, this);
    }

    void stopAndStay() {
        double back = 0;
        if (!receiving && lastHeardFreq != 0 &&
            std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::high_resolution_clock::now() - lastHeardTime).count() < STOP_BACK_MS) {
            back = lastHeardFreq;
        }
        stop();
        if (back != 0 && !gui::waterfall.selectedVFO.empty()) { tuner::normalTuning(gui::waterfall.selectedVFO, back); }
    }

    void stop() {
        running = false;  // the worker may have ended on its own already: join anyway
        if (workerThread.joinable()) {
            workerThread.join();
        }
        recordStop();
        receiving = false;
    }

    // stop from inside the UI while scanMtx is held: the worker takes the lock, so
    // only signal it here and let it end on its own
    void stopLocked() {
        running = false;
        recordStop();
        receiving = false;
    }

    bool radioVfo(std::string& vfo) {
        vfo = gui::waterfall.selectedVFO;
        return !vfo.empty() && core::modComManager.interfaceExists(vfo) && core::modComManager.getModuleName(vfo) == "radio";
    }

    // the scanner opens and shuts the radio's squelch itself, so the scanner level
    // is what decides what is heard; the radio's own setting comes back when the
    // module is closed
    void squelchTakeOver() {
        std::string vfo;
        if (squelchTaken || !radioVfo(vfo)) { return; }
        core::modComManager.callInterface(vfo, RADIO_IFACE_CMD_GET_SQUELCH_MODE, NULL, &savedSqMode);
        core::modComManager.callInterface(vfo, RADIO_IFACE_CMD_GET_SQUELCH_LEVEL, NULL, &savedSqLevel);
        // our own open/shut values left over (app ended without restoring): squelch off
        if (savedSqMode == RADIO_SQUELCH_POWER && (savedSqLevel == SQUELCH_OPEN || savedSqLevel == SQUELCH_SHUT)) {
            savedSqMode = RADIO_SQUELCH_OFF;
        }
        int mode = RADIO_SQUELCH_POWER;
        core::modComManager.callInterface(vfo, RADIO_IFACE_CMD_SET_SQUELCH_MODE, &mode, NULL);
        squelchTaken = true;
        gateDemod = -1;
        core::modComManager.callInterface(vfo, RADIO_IFACE_CMD_GET_MODE, NULL, &gateDemod);
        gateOpen = false;
        float shut = SQUELCH_SHUT;
        core::modComManager.callInterface(vfo, RADIO_IFACE_CMD_SET_SQUELCH_LEVEL, &shut, NULL);
    }

    void squelchRestore() {
        std::string vfo;
        if (!squelchTaken) { return; }
        squelchTaken = false;
        if (!radioVfo(vfo)) { return; }
        core::modComManager.callInterface(vfo, RADIO_IFACE_CMD_SET_SQUELCH_MODE, &savedSqMode, NULL);
        core::modComManager.callInterface(vfo, RADIO_IFACE_CMD_SET_SQUELCH_LEVEL, &savedSqLevel, NULL);
    }

    void gate(bool open) {
        std::string vfo;
        if (!squelchTaken || !radioVfo(vfo)) { return; }
        // the user set the radio's squelch by hand: that setting wins, the scanner
        // keeps its hands off until its level is moved or a scan starts
        int curMode = RADIO_SQUELCH_POWER;
        float curLevel = gateOpen ? SQUELCH_OPEN : SQUELCH_SHUT;
        core::modComManager.callInterface(vfo, RADIO_IFACE_CMD_GET_SQUELCH_MODE, NULL, &curMode);
        core::modComManager.callInterface(vfo, RADIO_IFACE_CMD_GET_SQUELCH_LEVEL, NULL, &curLevel);
        // a new demodulator loads its own squelch setting: not the user, take it again
        int demod = -1;
        core::modComManager.callInterface(vfo, RADIO_IFACE_CMD_GET_MODE, NULL, &demod);
        if (demod != gateDemod) {
            gateDemod = demod;
            int m = RADIO_SQUELCH_POWER;
            float lvl = open ? SQUELCH_OPEN : SQUELCH_SHUT;
            core::modComManager.callInterface(vfo, RADIO_IFACE_CMD_SET_SQUELCH_MODE, &m, NULL);
            core::modComManager.callInterface(vfo, RADIO_IFACE_CMD_SET_SQUELCH_LEVEL, &lvl, NULL);
            gateOpen = open;
            return;
        }
        if (curMode != RADIO_SQUELCH_POWER || curLevel != (gateOpen ? SQUELCH_OPEN : SQUELCH_SHUT)) {
            squelchTaken = false;
            userSquelch = true;
            saveConfig();  // stays the user's squelch after a restart too
            return;
        }
        if (open == gateOpen) { return; }
        gateOpen = open;
        float lvl = open ? SQUELCH_OPEN : SQUELCH_SHUT;
        core::modComManager.callInterface(vfo, RADIO_IFACE_CMD_SET_SQUELCH_LEVEL, &lvl, NULL);
    }

    // switch between receiving and searching; logs the hit and starts/stops recording
    void setReceiving(bool on) {
        if (on == receiving) { return; }
        receiving = on;
        if (on) {
            receiveStartTime = std::chrono::high_resolution_clock::now();
            logActivity(current);
            recordStart();
        }
        else {
            recordStop();
            // go on in scan direction: searching backwards first would find the
            // signal just left (a carrier) again at once
            reverseLock = true;
            leftFreq = current;
            lastHeardFreq = current;
            lastHeardTime = std::chrono::high_resolution_clock::now();  // and skip it for the rest of this pass
        }
    }

    void logActivity(double freq) {
        time_t now = time(nullptr);
        for (auto it = activity.begin(); it != activity.end(); ++it) {
            if (fabs(it->freq - freq) < interval / 2.0) {
                Activity a = *it;
                a.count++;
                a.last = now;
                activity.erase(it);
                activity.insert(activity.begin(), a);
                return;
            }
        }
        activity.insert(activity.begin(), Activity{ freq, 1, now });
        if ((int)activity.size() > MAX_ACTIVITY) { activity.pop_back(); }
    }

    bool isBlocked(double freq) {
        if (leftFreq != 0 && fabs(leftFreq - freq) < interval / 2.0) { return true; }
        for (double b : blacklist) {
            if (fabs(b - freq) < interval / 2.0) { return true; }
        }
        return false;
    }

    // the recorder instance records the audio of its selected stream
    void recordStart() {
        if (!recordEnabled || recording) { return; }
        if (!core::modComManager.interfaceExists("Recorder")) { return; }
        int mode = RECORDER_MODE_AUDIO;
        core::modComManager.callInterface("Recorder", RECORDER_IFACE_CMD_SET_MODE, &mode, NULL);
        core::modComManager.callInterface("Recorder", RECORDER_IFACE_CMD_START, NULL, NULL);
        recording = true;
    }

    void recordStop() {
        if (!recording) { return; }
        if (core::modComManager.interfaceExists("Recorder")) {
            core::modComManager.callInterface("Recorder", RECORDER_IFACE_CMD_STOP, NULL, NULL);
        }
        recording = false;
    }

    static double nowSec() {
        return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    }

    // channels seen on air: when they started, so new transmissions are noticed and
    // steady ones (carriers, beacons) are skipped. A channel is forgotten once it
    // was seen quiet for longer than CHAN_GAP; channels out of view keep their state.
    struct ChanState {
        double freq;
        double firstAbove;
        double lastAbove;
    };
    static constexpr double CHAN_GAP = 1.5;
    std::map<long long, ChanState> chans;

    long long chanKey(double f) { return llround(f / std::max(interval, 1.0)); }

    bool isSteady(double f, double t) {
        if (staticSec <= 0.0f) { return false; }
        auto it = chans.find(chanKey(f));
        return it != chans.end() && t - it->second.firstAbove > staticSec;
    }

    void observe(double f, float lvl, double t) {
        const long long k = chanKey(f);
        auto it = chans.find(k);
        if (lvl >= level) {
            if (it == chans.end()) { chans[k] = { f, t, t }; }
            else { it->second.lastAbove = t; }
        }
        else if (it != chans.end() && t - it->second.lastAbove > CHAN_GAP) {
            chans.erase(it);
        }
    }

    // every channel of the band inside the visible spectrum
    void observeView(float* data, int dataWidth, double wfStart, double wfEnd, double wfWidth, double vfoWidth, double t) {
        if (interval <= 0) { return; }
        const double lo = std::max(startFreq, wfStart + vfoWidth / 2.0), hi = std::min(stopFreq, wfEnd - vfoWidth / 2.0);
        double f = startFreq + std::ceil((lo - startFreq) / interval) * interval;
        for (int n = 0; f <= hi && n < 20000; f += interval, n++) {
            observe(f, getMaxLevel(data, f, vfoWidth * (passbandRatio * 0.01f), dataWidth, wfStart, wfWidth), t);
        }
    }

    // the newest transmission in view that started after `since`, 0 = none
    double newestChannel(double since, double t) {
        double best = 0, bestStart = since;
        for (auto& [k, c] : chans) {
            if (c.firstAbove <= bestStart || t - c.lastAbove > 0.3) { continue; }
            if (fabs(c.freq - current) < interval / 2.0) { continue; }
            if (c.freq < startFreq || c.freq > stopFreq || isBlockedList(c.freq) || isSteady(c.freq, t)) { continue; }
            best = c.freq;
            bestStart = c.firstAbove;
        }
        return best;
    }

    // radar in the menu header: sweeping while scanning, pulsing on a signal
    static void headerIcon(ImDrawList* dl, ImVec2 c, float size, ImU32 col, void* ctx) {
        ScannerModule* _this = (ScannerModule*)ctx;
        menuicons::drawRadar(dl, c, size, col, _this->running, _this->running && _this->receiving);
    }

    void worker() {
        // 10Hz scan loop
        while (running) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            {
                std::lock_guard<std::mutex> lck(scanMtx);
                if (!running) { break; }
                auto now = std::chrono::high_resolution_clock::now();

                // Enforce tuning
                if (gui::waterfall.selectedVFO.empty()) {
                    running = false;
                    break;
                }
                // source stopped (play button): nothing to scan any more
                if (!gui::mainWindow.isPlaying()) {
                    statusMsg = "Stopped: the source was stopped";
                    running = false;
                    break;
                }
                // the user tuned somewhere (click in the waterfall, frequency
                // display, wheel): stop and stay there
                // (compared with the frequency the scanner asked for at the last tick:
                // the VFO position read right after tuning still lags one frame
                // behind, and snapping may move it a little)
                double vfoNow = vfoFreq();
                if (scannerTuned != 0 && fabs(vfoNow - scannerTuned) > std::max(interval * 0.5, 1000.0)) {
                    char m[64];
                    snprintf(m, sizeof(m), "Stopped: tuned to %.4f MHz", vfoNow / 1e6);
                    statusMsg = m;
                    running = false;
                    break;
                }
                tuner::normalTuning(gui::waterfall.selectedVFO, current);
                scannerTuned = current;

                // Check if we are waiting for a tune
                if (tuning) {
                    if ((std::chrono::duration_cast<std::chrono::milliseconds>(now - lastTuneTime)).count() > tuningTime) {
                        tuning = false;
                    }
                    continue;
                }

                // Get FFT data
                int dataWidth = 0;
                float* data = gui::waterfall.acquireLatestFFT(dataWidth);
                if (!data) { continue; }

                // Get gather waterfall data
                double wfCenter = gui::waterfall.getViewOffset() + gui::waterfall.getCenterFrequency();
                double wfWidth = gui::waterfall.getViewBandwidth();
                double wfStart = wfCenter - (wfWidth / 2.0);
                double wfEnd = wfCenter + (wfWidth / 2.0);

                // Gather VFO data
                double vfoWidth = sigpath::vfoManager.getBandwidth(gui::waterfall.selectedVFO);

                // Auto level at start: noise floor of the visible band part (median of
                // the FFT bins, so signals don't pull it up) plus a margin
                if (autoLevelPending && !tuning) {
                    int lo = std::clamp<int>((std::max(startFreq, wfStart) - wfStart) * dataWidth / wfWidth, 0, dataWidth - 1);
                    int hi = std::clamp<int>((std::min(stopFreq, wfEnd) - wfStart) * dataWidth / wfWidth, 0, dataWidth - 1);
                    if (hi - lo > 16) {
                        std::vector<float> bins(data + lo, data + hi + 1);
                        std::nth_element(bins.begin(), bins.begin() + bins.size() / 2, bins.end());
                        noiseFloor = bins[bins.size() / 2];
                        level = std::clamp<float>(noiseFloor + AUTO_LEVEL_MARGIN, -150.0f, 0.0f);
                        autoLevelPending = false;
                        saveConfig();
                    }
                }

                // level on the current channel: shown in the menu, and it opens the audio
                measured = getMaxLevel(data, current, vfoWidth * (passbandRatio * 0.01f), dataWidth, wfStart, wfWidth);
                gate(receiving && measured >= level);

                const double t = nowSec();
                if (listMode) { observe(current, measured, t); }
                else { observeView(data, dataWidth, wfStart, wfEnd, wfWidth, vfoWidth, t); }

                if (receiving) {
                    float maxLevel = getMaxLevel(data, current, vfoWidth, dataWidth, wfStart, wfWidth);
                    if (maxLevel >= level) {
                        lastSignalTime = now;
                    }
                    // after the minimum stay: a new transmission in view takes over;
                    // else go on once this one has ended (plus the wait) or turned steady
                    const double dwell = std::chrono::duration<double>(now - receiveStartTime).count();
                    const double silent = std::chrono::duration<double>(now - lastSignalTime).count();
                    if (dwell >= minDwell) {
                        const double nf = listMode ? 0.0 : newestChannel(t - dwell, t);
                        if (nf != 0.0) {
                            setReceiving(false);
                            reverseLock = false;
                            current = nf;
                            lastSignalTime = now;
                            setReceiving(true);
                        }
                        else if (silent > holdSec || isSteady(current, t)) {
                            setReceiving(false);
                            if (listMode) { listNext(now); }
                        }
                    }
                }
                else if (listMode) {
                    // list scan: check the current entry, else go on to the next one
                    float maxLevel = getMaxLevel(data, current, vfoWidth * (passbandRatio * 0.01f), dataWidth, wfStart, wfWidth);
                    if (maxLevel >= level && !isBlocked(current) && !isSteady(current, nowSec())) {
                        lastSignalTime = now;
                        setReceiving(true);
                    }
                    else {
                        listNext(now);
                    }
                }
                else {
                    double bottomLimit = current;
                    double topLimit = current;

                    // Search for a signal in scan direction
                    if (findSignal(scanUp, bottomLimit, topLimit, wfStart, wfEnd, wfWidth, vfoWidth, data, dataWidth)) {
                        lastSignalTime = now;
                        gui::waterfall.releaseLatestFFT();
                        continue;
                    }

                    // Search for signal in the inverse scan direction if direction isn't enforced
                    if (!reverseLock) {
                        if (findSignal(!scanUp, bottomLimit, topLimit, wfStart, wfEnd, wfWidth, vfoWidth, data, dataWidth)) {
                            lastSignalTime = now;
                            gui::waterfall.releaseLatestFFT();
                            continue;
                        }
                    }
                    else { reverseLock = false; }

                    // There is no signal on the visible spectrum, tune in scan direction and retry
                    if (scanUp) {
                        current = topLimit + interval;
                        if (current > stopFreq) { current = startFreq; leftFreq = 0; }
                    }
                    else {
                        current = bottomLimit - interval;
                        if (current < startFreq) { current = stopFreq; leftFreq = 0; }
                    }

                    // If the new current frequency is outside the visible bandwidth, wait for retune
                    if (current - (vfoWidth/2.0) < wfStart || current + (vfoWidth/2.0) > wfEnd) {
                        lastTuneTime = now;
                        tuning = true;
                    }
                }

                // Release FFT Data
                gui::waterfall.releaseLatestFFT();
            }
        }
        scannerTuned = 0;
        receiving = false;
        recordStop();
        if (!claimedVfo.empty()) {
            autolock::release(claimedVfo);
            claimedVfo.clear();
        }
    }

    // when not scanning: the level stays the squelch on the frequency tuned to,
    // measured the same way as while scanning
    void monitor() {
        while (monitorRun) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            std::lock_guard<std::mutex> lck(scanMtx);
            if (running || !monitorRun) { continue; }
            std::string vfo;
            if (!gui::mainWindow.isPlaying() || !radioVfo(vfo) || userSquelch) { continue; }
            squelchTakeOver();
            int dataWidth = 0;
            float* data = gui::waterfall.acquireLatestFFT(dataWidth);
            if (!data) { continue; }
            double wfCenter = gui::waterfall.getViewOffset() + gui::waterfall.getCenterFrequency();
            double wfWidth = gui::waterfall.getViewBandwidth();
            double wfStart = wfCenter - (wfWidth / 2.0);
            double vfoWidth = sigpath::vfoManager.getBandwidth(vfo);
            measured = getMaxLevel(data, vfoFreq(), vfoWidth * (passbandRatio * 0.01f), dataWidth, wfStart, wfWidth);
            gui::waterfall.releaseLatestFFT();
            gate(measured >= level);
        }
    }

    // absolute frequency of the selected VFO
    double vfoFreq() {
        std::string vfo = gui::waterfall.selectedVFO;
        double f = gui::waterfall.getCenterFrequency();
        if (!vfo.empty()) { f += sigpath::vfoManager.getOffset(vfo); }
        return f;
    }

    void listNext(std::chrono::time_point<std::chrono::high_resolution_clock> now) {
        if (listFreqs.empty()) {
            running = false;
            return;
        }
        listIdx = (listIdx + 1) % (int)listFreqs.size();
        if (listIdx == 0) { leftFreq = 0; }  // new pass through the list
        current = listFreqs[listIdx];
        lastTuneTime = now;
        tuning = true;
    }

    bool findSignal(bool scanDir, double& bottomLimit, double& topLimit, double wfStart, double wfEnd, double wfWidth, double vfoWidth, float* data, int dataWidth) {
        bool found = false;
        double freq = current;
        for (freq += scanDir ? interval : -interval;
            scanDir ? (freq <= stopFreq) : (freq >= startFreq);
            freq += scanDir ? interval : -interval) {

            // Check if signal is within bounds
            if (freq - (vfoWidth/2.0) < wfStart) { break; }
            if (freq + (vfoWidth/2.0) > wfEnd) { break; }

            if (freq < bottomLimit) { bottomLimit = freq; }
            if (freq > topLimit) { topLimit = freq; }

            if (isBlocked(freq) || isSteady(freq, nowSec())) { continue; }

            // Check signal level
            float maxLevel = getMaxLevel(data, freq, vfoWidth * (passbandRatio * 0.01f), dataWidth, wfStart, wfWidth);
            if (maxLevel >= level) {
                found = true;
                current = freq;
                setReceiving(true);
                break;
            }
        }
        return found;
    }

    float getMaxLevel(float* data, double freq, double width, int dataWidth, double wfStart, double wfWidth) {
        double low = freq - (width/2.0);
        double high = freq + (width/2.0);
        int lowId = std::clamp<int>((low - wfStart) * (double)dataWidth / wfWidth, 0, dataWidth - 1);
        int highId = std::clamp<int>((high - wfStart) * (double)dataWidth / wfWidth, 0, dataWidth - 1);
        float max = -INFINITY;
        for (int i = lowId; i <= highId; i++) {
            if (data[i] > max) { max = data[i]; }
        }
        return max;
    }

    void loadConfig() {
        config.acquire();
        if (config.conf.contains(name)) {
            json& c = config.conf[name];
            if (c.contains("band")) { bandId = std::clamp<int>(c["band"], 0, BAND_COUNT); }
            if (c.contains("start")) { startFreq = c["start"]; }
            if (c.contains("stop")) { stopFreq = c["stop"]; }
            if (c.contains("interval")) { interval = c["interval"]; }
            if (c.contains("level")) { level = c["level"]; }
            if (c.contains("resumeMode")) { resumeMode = std::clamp<int>(c["resumeMode"], 0, 1); }
            if (c.contains("resumeSec")) { resumeSec = std::clamp<int>(c["resumeSec"], 1, 60); }
            if (c.contains("userSquelch")) { userSquelch = c["userSquelch"]; }
            minDwell = c.contains("minDwell") ? std::clamp<float>(c["minDwell"], 1.0f, 60.0f) : 5.0f;
            if (c.contains("holdSec")) { holdSec = std::clamp<float>(c["holdSec"], 0.2f, 30.0f); }
            if (c.contains("staticSec")) { staticSec = std::clamp<float>(c["staticSec"], 0.0f, 300.0f); }
            if (c.contains("record")) { recordEnabled = c["record"]; }
            if (c.contains("blacklist")) {
                for (auto& f : c["blacklist"]) { blacklist.push_back(f); }
            }
        }
        config.release();
        if (bandId > 0) {  // the band's range and raster, without touching the radio yet
            const Band& b = BANDS[bandId - 1];
            startFreq = b.start;
            stopFreq = b.stop;
            interval = b.step;
        }
    }

    void saveConfig() {
        config.acquire();
        json& c = config.conf[name];
        c["band"] = bandId;
        c["start"] = startFreq;
        c["stop"] = stopFreq;
        c["interval"] = interval;
        c["level"] = level;
        c["resumeSec"] = resumeSec;
        c["minDwell"] = minDwell;
        c["userSquelch"] = (bool)userSquelch;
        c["holdSec"] = holdSec;
        c["staticSec"] = staticSec;
        c["resumeMode"] = resumeMode;
        c["record"] = recordEnabled;
        c["blacklist"] = blacklist;
        c.erase("scratchpad");
        c.erase("modes");  // moved to the Signal Analysis module
        config.release(true);
    }

    std::string name;
    bool enabled = true;

    bool running = false;
    std::string bandTxt;
    int bandId = 0;
    bool bandPicked = false;        // band chosen in the menu since the last start
    double startFreq = 88000000.0;
    double stopFreq = 108000000.0;
    double interval = 100000.0;
    double current = 88000000.0;
    double passbandRatio = 10.0;
    int tuningTime = 250;
    int resumeSec = 10;   // old setting, kept in the config only
    float minDwell = 5.0f;  // stay at least this long on a signal
    float holdSec = 3.0f;   // listen on this long after it ended
    float staticSec = 60.0f; // on air longer than this without a pause: steady, skipped (0 = off)
    std::string claimedVfo;  // VFO the scanner tunes; auto tune pauses on it
    int resumeMode = RESUME_TIME;
    double leftFreq = 0;
    double scannerTuned = 0;        // frequency the scanner tuned to at the last tick
    double lastHeardFreq = 0;       // for Stop: the signal heard last
    std::chrono::time_point<std::chrono::high_resolution_clock> lastHeardTime;            // signal just left: skipped until the pass wraps
    float level = -50.0;
    bool recordEnabled = false;
    bool recording = false;
    bool receiving = false;
    bool tuning = false;
    bool scanUp = true;
    bool reverseLock = false;
    bool autoLevelPending = false;
    std::string statusMsg;          // why the scan did not start / ended
    float measured = -150.0f;       // level on the current channel (menu readout)
    float noiseFloor = -150.0f;     // from the auto level at start
    bool squelchTaken = false;      // radio squelch driven by the scanner
    bool userSquelch = false;       // the user changed the radio squelch: hands off
    int gateDemod = -1;             // demodulator the squelch was last set for
    bool gateOpen = false;
    int savedSqMode = RADIO_SQUELCH_OFF;
    float savedSqLevel = SQUELCH_OPEN;  // set the level from the noise at the next FFT
    bool listMode = false;          // scanning the activity list instead of the band
    std::vector<double> listFreqs;  // snapshot of the list being scanned, sorted
    int listIdx = 0;
    std::vector<Activity> activity; // temporary: RAM only, empty after a restart
    std::vector<double> blacklist;
    std::chrono::time_point<std::chrono::high_resolution_clock> lastSignalTime;
    std::chrono::time_point<std::chrono::high_resolution_clock> lastTuneTime;
    std::chrono::time_point<std::chrono::high_resolution_clock> receiveStartTime;
    std::thread workerThread;
    std::thread monitorThread;
    EventHandler<ImGui::WaterFall::FFTRedrawArgs> fftRedrawHandler;      // squelch by level while not scanning
    bool monitorRun = false;
    std::mutex scanMtx;
};

MOD_EXPORT void _INIT_() {
    json def = json({});
    config.setPath(core::args["root"].s() + "/scanner_config.json");
    config.load(def);
    config.enableAutoSave();
}

MOD_EXPORT ModuleManager::Instance* _CREATE_INSTANCE_(std::string name) {
    return new ScannerModule(name);
}

MOD_EXPORT void _DELETE_INSTANCE_(void* instance) {
    delete (ScannerModule*)instance;
}

MOD_EXPORT void _END_() {
    config.disableAutoSave();
    config.save();
}
