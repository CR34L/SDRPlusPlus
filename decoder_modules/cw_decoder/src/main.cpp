#include <imgui.h>
#include <imgui_internal.h>
#include <config.h>
#include <core.h>
#include <gui/gui.h>
#include <gui/style.h>
#include <signal_path/signal_path.h>
#include <module.h>
#include <dsp/sink/handler_sink.h>
#include <utils/flog.h>
#include <atomic>
#include <chrono>
#include <ctime>
#include <fstream>
#include <mutex>
#include <decoder_probe.h>
#include "cw_dsp.h"

#define CONCAT(a, b) ((std::string(a) + b).c_str())

SDRPP_MOD_INFO{
    /* Name:            */ "cw_decoder",
    /* Description:     */ "Morse code (CW) decoder",
    /* Author:          */ "CR34L",
    /* Version:         */ 0, 1, 0,
    /* Max instances    */ -1
};

ConfigManager config;

#define CW_SAMPLERATE   12000.0
#define CW_BANDWIDTH    3000.0 // CW: carrier search +-1400 Hz
#define CW_AM_BANDWIDTH 6000.0 // AM tone: carrier + sidebands of a 1020 Hz ident
#define CW_MAX_TEXT     16000

static const double CW_FILTER_BWS[] = { 0.0, 50.0, 100.0, 150.0, 200.0, 300.0, 500.0 };
static const char* CW_FILTER_TXT = "Auto\0" "50 Hz\0" "100 Hz\0" "150 Hz\0" "200 Hz\0" "300 Hz\0" "500 Hz\0";

class CWDecoderModule : public ModuleManager::Instance {
public:
    CWDecoderModule(std::string name) {
        this->name = name;

        std::string safe;
        for (char c : name) { safe += (isalnum((unsigned char)c) || c == '-' || c == '_') ? c : '_'; }
        logPath = core::args["root"].s() + "/cw_log_" + safe + ".txt";

        config.acquire();
        if (!config.conf.contains(name)) { config.conf[name] = json::object(); }
        json& c = config.conf[name];
        if (c.contains("autoWpm")) { opts.autoWpm = c["autoWpm"]; }
        if (c.contains("wpm")) { opts.manualWpm = c["wpm"]; }
        if (c.contains("filterBw")) { opts.filterBw = c["filterBw"]; }
        if (c.contains("autoFreq")) { opts.autoFreq = c["autoFreq"]; }
        if (c.contains("freq")) { opts.manualFreq = c["freq"]; }
        if (c.contains("amTone")) { opts.amTone = c["amTone"]; }
        if (c.contains("sensitivity")) { opts.sensitivity = c["sensitivity"]; }
        if (c.contains("log")) { logEnabled = c["log"]; }
        config.release(true);
        opts.searchHz = 1400.0;
        for (int i = 0; i < (int)(sizeof(CW_FILTER_BWS) / sizeof(double)); i++) {
            if (CW_FILTER_BWS[i] == opts.filterBw) { filterIdx = i; }
        }
        opts.filterBw = CW_FILTER_BWS[filterIdx];

        amShown = opts.amTone;
        dec.init(CW_SAMPLERATE, opts);
        dec.onText = [this](const std::string& s) { textHandler(s); };
        dec.onIdle = [this]() { idleHandler(); };

        double bw = opts.amTone ? CW_AM_BANDWIDTH : CW_BANDWIDTH;
        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, 0, bw, CW_SAMPLERATE, bw, bw, true);
        vfo->setSnapInterval(10);
        sink.init(vfo->output, sinkHandler, this);
        sink.start();

        gui::menu.registerEntry(name, menuHandler, this, this);
        core::modComManager.registerInterface("cw_decoder", name, moduleInterfaceHandler, this);
    }

    ~CWDecoderModule() {
        core::modComManager.unregisterInterface(name);
        gui::menu.removeEntry(name);
        if (enabled) {
            sink.stop();
            sigpath::vfoManager.deleteVFO(vfo);
        }
        std::lock_guard<std::mutex> lck(mtx);
        flushLogLine();
        if (logFile.is_open()) { logFile.close(); }
    }

    void postInit() {}

    void enable() {
        if (enabled) { return; }
        double wbw = gui::waterfall.getBandwidth();
        double bw = opts.amTone ? CW_AM_BANDWIDTH : CW_BANDWIDTH;
        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, std::clamp<double>(0, -wbw / 2.0, wbw / 2.0), bw, CW_SAMPLERATE, bw, bw, true);
        vfo->setSnapInterval(10);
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
        keyDown = false;
    }

    bool isEnabled() {
        return enabled;
    }

private:
    static void sinkHandler(dsp::complex_t* data, int count, void* ctx) {
        CWDecoderModule* _this = (CWDecoderModule*)ctx;
        if (_this->optsChanged.exchange(false)) {
            std::lock_guard<std::mutex> lck(_this->optMtx);
            _this->dec.setOptions(_this->opts);
        }
        if (_this->resetRequested.exchange(false)) { _this->dec.reset(); }

        // dsp::complex_t is layout compatible with std::complex<float> (re, im)
        _this->dec.process((const std::complex<float>*)data, (size_t)count);

        _this->wpm = (float)_this->dec.wpm();
        _this->speedLocked = _this->dec.speedLocked();
        _this->freq = (float)_this->dec.freq();
        _this->carrier = _this->dec.carrierLocked();
        _this->keyDown = _this->dec.keyDown();
        _this->snr = _this->dec.snrDb();
        _this->filterBw = (float)_this->dec.filterBw();
        std::lock_guard<std::mutex> lck(_this->probeMtx);
        _this->probeStats = _this->dec.stats();
    }

    static std::string timeString(const char* fmt) {
        time_t now = time(NULL);
        tm ltm;
        localtime_r(&now, &ltm);
        char tbuf[32];
        strftime(tbuf, sizeof(tbuf), fmt, &ltm);
        return tbuf;
    }

    // DSP thread: a decoded character, prosign or word gap
    void textHandler(const std::string& s) {
        if (s != " " && s != "*") {
            lastCharMs = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
        }
        std::lock_guard<std::mutex> lck(mtx);
        if (s == " " && (text.empty() || text.back() == ' ' || text.back() == '\n')) { return; }
        text += s;
        if (text.size() > CW_MAX_TEXT) {
            size_t cut = text.find('\n', text.size() - CW_MAX_TEXT * 3 / 4);
            if (cut == std::string::npos) { cut = text.find(' ', text.size() - CW_MAX_TEXT * 3 / 4); }
            text.erase(0, cut == std::string::npos ? text.size() - CW_MAX_TEXT * 3 / 4 : cut + 1);
        }
        if (logEnabled) {
            logLine += s;
            if (logLine.size() > 200) { flushLogLine(); }
        }
    }

    // DSP thread: transmission paused -> new line
    void idleHandler() {
        std::lock_guard<std::mutex> lck(mtx);
        while (!text.empty() && text.back() == ' ') { text.pop_back(); }
        if (!text.empty() && text.back() != '\n') { text += '\n'; }
        flushLogLine();
    }

    // mtx must be held
    void flushLogLine() {
        while (!logLine.empty() && logLine.back() == ' ') { logLine.pop_back(); }
        if (logLine.empty()) { return; }
        if (!logFile.is_open()) { logFile.open(logPath, std::ios::app); }
        if (logFile.is_open()) {
            char buf[64];
            snprintf(buf, sizeof(buf), " %.0f WPM %+.0f Hz: ", (double)wpm.load(), (double)freq.load());
            logFile << timeString("%Y-%m-%d %H:%M:%S") << buf << logLine << "\n";
            logFile.flush();
        }
        logLine.clear();
    }

    // Decoder probe interface (decoder_probe.h), used by Signal Analysis
    static void moduleInterfaceHandler(int code, void* in, void* out, void* ctx) {
        CWDecoderModule* _this = (CWDecoderModule*)ctx;
        if (code == DECODER_PROBE_CMD_GET_INFO && out) {
            DecoderProbeInfo* info = (DecoderProbeInfo*)out;
            info->version = DECODER_PROBE_VERSION;
            info->system = "Morse code (CW)";
            info->modulations = "CW|OOK/ASK|AM (analog)";
            info->symbolRate = 0;
            info->bandwidth = 500;
            info->bands = "";
            info->settleMs = 4000;
            info->modes = "";
        }
        else if (code == DECODER_PROBE_CMD_GET_STATUS && out) {
            DecoderProbeStatus* ps = (DecoderProbeStatus*)out;
            cwdsp::Stats st;
            {
                std::lock_guard<std::mutex> lck(_this->probeMtx);
                st = _this->probeStats;
            }
            const int64_t nowMs = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
            const bool recent = _this->lastCharMs > 0 && nowMs - _this->lastCharMs < 15000;
            const bool am = _this->amShown;
            ps->version = DECODER_PROBE_VERSION;
            ps->synced = _this->enabled && recent && cwdsp::plausible(st);
            ps->confidence = cwdsp::confidence(st);
            ps->framesOk = (uint32_t)st.chars;
            ps->framesBad = (uint32_t)st.bad;
            snprintf(ps->mode, sizeof(ps->mode), "%s", am ? "MCW" : "CW");
            if (st.chars + st.bad > 0) {
                snprintf(ps->detail, sizeof(ps->detail), "%.0f WPM, %s %+.0f Hz, %d chars", (double)_this->wpm.load(),
                         am ? "tone" : "pitch", (double)_this->freq.load(), st.chars);
            }
            else { ps->detail[0] = 0; }
        }
        else if (code == DECODER_PROBE_CMD_RESET_STATUS) {
            _this->lastCharMs = 0;
            {
                std::lock_guard<std::mutex> lck(_this->probeMtx);
                _this->probeStats = cwdsp::Stats();
            }
            _this->resetRequested = true; // decoder (carrier lock, speed, counters) is reset in the DSP thread
        }
        // DECODER_PROBE_CMD_SET_MODE: no modes, ignored
    }

    void applyOptions() {
        {
            std::lock_guard<std::mutex> lck(optMtx);
            config.acquire();
            json& c = config.conf[name];
            c["autoWpm"] = opts.autoWpm;
            c["wpm"] = opts.manualWpm;
            c["filterBw"] = opts.filterBw;
            c["autoFreq"] = opts.autoFreq;
            c["freq"] = opts.manualFreq;
            c["amTone"] = opts.amTone;
            c["sensitivity"] = opts.sensitivity;
            config.release(true);
        }
        optsChanged = true;
    }

    // Read-only multi-line text with word wrap (ImGui 1.87 has no wrapping InputTextMultiline): the text is
    // wrapped by hand and shown at full height inside a scrolling child, which follows new text at the bottom.
    void drawText() {
        std::string snapshot;
        {
            std::lock_guard<std::mutex> lck(mtx);
            snapshot = text;
        }
        const float h = 180.0f * style::uiScale;
        ImGui::BeginChild(CONCAT("##cw_text_child_", name), ImVec2(0, h), true);
        const bool atBottom = ImGui::GetScrollY() >= ImGui::GetScrollMaxY() - 2.0f;
        const float wrapW = ImGui::GetContentRegionAvail().x - ImGui::GetStyle().FramePadding.x * 2.0f - 4.0f;
        ImFont* font = ImGui::GetFont();
        const float fsz = ImGui::GetFontSize();
        wrapped.clear();
        int lines = 1;
        const char* p = snapshot.c_str();
        const char* end = p + snapshot.size();
        while (p < end) {
            const char* nl = (const char*)memchr(p, '\n', end - p);
            const char* lineEnd = nl ? nl : end;
            const char* s = p;
            while (s < lineEnd) {
                const char* w = font->CalcWordWrapPositionA(fsz / font->FontSize, s, lineEnd, std::max(10.0f, wrapW));
                if (w == s) { w = s + 1; }
                wrapped.insert(wrapped.end(), s, w);
                s = w;
                while (s < lineEnd && *s == ' ') { s++; }
                if (s < lineEnd) {
                    wrapped.push_back('\n');
                    lines++;
                }
            }
            if (nl) {
                wrapped.push_back('\n');
                lines++;
            }
            p = nl ? nl + 1 : end;
        }
        wrapped.push_back(0);
        const float th = lines * ImGui::GetTextLineHeight() + ImGui::GetStyle().FramePadding.y * 2.0f + 2.0f;
        ImGui::PushStyleColor(ImGuiCol_FrameBg, ImVec4(0, 0, 0, 0));
        ImGui::InputTextMultiline(CONCAT("##cw_text_", name), wrapped.data(), wrapped.size(), ImVec2(-FLT_MIN, std::max(th, h - 8.0f)),
                                  ImGuiInputTextFlags_ReadOnly | ImGuiInputTextFlags_NoHorizontalScroll);
        ImGui::PopStyleColor();
        if (atBottom && snapshot.size() != lastShownSize) { ImGui::SetScrollHereY(1.0f); }
        lastShownSize = snapshot.size();
        ImGui::EndChild();
    }

    static void menuHandler(void* ctx) {
        CWDecoderModule* _this = (CWDecoderModule*)ctx;
        const float avail = ImGui::GetContentRegionAvail().x;

        if (!_this->enabled) { style::beginDisabled(); }

        _this->drawText();

        const float btnW = (avail - ImGui::GetStyle().ItemSpacing.x) / 2.0f;
        if (ImGui::Button(CONCAT("Copy##cw_copy_", _this->name), ImVec2(btnW, 0))) {
            std::lock_guard<std::mutex> lck(_this->mtx);
            ImGui::SetClipboardText(_this->text.c_str());
        }
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Copy all decoded text (or select text and press Ctrl/Cmd+C)\nGesamten Text kopieren (oder markieren und Strg/Cmd+C)"); }
        ImGui::SameLine();
        if (ImGui::Button(CONCAT("Clear##cw_clear_", _this->name), ImVec2(btnW, 0))) {
            std::lock_guard<std::mutex> lck(_this->mtx);
            _this->text.clear();
        }

        // Status: key LED, speed, offset, level
        {
            ImDrawList* dl = ImGui::GetWindowDrawList();
            const float r = ImGui::GetTextLineHeight() * 0.35f;
            ImVec2 pos = ImGui::GetCursorScreenPos();
            ImVec2 c(pos.x + r + 1.0f, pos.y + ImGui::GetTextLineHeight() * 0.5f);
            const bool kd = _this->enabled && _this->keyDown;
            dl->AddCircleFilled(c, r, kd ? IM_COL32(255, 190, 40, 255) : IM_COL32(70, 70, 70, 255));
            ImGui::Dummy(ImVec2(2.0f * r + 4.0f, ImGui::GetTextLineHeight()));
            if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Key down\nTaste gedr\xC3\xBC" "ckt"); }
            ImGui::SameLine();
            const bool am = _this->amShown;
            if (!_this->enabled || !_this->carrier) { ImGui::TextUnformatted(am ? "No tone" : "No carrier"); }
            else {
                ImGui::Text("%s%.0f WPM  %s %+.0f Hz  BW %.0f Hz", _this->speedLocked ? "" : "~", (double)_this->wpm.load(),
                            am ? "Tone" : "Offset", (double)_this->freq.load(), (double)_this->filterBw.load());
            }
            float snr = _this->enabled ? _this->snr.load() : 0.0f;
            char ov[32];
            snprintf(ov, sizeof(ov), "SNR %.0f dB", snr);
            ImGui::ProgressBar(std::max(0.0f, std::min(1.0f, snr / 40.0f)), ImVec2(-FLT_MIN, 0), ov);
            if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Signal level over the noise floor in the filter bandwidth\nSignalpegel \xC3\xBC" "ber dem Rauschen in der Filterbandbreite"); }
        }

        bool changed = false;
        {
            std::lock_guard<std::mutex> lck(_this->optMtx);
            cwdsp::Options& o = _this->opts;

            changed |= ImGui::Checkbox(CONCAT("Auto WPM##cw_autowpm_", _this->name), &o.autoWpm);
            if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Measure the speed continuously (5-60 WPM)\nGeschwindigkeit laufend messen (5-60 WPM)"); }
            ImGui::SameLine();
            if (o.autoWpm) { style::beginDisabled(); }
            float w = (float)o.manualWpm;
            ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
            if (ImGui::SliderFloat(CONCAT("##cw_wpm_", _this->name), &w, 5.0f, 60.0f, "%.0f WPM")) {
                o.manualWpm = std::round(w);
                changed = true;
            }
            if (o.autoWpm) { style::endDisabled(); }

            changed |= ImGui::Checkbox(CONCAT("Auto offset##cw_autofreq_", _this->name), &o.autoFreq);
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip("Find and track the strongest keyed carrier (AM: tone 300-1500 Hz)\n"
                                  "St\xC3\xA4rksten getasteten Tr\xC3\xA4ger suchen und verfolgen (AM: Ton 300-1500 Hz)");
            }
            ImGui::SameLine();
            if (o.autoFreq) { style::beginDisabled(); }
            float f = (float)o.manualFreq;
            ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
            const float fmin = o.amTone ? 300.0f : -1400.0f, fmax = o.amTone ? 1500.0f : 1400.0f;
            if (ImGui::SliderFloat(CONCAT("##cw_freq_", _this->name), &f, fmin, fmax, o.amTone ? "Tone %.0f Hz" : "Offset %+.0f Hz")) {
                o.manualFreq = std::round(f);
                changed = true;
            }
            if (o.autoFreq) { style::endDisabled(); }

            ImGui::LeftLabel("Filter");
            ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
            if (ImGui::Combo(CONCAT("##cw_filter_", _this->name), &_this->filterIdx, CW_FILTER_TXT)) {
                o.filterBw = CW_FILTER_BWS[_this->filterIdx];
                changed = true;
            }
            if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Narrow filter around the carrier. Auto: from the speed (50-300 Hz)\nSchmales Filter um den Tr\xC3\xA4ger. Auto: nach Geschwindigkeit (50-300 Hz)"); }

            ImGui::LeftLabel("Sensitivity");
            ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
            changed |= ImGui::SliderFloat(CONCAT("##cw_sens_", _this->name), &o.sensitivity, 0.0f, 1.0f, "%.2f");
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip("Threshold over the noise floor: higher = weaker signals, more false marks\n"
                                  "Schwelle \xC3\xBC" "ber dem Rauschen: h\xC3\xB6her = schw\xC3\xA4" "chere Signale, mehr Fehlzeichen");
            }

            if (ImGui::Checkbox(CONCAT("AM tone (MCW)##cw_am_", _this->name), &o.amTone)) {
                changed = true;
                o.manualFreq = o.amTone ? 1020.0 : 0.0;
                if (_this->enabled && _this->vfo) {
                    double bw = o.amTone ? CW_AM_BANDWIDTH : CW_BANDWIDTH;
                    _this->vfo->setBandwidthLimits(bw, bw, true);
                    _this->vfo->setBandwidth(bw);
                }
            }
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip("AM demodulation, then the keyed audio tone (VOR/NDB idents, MCW)\n"
                                  "AM-Demodulation, dann der getastete NF-Ton (VOR/NDB-Kennungen, MCW)");
            }
            _this->amShown = o.amTone;
        }
        if (changed) { _this->applyOptions(); }

        if (ImGui::Checkbox(CONCAT("Log to file##cw_log_", _this->name), &_this->logEnabled)) {
            {
                std::lock_guard<std::mutex> lck(_this->mtx);
                if (!_this->logEnabled) {
                    _this->logLine.clear();
                    if (_this->logFile.is_open()) { _this->logFile.close(); }
                }
            }
            config.acquire();
            config.conf[_this->name]["log"] = _this->logEnabled;
            config.release(true);
        }
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip("%s", _this->logPath.c_str()); }

        if (!_this->enabled) { style::endDisabled(); }
    }

    std::string name;
    bool enabled = true;

    VFOManager::VFO* vfo = NULL;
    dsp::sink::Handler<dsp::complex_t> sink;
    cwdsp::Decoder dec;
    std::atomic<bool> resetRequested{ false };

    std::mutex optMtx; // guards opts
    cwdsp::Options opts;
    std::atomic<bool> optsChanged{ false };
    int filterIdx = 0;
    std::atomic<bool> amShown{ false };

    // Status from the DSP thread
    std::atomic<float> wpm{ 20.0f }, freq{ 0.0f }, snr{ 0.0f }, filterBw{ 0.0f };
    std::atomic<bool> speedLocked{ false }, carrier{ false }, keyDown{ false };

    // Decoder probe state since the last DECODER_PROBE_CMD_RESET_STATUS
    std::mutex probeMtx; // guards probeStats
    cwdsp::Stats probeStats;
    std::atomic<int64_t> lastCharMs{ 0 };

    std::mutex mtx; // guards text, logLine, logFile
    std::string text;
    std::vector<char> wrapped; // GUI thread only
    size_t lastShownSize = 0;

    bool logEnabled = false;
    std::string logPath;
    std::ofstream logFile;
    std::string logLine;
};

MOD_EXPORT void _INIT_() {
    json def = json({});
    config.setPath(core::args["root"].s() + "/cw_decoder_config.json");
    config.load(def);
    config.enableAutoSave();
}

MOD_EXPORT ModuleManager::Instance* _CREATE_INSTANCE_(std::string name) {
    return new CWDecoderModule(name);
}

MOD_EXPORT void _DELETE_INSTANCE_(void* instance) {
    delete (CWDecoderModule*)instance;
}

MOD_EXPORT void _END_() {
    config.disableAutoSave();
    config.save();
}
