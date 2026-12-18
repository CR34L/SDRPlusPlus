#pragma once
#include <string>
#include <vector>
#include <deque>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <cstdio>
#include <decoder_probe.h>
#include "digital_analyzer.h"

// "Identify": try every decoder that could fit a signal until one of them
// synchronises. The classifier's result (modulation, symbol rate, width) and the
// frequency rank the decoders; unmatched ones are tried last, not skipped. For
// each one its VFO is put onto the signal (the SDR is not retuned), its counters
// are reset, every mode it offers is tried, and after its settle time the probe
// status decides. Bursty signals: when nothing synchronised while the signal was
// off air, the job waits for the signal to come back and tries again, until a
// timeout. Every decoder VFO / enable state that was changed is restored, except
// (optionally) the one that identified the signal.
//
// Non-blocking: step() is called every UI frame; all access to the rest of the
// program goes through Backend, so the logic can be tested without SDR++.
// Results carry metadata only (decoder detail strings), never contents.
namespace identify {
    struct DecoderDesc {
        std::string inst;          // module instance name (its probe interface)
        std::string vfo;           // its VFO name (usually the instance name)
        std::string system, modulations, bands, modes;
        double symbolRate = 0, bandwidth = 0;
        int settleMs = 2000;
    };

    class Backend {
    public:
        virtual ~Backend() {}
        virtual std::vector<DecoderDesc> decoders() = 0;
        virtual bool isEnabled(const std::string& inst) = 0;
        virtual void setEnabled(const std::string& inst, bool on) = 0;
        virtual bool vfoExists(const std::string& vfo) = 0;
        virtual double getVfoOffset(const std::string& vfo) = 0;           // as stored (for restoring)
        virtual void setVfoOffset(const std::string& vfo, double off) = 0;  // restore
        virtual void tuneVfo(const std::string& vfo, double freq) = 0;      // centre it on freq
        virtual void reset(const std::string& inst) = 0;
        virtual void setMode(const std::string& inst, const std::string& mode) = 0;
        virtual bool status(const std::string& inst, DecoderProbeStatus& st) = 0;
        virtual bool onAir(double freq, double width) = 0;
        // analog: set a radio demodulator (signal_analyzer mode id) on the signal;
        // returns the radio's name, empty = none
        virtual std::string analog(int mode, double freq, double width) = 0;
        virtual double now() = 0;  // seconds
        // the user switched this decoder off for Signal Analysis: never used
        virtual bool allowed(const std::string& inst) { (void)inst; return true; }
    };

    // ---------------------------------------------------------------- ranking

    inline std::string lower(std::string s) {
        for (auto& c : s) { c = (char)tolower((unsigned char)c); }
        return s;
    }

    inline std::vector<std::string> splitList(const std::string& s, char sep = ',') {
        std::vector<std::string> out;
        size_t p = 0;
        while (p <= s.size()) {
            size_t q = s.find(sep, p);
            if (q == std::string::npos) { q = s.size(); }
            std::string t = s.substr(p, q - p);
            while (!t.empty() && t.front() == ' ') { t.erase(t.begin()); }
            while (!t.empty() && t.back() == ' ') { t.pop_back(); }
            if (!t.empty()) { out.push_back(t); }
            p = q + 1;
        }
        return out;
    }

    // modulation families as decoders name them
    inline std::string family(const std::string& m) {
        const std::string l = lower(m);
        if (l.find("pi/4") != std::string::npos || l.find("dqpsk") != std::string::npos || l.find("cqpsk") != std::string::npos) { return "pi4"; }
        if (l.find("4fsk") != std::string::npos || l.find("c4fm") != std::string::npos) { return "4fsk"; }
        if (l.find("afsk") != std::string::npos) { return "afsk"; }
        if (l.find("ook") != std::string::npos || l.find("ask") != std::string::npos || l.find("ppm") != std::string::npos) { return "ook"; }
        if (l.find("gmsk") != std::string::npos || l.find("gfsk") != std::string::npos || l.find("2fsk") != std::string::npos || l == "fsk" || l.find("msk") != std::string::npos) { return "fsk"; }
        if (l.find("oqpsk") != std::string::npos || l.find("qpsk") != std::string::npos) { return "qpsk"; }
        if (l.find("bpsk") != std::string::npos) { return "bpsk"; }
        if (l.find("8psk") != std::string::npos) { return "8psk"; }
        if (l.find("qam") != std::string::npos) { return "qam"; }
        if (l.find("ofdm") != std::string::npos) { return "ofdm"; }
        if (l.find("fm") != std::string::npos) { return "fm"; }
        return l;
    }

    // "380-470 MHz, 136-174 MHz" -> frequency ranges in Hz
    inline bool inBands(const std::string& bands, double f) {
        if (f <= 0) { return false; }
        for (const std::string& part : splitList(bands)) {
            double a = 0, b = 0;
            char unit[8] = "";
            if (sscanf(part.c_str(), "%lf-%lf %7s", &a, &b, unit) >= 2) {
                const std::string u = lower(unit);
                const double m = u == "ghz" ? 1e9 : u == "khz" ? 1e3 : u == "hz" ? 1 : 1e6;
                if (f >= a * m && f <= b * m) { return true; }
            }
        }
        return false;
    }

    struct Ranked {
        DecoderDesc dec;
        float score = 0;
        std::string why;
    };

    // all decoders, best fitting first
    inline std::vector<Ranked> rank(const std::vector<DecoderDesc>& decs, const digital_analyzer::Result& cls, double freq) {
        std::vector<Ranked> out;
        const std::string fam = cls.modulation.empty() ? "" : family(cls.modulation);
        for (const auto& d : decs) {
            Ranked r;
            r.dec = d;
            bool modOk = false;
            for (const std::string& m : splitList(d.modulations)) { modOk |= !fam.empty() && family(m) == fam; }
            if (modOk) { r.score += 4; r.why += "modulation "; }
            if (cls.symbolRate > 0 && d.symbolRate > 0 && fabs(cls.symbolRate - d.symbolRate) < 0.03 * d.symbolRate) { r.score += 3; r.why += "rate "; }
            // the system table named this decoder's system
            if (!cls.systems.empty() && !d.system.empty()) {
                const std::string sys = lower(cls.systems);
                for (const std::string& s : splitList(d.system, '/')) {
                    if (s.size() >= 3 && sys.find(lower(s)) != std::string::npos) { r.score += 3; r.why += "system "; break; }
                }
            }
            if (cls.bandwidth > 0 && d.bandwidth > 0 && cls.bandwidth < 1.6 * d.bandwidth && cls.bandwidth > 0.2 * d.bandwidth) { r.score += 1; r.why += "width "; }
            if (inBands(d.bands, freq)) { r.score += 1; r.why += "band "; }
            out.push_back(r);
        }
        std::stable_sort(out.begin(), out.end(), [](const Ranked& a, const Ranked& b) { return a.score > b.score; });
        return out;
    }

    // ---------------------------------------------------------------- jobs

    struct Attempt {
        std::string inst, system, mode;
        bool done = false, success = false, sawAir = false;
        DecoderProbeStatus st{};
        std::string line;  // one-line result
    };

    enum State { QUEUED, CLASSIFY, PROBING, WAITING, DONE, STOPPED };

    struct Job {
        int id = 0;
        std::string origin;          // "VFO", "capture #12", "on air"
        double freq = 0, width = 0;
        int captureId = -1;
        State state = QUEUED;
        digital_analyzer::Result cls;
        bool haveCls = false;
        double tCreated = 0, tClassifyUntil = 0, tStepStart = 0, tDeadline = 0;
        std::vector<Ranked> cands;
        size_t ci = 0, mi = 0;
        std::vector<std::string> modes;  // of the current candidate
        int phase = 0;                   // 0 setup, 1 waiting for its VFO, 2 listening
        double settle = 2;
        int rounds = 0;
        std::vector<Attempt> attempts;
        std::vector<size_t> live;        // attempts of the current parallel round (indexes)
        std::vector<std::string> liveModes;
        std::string verdict;             // final answer
        std::string evidence;
        float confidence = 0;
        bool identified = false;
        std::string current;             // what it is doing right now
        std::string winner;              // instance that identified it
    };

    class Engine {
    public:
        bool keepDecoder = true;  // leave the identifying decoder on the signal
        double timeoutSec = 120;  // keep trying bursty signals this long
        double classifyWaitSec = 4;

        int add(const std::string& origin, double freq, double width, int captureId, const digital_analyzer::Result* cls, double now) {
            Job j;
            j.id = nextId++;
            j.origin = origin;
            j.freq = freq;
            j.width = width;
            j.captureId = captureId;
            j.tCreated = now;
            if (cls && cls->valid) {
                j.cls = *cls;
                j.cls.constellation.clear();
                j.cls.fskHist.clear();
                j.haveCls = true;
            }
            j.state = QUEUED;
            jobs.push_back(j);
            return j.id;
        }

        // a classification arrived for a job that was waiting for one
        void setClassification(int id, const digital_analyzer::Result& r) {
            for (auto& j : jobs) {
                if (j.id == id && !j.haveCls) {
                    j.cls = r;
                    j.cls.constellation.clear();
                    j.cls.fskHist.clear();
                    j.haveCls = true;
                }
            }
        }

        void stop(Backend& be, int id) {
            for (auto& j : jobs) {
                if (j.id != id) { continue; }
                if (j.state == PROBING || j.state == WAITING) { restoreAll(be, nullptr); }
                if (j.state != DONE) {
                    j.state = STOPPED;
                    j.current = "stopped";
                }
            }
        }
        void remove(Backend& be, int id) {
            stop(be, id);
            jobs.erase(std::remove_if(jobs.begin(), jobs.end(), [&](const Job& j) { return j.id == id; }), jobs.end());
        }
        // stop everything, restore every change (module disabled, shutdown)
        void abortAll(Backend& be) {
            for (auto& j : jobs) {
                if (j.state != DONE && j.state != STOPPED) {
                    j.state = STOPPED;
                    j.current = "stopped";
                }
            }
            restoreAll(be, nullptr);
        }

        const std::deque<Job>& list() const { return jobs; }
        bool busy() const {
            for (auto& j : jobs) { if (j.state != DONE && j.state != STOPPED) { return true; } }
            return false;
        }

        // one non-blocking step; call every frame
        void step(Backend& be) {
            const double now = be.now();
            Job* j = nullptr;
            for (auto& x : jobs) {
                if (x.state != DONE && x.state != STOPPED) { j = &x; break; }
            }
            if (!j) { return; }
            switch (j->state) {
            case QUEUED:
                j->state = CLASSIFY;
                j->tClassifyUntil = now + classifyWaitSec;
                j->tDeadline = now + timeoutSec;
                j->current = "classifying";
                // fall through
            case CLASSIFY:
                if (!j->haveCls && now < j->tClassifyUntil) { return; }
                startRound(be, *j, now);
                return;
            case WAITING:
                if (now > j->tDeadline) { finish(be, *j, false); return; }
                if (be.onAir(j->freq, j->width)) {
                    j->current = "signal back, trying again";
                    startRound(be, *j, now);
                }
                return;
            case PROBING:
                probe(be, *j, now);
                return;
            default:
                return;
            }
        }

    private:
        struct Saved {
            std::string inst, vfo;
            bool wasEnabled = true, hadVfo = false;
            double offset = 0;
        };
        std::deque<Job> jobs;
        std::vector<Saved> saved;
        int nextId = 1;

        void startRound(Backend& be, Job& j, double now) {
            j.rounds++;
            // analog voice: a demodulator, not a decoder
            const std::string& m = j.cls.modulation;
            if (j.haveCls && (m == "FM (analog)" || m == "AM (analog)") && j.cls.confidence >= 0.4f) {
                const int mode = m == "AM (analog)" ? 2 : (j.width > 80e3 ? 1 : 0);
                const std::string radio = be.analog(mode, j.freq, j.width);
                j.verdict = std::string("Analog ") + (mode == 2 ? "AM" : mode == 1 ? "WFM" : "NFM");
                j.confidence = j.cls.confidence;
                j.evidence = "Classifier: " + m + (radio.empty() ? " (no radio to switch)" : ", demodulator set on " + radio);
                j.identified = true;
                j.state = DONE;
                j.current = "done";
                return;
            }
            std::vector<DecoderDesc> all;
            for (auto& d : be.decoders()) {
                if (!be.allowed(d.inst)) { continue; }
                // wideband decoders (ADS-B, DAB ...) only inside their own band
                if (d.bandwidth > 500e3 && !inBands(d.bands, j.freq) && d.bands.find('-') != std::string::npos) { continue; }
                all.push_back(d);
            }
            std::vector<Ranked> r = rank(all, j.cls, j.freq);
            if (j.rounds > 1) {
                // later rounds: decoders that had the signal on air and failed go last
                std::stable_sort(r.begin(), r.end(), [&](const Ranked& a, const Ranked& b) { return triedOnAir(j, a.dec.inst) < triedOnAir(j, b.dec.inst); });
            }
            j.cands = r;
            j.ci = 0;
            j.mi = 0;
            j.phase = 0;
            if (j.cands.empty()) {
                j.verdict = "No decoder with a probe interface loaded";
                finish(be, j, false);
                return;
            }
            j.state = PROBING;
            (void)now;
        }

        static bool triedOnAir(const Job& j, const std::string& inst) {
            for (auto& a : j.attempts) { if (a.inst == inst && a.done && a.sawAir) { return true; } }
            return false;
        }

        Saved* savedFor(const std::string& inst) {
            for (auto& s : saved) { if (s.inst == inst) { return &s; } }
            return nullptr;
        }

        void restoreOne(Backend& be, const std::string& inst) {
            for (auto it = saved.begin(); it != saved.end(); ++it) {
                if (it->inst != inst) { continue; }
                if (!it->wasEnabled) { be.setEnabled(it->inst, false); }
                else if (it->hadVfo && be.vfoExists(it->vfo)) { be.setVfoOffset(it->vfo, it->offset); }
                saved.erase(it);
                return;
            }
        }

        void restoreAll(Backend& be, const std::string* keep) {
            std::vector<std::string> insts;
            for (auto& s : saved) { if (!keep || s.inst != *keep) { insts.push_back(s.inst); } }
            for (auto& i : insts) { restoreOne(be, i); }
            if (keep) {
                // the kept decoder stays where it is: forget its old state
                saved.erase(std::remove_if(saved.begin(), saved.end(), [&](const Saved& s) { return s.inst == *keep; }), saved.end());
            }
        }

        // all candidates at once: every decoder's VFO is put on the signal at the same
        // time and they listen in parallel (short signals are gone before a one by one
        // search reaches the right decoder). The first one that synchronises wins.
        // Multi-mode decoders use auto in the first round, then their modes in turn.
        void probe(Backend& be, Job& j, double now) {
            if (j.phase == 0) {
                for (auto& c : j.cands) {
                    const DecoderDesc& d = c.dec;
                    if (!savedFor(d.inst)) {
                        Saved sv;
                        sv.inst = d.inst;
                        sv.vfo = d.vfo;
                        sv.wasEnabled = be.isEnabled(d.inst);
                        sv.hadVfo = be.vfoExists(d.vfo);
                        sv.offset = sv.hadVfo ? be.getVfoOffset(d.vfo) : 0;
                        saved.push_back(sv);
                    }
                    if (!be.isEnabled(d.inst)) { be.setEnabled(d.inst, true); }
                }
                j.tStepStart = now;
                j.phase = 1;
                j.current = "starting " + std::to_string(j.cands.size()) + " decoders";
                return;
            }
            if (j.phase == 1) {
                // freshly enabled decoders create their VFOs; give them a second
                bool allThere = true;
                for (auto& c : j.cands) { allThere &= be.vfoExists(c.dec.vfo); }
                if (!allThere && now - j.tStepStart < 1.0) { return; }
                j.live.clear();
                j.liveModes.clear();
                double settle = 0.3;
                for (auto& c : j.cands) {
                    const DecoderDesc& d = c.dec;
                    Attempt a;
                    a.inst = d.inst;
                    a.system = d.system;
                    if (!be.vfoExists(d.vfo)) {
                        a.done = true;
                        a.line = d.inst + ": no VFO, skipped";
                        j.attempts.push_back(a);
                        continue;
                    }
                    std::vector<std::string> modes = { "" };
                    for (auto& m : splitList(d.modes)) { modes.push_back(m); }
                    a.mode = modes[(j.rounds - 1) % modes.size()];
                    be.tuneVfo(d.vfo, j.freq);
                    be.setMode(d.inst, a.mode);
                    be.reset(d.inst);
                    j.attempts.push_back(a);
                    j.live.push_back(j.attempts.size() - 1);
                    settle = std::max(settle, std::clamp(d.settleMs, 300, 15000) / 1000.0);
                }
                j.settle = settle;
                j.tStepStart = now;
                j.phase = 2;
                return;
            }
            // listening, all at once
            const bool air = be.onAir(j.freq, j.width);
            const double t = now - j.tStepStart;
            int open = 0;
            Attempt* winner = nullptr;
            const DecoderDesc* wdec = nullptr;
            float best = -1;
            for (size_t k : j.live) {
                Attempt& a = j.attempts[k];
                if (a.done) { continue; }
                const DecoderDesc* d = nullptr;
                for (auto& c : j.cands) { if (c.dec.inst == a.inst) { d = &c.dec; } }
                if (!d) { a.done = true; continue; }
                a.sawAir |= air;
                DecoderProbeStatus st{};
                const bool got = be.status(a.inst, st);
                if (got) { a.st = st; }
                const bool ok = got && ((st.synced && st.confidence >= 0.6f) || st.framesOk >= 2);
                const bool timeUp = t >= std::clamp(d->settleMs, 300, 15000) / 1000.0;
                if (ok || timeUp) {
                    a.done = true;
                    a.success = ok;
                    char b[256];
                    snprintf(b, sizeof(b), "%s%s: %s, %u ok / %u bad%s%s%s", a.inst.c_str(), a.mode.empty() ? "" : (" (" + a.mode + ")").c_str(),
                             !got ? "no status" : st.synced ? "synced" : "no sync", got ? st.framesOk : 0, got ? st.framesBad : 0,
                             st.detail[0] ? ", " : "", st.detail, a.sawAir ? "" : " [signal not on air]");
                    a.line = b;
                    const float sc = st.confidence + st.framesOk * 0.05f;
                    if (ok && sc > best) {
                        best = sc;
                        winner = &a;
                        wdec = d;
                    }
                    // a decoder that is finished goes back right away (frees its CPU)
                    if (!ok) { restoreOne(be, a.inst); }
                }
                else { open++; }
            }
            j.current = std::to_string(open) + " decoders listening (" + std::to_string((int)t) + " / " + std::to_string((int)j.settle) + " s)";
            if (winner) {
                for (size_t k : j.live) {
                    Attempt& a = j.attempts[k];
                    if (!a.done) {
                        a.done = true;
                        a.line = a.inst + ": stopped, another decoder synchronised";
                    }
                }
                const DecoderProbeStatus& st = winner->st;
                j.identified = true;
                j.verdict = st.mode[0] ? std::string(st.mode) : wdec->system;
                const float cdec = st.framesOk >= 2 ? std::max(0.8f, st.confidence) : st.confidence;
                const bool agree = j.haveCls && !j.cls.modulation.empty() && [&] {
                    for (auto& m : splitList(wdec->modulations)) { if (family(m) == family(j.cls.modulation)) { return true; } }
                    return false;
                }();
                j.confidence = std::min(1.0f, cdec * (agree ? 1.0f : 0.9f) + (agree ? 0.05f : 0.0f));
                j.evidence = "Decoder " + winner->line + (j.haveCls && !j.cls.modulation.empty() ? " | classifier: " + j.cls.modulation + (j.cls.symbolRate > 0 ? " " + std::to_string((int)j.cls.symbolRate) + " Bd" : "") : "");
                j.winner = wdec->inst;
                finish(be, j, true);
                return;
            }
            if (open > 0) { return; }
            // round over without success
            restoreAll(be, nullptr);
            bool missedAir = false;
            for (size_t k : j.live) { missedAir |= !j.attempts[k].sawAir; }
            if (now < j.tDeadline && (missedAir || j.rounds < 2)) {
                j.state = WAITING;
                j.current = missedAir ? "waiting for the signal to come back" : "waiting to try again";
                return;
            }
            finish(be, j, false);
        }

        void finish(Backend& be, Job& j, bool success) {
            if (success && keepDecoder) {
                const std::string keep = j.winner;
                restoreAll(be, &keep);
            }
            else { restoreAll(be, nullptr); }
            if (!success) {
                j.identified = false;
                if (j.verdict.empty()) { j.verdict = "Not identified"; }
                j.confidence = j.haveCls ? j.cls.confidence * 0.5f : 0;
                if (j.evidence.empty()) {
                    j.evidence = j.haveCls && !j.cls.modulation.empty() ? "No decoder synchronised; classifier: " + j.cls.modulation + (j.cls.systems.empty() ? "" : " (" + j.cls.systems + ")") : "No decoder synchronised";
                }
            }
            j.state = DONE;
            j.current = "done";
        }
    };
}
