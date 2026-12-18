#pragma once
#include <vector>
#include <deque>
#include <complex>
#include <string>
#include <mutex>
#include <thread>
#include <atomic>
#include <chrono>
#include <ctime>
#include <cstdio>
#include <cmath>
#include <algorithm>
#include <functional>
#include <future>
#include <fftw3.h>
#include <filesystem>
#include <map>
#include <json.hpp>
#include "digital_analyzer.h"
#include "proto_decoder.h"
#include "sync_detect.h"

// Records every burst that shows up anywhere in the received band, without tuning:
// the wideband IQ runs through a ring buffer (a few seconds), a fast FFT of its own
// watches every bin against a per-bin noise estimate, and when a signal has come and
// gone its stretch (with some lead-in) is cut out of the ring, mixed to 0 Hz and
// decimated. Each capture is written as cf32 (file name in rtl_433 style), classified
// with digital_analyzer and handed to rtl_433, which knows 250+ device protocols and
// analyses the pulses of unknown ones.
namespace burst_capture {
    typedef std::complex<float> cf;

    struct Capture {
        int id = 0;
        std::string time;          // local time of the start
        std::chrono::steady_clock::time_point seen;
        double tStart = 0, tEnd = 0;  // steady clock seconds (the waterfall's time base)
        double freq = 0;           // Hz
        double width = 0;          // occupied bandwidth, Hz
        double duration = 0;       // s, of the active part
        float snr = 0;             // peak above the noise, dB
        bool continuous = false;   // still on after the longest capture
        double fs = 0;             // sample rate of the file
        std::string file;          // cf32, signal at 0 Hz
        digital_analyzer::Result dig;
        std::string decoded;       // rtl_433 decodes, one per line
        std::string summary;       // short text for the list
        std::string analysis;      // rtl_433 pulse analysis
        std::string bits;          // bit codes found by rtl_433
        std::string guess;         // rtl_433's guess of the modulation
        std::string pdv;           // link to the pulse viewer at triq.org
        std::string kind;          // plain description when nothing else fits
        std::string flex;          // rtl_433's suggestion for a flex decoder (-X ...)
        std::string pulses;        // on/off pulse statistics
        bool pulsed = false;       // switched on and off (OOK)
        bool irregular = false;    // pulses without a pattern: interference or fragments
        float inbandSnr = 0;       // dB, signal band against the rest of the capture
        std::vector<float> envPlot;   // amplitude over time
        std::vector<float> freqPlot;  // instantaneous frequency (kHz) over time
        std::string offlineBy;        // system of the offline decoder that decoded it
        std::string offlineLabel;     // its short label (waterfall)
        std::string offlineTried;     // every offline decoder's result, one line each
    };

    // a decoder that runs on a recording (decoder_modules/*/src/offline.h)
    struct OfflineResult {
        bool synced = false;
        int framesOk = 0, framesBad = 0;
        std::string system, label, text;
    };
    struct OfflineDecoder {
        std::string id;      // module type, e.g. "acars_decoder"
        std::string system;  // shown name
        std::function<OfflineResult(const std::complex<float>*, size_t, double)> fn;
    };

    struct Settings {
        std::atomic<bool> on{ false };
        std::atomic<float> trigger{ 12.0f };   // dB above the noise of each bin
        std::atomic<int> keep{ 300 };          // captures kept (list and files)
        std::atomic<float> mergeHz{ 25000.0f }; // parts closer than this are one signal
                                               // (FSK tones, keying splatter)
    };

    inline double steadySec() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

    class Engine {
    public:
        Settings settings;
        std::function<double()> centerFreq;  // tuned centre of the IQ stream
        std::string dir;                      // where the files go
        std::string rtl433;                   // path of rtl_433, empty = none
        std::vector<OfflineDecoder> offline;  // set before start()
        std::function<bool(const std::string&)> offlineAllowed;  // user switch per decoder id

        ~Engine() { stop(); }

        void start() {
            if (running) { return; }
            // continue the numbering of files already there (else they get overwritten)
            std::error_code ec;
            for (auto& e : std::filesystem::directory_iterator(dir, ec)) {
                const std::string n = e.path().filename().string();
                if (n.rfind("cap", 0) == 0 && n.size() > 8) { nextId = std::max(nextId, atoi(n.c_str() + 3) + 1); }
            }
            running = true;
            detThread = std::thread(&Engine::detectLoop, this);
            procThread = std::thread(&Engine::processLoop, this);
        }

        void stop() {
            running = false;
            if (detThread.joinable()) { detThread.join(); }
            if (procThread.joinable()) { procThread.join(); }
        }

        // DSP thread: every IQ block of the front end
        void push(const std::complex<float>* d, int n, double fs) {
            if (!settings.on) {
                if (!ring.empty()) {
                    std::lock_guard<std::mutex> lck(ringMtx);
                    std::vector<cf>().swap(ring);
                    total = 0;
                }
                return;
            }
            std::lock_guard<std::mutex> lck(ringMtx);
            if (fs != ringFs || ring.empty()) {
                ringFs = fs;
                size_t len = (size_t)std::min(RING_SECONDS * fs, (double)MAX_RING);
                ring.assign(std::max<size_t>(len, 1 << 16), cf(0, 0));
                total = 0;
                resetDetector = true;
            }
            const size_t L = ring.size();
            for (int i = 0; i < n; i++) { ring[(total + i) % L] = d[i]; }
            total += n;
        }

        // the list (newest first) under its lock, for drawing without copies
        template <class F>
        void withList(F f) {
            std::lock_guard<std::mutex> lck(listMtx);
            f(captures);
        }

        // copies for the UI
        std::vector<Capture> list() {
            std::lock_guard<std::mutex> lck(listMtx);
            return std::vector<Capture>(captures.begin(), captures.end());
        }
        int count() {
            std::lock_guard<std::mutex> lck(listMtx);
            return (int)captures.size();
        }
        int pending() {
            std::lock_guard<std::mutex> lck(jobMtx);
            return (int)jobs.size();
        }
        int active() { return activeEvents; }
        void clear() {
            std::lock_guard<std::mutex> lck(listMtx);
            for (auto& c : captures) { remove(c.file.c_str()); }
            captures.clear();
        }
        void erase(int id) {
            std::lock_guard<std::mutex> lck(listMtx);
            for (auto it = captures.begin(); it != captures.end(); ++it) {
                if (it->id == id) {
                    remove(it->file.c_str());
                    captures.erase(it);
                    return;
                }
            }
        }
        struct OnAir {
            double freq, width;
            float level;  // dB above the band floor
        };
        std::vector<OnAir> onAir() {
            std::lock_guard<std::mutex> lck(airMtx);
            return air;
        }

        // record the last `seconds` of a signal now (for ones that stay on)
        void captureNow(double freq, double width, double seconds) {
            Job j;
            {
                std::lock_guard<std::mutex> lck(ringMtx);
                if (ring.empty() || ringFs <= 0) { return; }
                const uint64_t L = ring.size();
                const uint64_t want = std::min<uint64_t>((uint64_t)(seconds * ringFs), L - 1);
                const uint64_t a = total > want ? total - want : 0;
                j.iq.resize(total - a);
                for (uint64_t i = a; i < total; i++) { j.iq[i - a] = ring[i % L]; }
                j.fsIn = ringFs;
                j.tEnd = steadySec();
                j.tStart = j.tEnd - (double)(total - a) / ringFs;
            }
            const double center = centerFreq ? centerFreq() : 0;
            j.offset = freq - center;
            j.freq = freq;
            j.width = width;
            j.snr = 0;
            for (auto& o : onAir()) { if (fabs(o.freq - freq) < 1000) { j.snr = o.level; } }
            j.continuous = true;
            j.when = std::chrono::system_clock::now() - std::chrono::milliseconds((int)(seconds * 1000));
            std::lock_guard<std::mutex> lck(jobMtx);
            jobs.push_back(std::move(j));
        }

        // own decoders: a name -> a flex spec for rtl_433 plus optional named fields
        // (proto_decoder) that turn the sliced bits into readable values
        std::map<std::string, proto_decoder::Decoder> decoders() {
            std::lock_guard<std::mutex> lck(decMtx);
            return decs;
        }
        void setDecoders(const std::map<std::string, proto_decoder::Decoder>& d) {
            std::lock_guard<std::mutex> lck(decMtx);
            decs = d;
        }

        // run rtl_433 again on a capture (e.g. after adding a decoder)
        void redecode(int id) {
            Capture c;
            {
                std::lock_guard<std::mutex> lck(listMtx);
                auto it = std::find_if(captures.begin(), captures.end(), [&](const Capture& x) { return x.id == id; });
                if (it == captures.end()) { return; }
                c = *it;
            }
            c.decoded.clear();
            c.bits.clear();
            c.analysis.clear();
            c.guess.clear();
            c.flex.clear();
            c.pdv.clear();
            c.summary.clear();
            runRtl433(c);
            std::lock_guard<std::mutex> lck(listMtx);
            auto it = std::find_if(captures.begin(), captures.end(), [&](const Capture& x) { return x.id == id; });
            if (it == captures.end()) { return; }
            it->decoded = c.decoded;
            it->bits = c.bits;
            it->analysis = c.analysis;
            it->guess = c.guess;
            it->flex = c.flex;
            it->pdv = c.pdv;
            if (!c.summary.empty()) { it->summary = c.summary; }
        }

        // frequencies never captured (Hz, +- tolerance)
        void setIgnore(const std::vector<double>& f) {
            std::lock_guard<std::mutex> lck(ignMtx);
            ignore = f;
        }

    private:
        static constexpr double RING_SECONDS = 4.0;
        static constexpr double MAX_RING = 24e6;      // samples (192 MB)
        static constexpr double PRE = 0.02;            // s of lead-in
        static constexpr double POST = 0.02;           // s after the end
        static constexpr double HOLD = 0.06;           // s of silence that ends a burst
        static constexpr int AVG = 4;                  // FFT frames per detection frame
        static constexpr int MAX_EVENTS = 48;

        struct Event {
            double freq, width;       // Hz: middle and span of fLo..fHi
            double fLo, fHi;         // extent of everything over the trigger
            double cw, cf;            // power-weighted centre: sum of w, sum of w*f
            double wLo, wHi;          // extent within 20 dB of the strongest part
            float peak;               // dB above noise
            uint64_t s0, sLast;       // first / last sample seen
            int frames;
            bool continuous;
            double center;            // tuned centre when it started
        };
        struct Job {
            std::vector<cf> iq;       // wideband, from the ring
            double fsIn, offset, freq, width;
            float snr;
            bool continuous;
            std::chrono::system_clock::time_point when;
            double tStart = 0, tEnd = 0;  // steady clock seconds
        };

        std::atomic<bool> running{ false };
        std::thread detThread, procThread;

        std::mutex ringMtx;
        std::vector<cf> ring;
        uint64_t total = 0;
        double ringFs = 0;
        bool resetDetector = false;

        std::mutex jobMtx;
        std::deque<Job> jobs;

        std::mutex listMtx;
        std::deque<Capture> captures;  // newest first
        int nextId = 1;

        std::mutex airMtx;
        std::vector<OnAir> air;

        void updateOnAir(const std::vector<float>& slow, double center, double res, int N) {
            std::vector<float> sd(slow.begin() + N / 20, slow.end() - N / 20);
            std::nth_element(sd.begin(), sd.begin() + sd.size() / 3, sd.end());
            const float floor = sd[sd.size() / 3];
            const float trig = settings.trigger;
            const double margin = std::max(3 * res, (double)settings.mergeHz * 0.5);
            std::vector<OnAir> out;
            const int edge = N / 20;
            for (int i = edge; i < N - edge;) {
                if (slow[i] - floor <= trig) { i++; continue; }
                int a = i, b = i;
                float pk = -1e9f;
                double wsum = 0, fsum = 0;
                for (int k = i; k < N - edge; k++) {
                    const float ex = slow[k] - floor;
                    if (ex > trig) { b = k; }
                    else if ((k - b) * res > margin) { break; }
                    pk = std::max(pk, ex);
                }
                for (int k = a; k <= b; k++) {
                    const double w = pow(10.0, std::max(0.0f, slow[k] - floor) / 10.0);
                    wsum += w;
                    fsum += w * k;
                }
                i = b + 1;
                // width within 20 dB of the peak
                int a20 = b, b20 = a;
                for (int k = a; k <= b; k++) {
                    if (slow[k] - floor >= pk - 20) { a20 = std::min(a20, k); b20 = std::max(b20, k); }
                }
                out.push_back({ center + (fsum / wsum - N / 2) * res, (b20 - a20 + 1) * res, pk });
            }
            std::sort(out.begin(), out.end(), [](const OnAir& x, const OnAir& y) { return x.level > y.level; });
            if (out.size() > 24) { out.resize(24); }
            std::lock_guard<std::mutex> lck(airMtx);
            air = out;
        }

        std::mutex decMtx;
        std::map<std::string, proto_decoder::Decoder> decs;

        std::mutex ignMtx;
        std::vector<double> ignore;

        std::atomic<int> activeEvents{ 0 };

        bool ignored(double f, double w) {
            std::lock_guard<std::mutex> lck(ignMtx);
            for (double g : ignore) {
                if (fabs(g - f) <= std::max(5000.0, w / 2)) { return true; }
            }
            return false;
        }

        // ---------------- detection ----------------
        void detectLoop() {
            int N = 0;
            fftwf_complex* buf = nullptr;
            fftwf_plan plan = nullptr;
            std::vector<float> win, acc, noise;
            std::vector<cf> block;
            std::vector<Event> events, recent;
            uint64_t readPos = 0;
            std::vector<float> slow;
            int onAirTick = 0;
            double fs = 0, lastCenter = 0;
            int accCount = 0;
            bool noiseInit = false;

            auto cleanup = [&]() {
                if (plan) { fftwf_destroy_plan(plan); plan = nullptr; }
                if (buf) { fftwf_free(buf); buf = nullptr; }
            };

            while (running) {
                if (!settings.on) {
                    events.clear();
                    activeEvents = 0;
                    std::this_thread::sleep_for(std::chrono::milliseconds(50));
                    continue;
                }
                // new samples?
                uint64_t avail;
                {
                    std::lock_guard<std::mutex> lck(ringMtx);
                    if (resetDetector || ringFs != fs) {
                        resetDetector = false;
                        fs = ringFs;
                        readPos = total;
                        events.clear();
                        noiseInit = false;
                        accCount = 0;
                        cleanup();
                        N = 0;
                    }
                    avail = total;
                }
                if (fs <= 0) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(20));
                    continue;
                }
                if (N == 0) {
                    // about 1 ms per FFT, at least 256 bins
                    N = 256;
                    while (N < 8192 && N < fs / 1000.0) { N *= 2; }
                    buf = (fftwf_complex*)fftwf_malloc(sizeof(fftwf_complex) * N);
                    plan = fftwf_plan_dft_1d(N, buf, buf, FFTW_FORWARD, FFTW_ESTIMATE);
                    win.resize(N);
                    for (int i = 0; i < N; i++) { win[i] = 0.5f - 0.5f * cosf(2.0f * (float)M_PI * i / (N - 1)); }
                    acc.assign(N, 0);
                    noise.assign(N, 0);
                    block.resize(N);
                }
                const double center = centerFreq ? centerFreq() : 0;
                if (center != lastCenter) {
                    // retuned: everything known is somewhere else now
                    lastCenter = center;
                    events.clear();
                    noiseInit = false;
                    accCount = 0;
                    std::fill(acc.begin(), acc.end(), 0.0f);
                }
                // fell behind: skip ahead
                const uint64_t ringLen = (uint64_t)(std::min(RING_SECONDS * fs, MAX_RING));
                if (avail - readPos > ringLen / 2) { readPos = avail - (uint64_t)N; }
                if (avail < readPos + (uint64_t)N) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(5));
                    continue;
                }
                {
                    std::lock_guard<std::mutex> lck(ringMtx);
                    const size_t L = ring.size();
                    for (int i = 0; i < N; i++) { block[i] = ring[(readPos + i) % L]; }
                }
                readPos += N;
                for (int i = 0; i < N; i++) {
                    buf[i][0] = block[i].real() * win[i];
                    buf[i][1] = block[i].imag() * win[i];
                }
                fftwf_execute(plan);
                for (int i = 0; i < N; i++) {
                    const int j = (i + N / 2) % N;
                    acc[i] += buf[j][0] * buf[j][0] + buf[j][1] * buf[j][1];
                }
                if (++accCount < AVG) { continue; }
                accCount = 0;

                // dB per bin, noise tracked per bin (falls fast, rises slowly, so a
                // carrier that stays on sinks into it after some seconds)
                std::vector<float> db(N);
                for (int i = 0; i < N; i++) {
                    db[i] = 10.0f * log10f(acc[i] / AVG + 1e-20f);
                    acc[i] = 0;
                }
                if (!noiseInit) {
                    // start from the floor of the band, not from this frame: signals that
                    // are already on are then seen (and recorded once) too
                    std::vector<float> sd(db.begin() + N / 20, db.end() - N / 20);
                    std::nth_element(sd.begin(), sd.begin() + sd.size() / 3, sd.end());
                    std::fill(noise.begin(), noise.end(), sd[sd.size() / 3]);
                    slow.assign(N, sd[sd.size() / 3]);
                    noiseInit = true;
                    continue;
                }
                // slow spectrum (~0.3 s) against the band floor: what is on air now
                for (int i = 0; i < N; i++) { slow[i] += 0.03f * (db[i] - slow[i]); }
                if (++onAirTick >= 100) {
                    onAirTick = 0;
                    updateOnAir(slow, center, fs / N, N);
                }
                const float trig = settings.trigger;
                std::vector<char> hot(N, 0);
                for (int i = 0; i < N; i++) {
                    const float ex = db[i] - noise[i];
                    hot[i] = ex > trig;
                    if (ex < 0) { noise[i] += 0.1f * ex; }
                    else { noise[i] += std::min(ex, 0.012f); }  // ~3 dB per second at 1 ms frames
                }
                const double res = fs / N;
                const uint64_t frameEnd = readPos;
                const uint64_t frameStart = readPos - (uint64_t)N * AVG;

                // runs of hot bins (gaps of 2 bins bridged), skip the edges of the band
                const int edge = N / 20;
                for (int i = edge; i < N - edge;) {
                    if (!hot[i]) { i++; continue; }
                    int a = i, b = i, gap = 0;
                    for (int k = i + 1; k < N - edge; k++) {
                        if (hot[k]) { b = k; gap = 0; }
                        else if (++gap > 2) { break; }
                    }
                    i = b + 1;
                    double wsum = 0, fsum = 0;
                    float peak = -1e9f;
                    for (int k = a; k <= b; k++) {
                        const float ex = db[k] - noise[k];
                        const double w = pow(10.0, std::max(ex, 0.0f) / 10.0);
                        wsum += w;
                        fsum += w * k;
                        peak = std::max(peak, ex);
                    }
                    // a single hot bin barely over the trigger is usually noise
                    if (b == a && peak < trig + 6) { continue; }
                    int a20 = b, b20 = a;
                    for (int k = a; k <= b; k++) {
                        if (db[k] - noise[k] >= peak - 20) { a20 = std::min(a20, k); b20 = std::max(b20, k); }
                    }
                    const double lo20 = center + (a20 - N / 2 - 0.5) * res, hi20 = center + (b20 - N / 2 + 0.5) * res;
                    const double fw = wsum * (center + ((wsum > 0 ? fsum / wsum : a) - N / 2) * res);
                    const double f = center + ((wsum > 0 ? fsum / wsum : a) - N / 2) * res;
                    const double w = (b - a + 1) * res;
                    const double lo = center + (a - N / 2 - 0.5) * res, hi = center + (b - N / 2 + 0.5) * res;
                    const double margin = std::max(3 * res, (double)settings.mergeHz);
                    Event* m = nullptr;
                    for (auto& e : events) {
                        if (lo <= e.fHi + margin && hi >= e.fLo - margin) {
                            if (!m) {
                                m = &e;
                                e.sLast = frameEnd;
                                e.frames++;
                                e.fLo = std::min(e.fLo, lo);
                                e.fHi = std::max(e.fHi, hi);
                                e.cw += wsum;
                                e.cf += fw;
                                if (peak > e.peak + 20) { e.wLo = lo20; e.wHi = hi20; }       // much stronger part: it decides
                                else if (peak >= e.peak - 20) { e.wLo = std::min(e.wLo, lo20); e.wHi = std::max(e.wHi, hi20); }
                                e.peak = std::max(e.peak, peak);
                            }
                            else {
                                // the run joins two known parts: one signal
                                m->fLo = std::min(m->fLo, e.fLo);
                                m->fHi = std::max(m->fHi, e.fHi);
                                m->cw += e.cw;
                                m->cf += e.cf;
                                if (e.peak >= m->peak - 20) { m->wLo = std::min(m->wLo, e.wLo); m->wHi = std::max(m->wHi, e.wHi); }
                                m->s0 = std::min(m->s0, e.s0);
                                m->peak = std::max(m->peak, e.peak);
                                m->frames = std::max(m->frames, e.frames);
                                e.frames = -1;  // merged, dropped below
                            }
                        }
                    }
                    if (m) {
                        m->freq = m->cw > 0 ? m->cf / m->cw : (m->wLo + m->wHi) / 2;
                        m->width = m->wHi - m->wLo;
                        events.erase(std::remove_if(events.begin(), events.end(), [](const Event& e) { return e.frames < 0; }), events.end());
                    }
                    else if ((int)events.size() < MAX_EVENTS && !ignored(f, w)) {
                        events.push_back({ f, hi20 - lo20, lo, hi, wsum, fw, lo20, hi20, peak, frameStart, frameEnd, 1, false, center });
                    }
                }

                // finished bursts, and ones that go on too long
                const double maxLen = std::min(RING_SECONDS * fs, MAX_RING) / fs - 2 * (PRE + POST + HOLD) - 0.3;
                for (auto it = events.begin(); it != events.end();) {
                    const double silent = (double)(frameEnd - it->sLast) / fs;
                    const double len = (double)(it->sLast - it->s0) / fs;
                    if (!it->continuous && len > maxLen) {
                        cut(*it, it->s0, it->s0 + (uint64_t)(maxLen * fs), fs, true);
                        it->continuous = true;
                    }
                    if (silent > HOLD) {
                        // too short to be anything: two frames needed, or a strong one;
                        // and not the side lobes of a much stronger signal next to it
                        if (!it->continuous && (it->frames >= 2 || it->peak > trig + 10) && !shadowed(*it, events, recent, fs)) {
                            cut(*it, it->s0, it->sLast, fs, false);
                        }
                        recent.push_back(*it);
                        it = events.erase(it);
                    }
                    else { ++it; }
                }
                activeEvents = (int)events.size();
                recent.erase(std::remove_if(recent.begin(), recent.end(), [&](const Event& e) { return (double)(frameEnd - e.sLast) / fs > 1.0; }), recent.end());
            }
            cleanup();
        }

        static bool shadowed(const Event& e, const std::vector<Event>& a, const std::vector<Event>& b, double fs) {
            for (const auto* v : { &a, &b }) {
                for (const auto& o : *v) {
                    if (&o == &e || o.peak < e.peak + 25) { continue; }
                    const bool sameTime = o.s0 <= e.sLast + (uint64_t)(0.01 * fs) && e.s0 <= o.sLast + (uint64_t)(0.01 * fs);
                    if (sameTime && fabs(o.freq - e.freq) < 500e3) { return true; }
                }
            }
            return false;
        }

        // copy the burst (plus margins) out of the ring for processing
        void cut(const Event& e, uint64_t s0, uint64_t s1, double fs, bool continuous) {
            Job j;
            {
                std::lock_guard<std::mutex> lck(ringMtx);
                const uint64_t L = ring.size();
                const uint64_t pre = (uint64_t)(PRE * fs), post = (uint64_t)(POST * fs);
                uint64_t a = s0 > pre ? s0 - pre : 0;
                uint64_t b = std::min(total, s1 + post);
                if (total > L && a < total - L) { a = total - L; }
                if (b <= a + 64) { return; }
                j.iq.resize(b - a);
                for (uint64_t i = a; i < b; i++) { j.iq[i - a] = ring[i % L]; }
                const double now = steadySec();
                j.tStart = now - (double)(total - std::min(total, s0)) / fs;
                j.tEnd = now - (double)(total - std::min(total, s1)) / fs;
            }
            j.fsIn = fs;
            j.offset = e.freq - e.center;
            j.freq = e.freq;
            j.width = e.width;
            j.snr = e.peak;
            j.continuous = continuous;
            j.when = std::chrono::system_clock::now() - std::chrono::milliseconds((int)((HOLD + POST) * 1000));
            std::lock_guard<std::mutex> lck(jobMtx);
            if (jobs.size() < 64) { jobs.push_back(std::move(j)); }  // flood: drop
        }

        // ---------------- processing ----------------
        void processLoop() {
            while (running) {
                Job j;
                {
                    std::lock_guard<std::mutex> lck(jobMtx);
                    if (!jobs.empty()) {
                        j = std::move(jobs.front());
                        jobs.pop_front();
                    }
                }
                if (j.iq.empty()) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(20));
                    continue;
                }
                Capture c = process(j);
                std::lock_guard<std::mutex> lck(listMtx);
                captures.push_front(std::move(c));
                while ((int)captures.size() > std::max(10, (int)settings.keep)) {
                    remove(captures.back().file.c_str());
                    captures.pop_back();
                }
            }
        }

        // mix to 0 Hz, low-pass and decimate to about 250 kHz (rtl_433's rate) or 2.5x
        // the signal width if wider
        static std::vector<cf> channelize(const std::vector<cf>& in, double fsIn, double offset, double width, double& fsOut) {
            const double target = std::max(250000.0, 2.5 * width);
            const int D = std::max(1, (int)(fsIn / target));
            fsOut = fsIn / D;
            const double cut = std::min(0.45 * fsOut, std::max(width, 20000.0) * 0.6 + 10000.0) / fsIn;
            const int nt = std::min(8 * D + 1, 401) | 1;
            std::vector<float> taps(nt);
            double sum = 0;
            for (int k = 0; k < nt; k++) {
                const double m = k - (nt - 1) / 2.0;
                const double s = m == 0 ? 2 * cut : sin(2 * M_PI * cut * m) / (M_PI * m);
                const double w = 0.42 - 0.5 * cos(2 * M_PI * k / (nt - 1)) + 0.08 * cos(4 * M_PI * k / (nt - 1));
                taps[k] = (float)(s * w);
                sum += taps[k];
            }
            for (auto& t : taps) { t = (float)(t / sum); }
            const size_t n = in.size();
            std::vector<cf> mixed(n);
            cf rot(1, 0);
            const cf step = std::polar(1.0f, (float)(-2 * M_PI * offset / fsIn));
            for (size_t i = 0; i < n; i++) {
                mixed[i] = in[i] * rot;
                rot *= step;
                if ((i & 1023) == 0) { rot /= std::abs(rot); }
            }
            std::vector<cf> out;
            out.reserve(n / D + 1);
            for (size_t i = nt; i < n; i += D) {
                cf a(0, 0);
                for (int k = 0; k < nt; k++) { a += mixed[i - k] * taps[k]; }
                out.push_back(a);
            }
            return out;
        }

    public:
        // Turns a capture into sound: demodulated (0 = NFM, 1 = AM, 2 = WFM), resampled
        // to 48 kHz, played slower if asked (speed 1, 0.5, 0.25 by the WAV rate), and
        // repeated with short gaps up to about 3 s so short bursts can be heard.
        static bool renderAudio(const std::string& file, double fs, double width, int mode, double speed, const std::string& wav) {
            std::vector<cf> x;
            if (FILE* f = fopen(file.c_str(), "rb")) {
                fseek(f, 0, SEEK_END);
                const long n = ftell(f) / (long)sizeof(cf);
                fseek(f, 0, SEEK_SET);
                x.resize(std::max(0L, n));
                if (fread(x.data(), sizeof(cf), x.size(), f) != x.size()) { x.clear(); }
                fclose(f);
            }
            if (x.size() < 64) { return false; }
            const double chanW = mode == 2 ? 180000.0 : mode == 1 ? std::max(width, 8000.0) : std::max(width, 12500.0);
            double fsN = fs;
            if (chanW * 3 < fs / 2) { x = narrow(x, fs, chanW, fsN); }
            std::vector<float> a(x.size(), 0);
            if (mode == 1) {
                for (size_t i = 0; i < x.size(); i++) { a[i] = std::abs(x[i]); }
            }
            else {
                for (size_t i = 1; i < x.size(); i++) { a[i] = std::arg(x[i] * std::conj(x[i - 1])); }
            }
            // DC off (AM carrier, FM offset), then a 6 kHz low-pass (15 kHz for WFM)
            {
                double m = 0;
                for (float v : a) { m += v; }
                m /= a.size();
                for (auto& v : a) { v -= (float)m; }
                const double fc = mode == 2 ? 15000.0 : 6000.0;
                const float alpha = (float)(1 - exp(-2 * M_PI * fc / fsN));
                float y = 0;
                for (auto& v : a) { y += alpha * (v - y); v = y; }
            }
            // to 48 kHz, linear interpolation
            const double outFs = 48000;
            std::vector<float> o;
            const double step = fsN / outFs;
            for (double t = 0; t < a.size() - 1; t += step) {
                const size_t i = (size_t)t;
                const float fr = (float)(t - i);
                o.push_back(a[i] * (1 - fr) + a[i + 1] * fr);
            }
            // loudness: 99th percentile to 0.6
            {
                std::vector<float> s;
                for (float v : o) { s.push_back(fabsf(v)); }
                std::sort(s.begin(), s.end());
                const float ref = s.empty() ? 1 : std::max(1e-9f, s[s.size() * 99 / 100]);
                for (auto& v : o) { v = std::clamp(v * 0.6f / ref, -1.0f, 1.0f); }
            }
            // short fade at both ends, repeat with gaps
            const size_t fade = std::min<size_t>(o.size() / 4, 240);
            for (size_t i = 0; i < fade; i++) {
                o[i] *= (float)i / fade;
                o[o.size() - 1 - i] *= (float)i / fade;
            }
            std::vector<int16_t> pcm;
            const size_t gap = (size_t)(outFs * 0.25);
            do {
                for (float v : o) { pcm.push_back((int16_t)(v * 32767)); }
                pcm.insert(pcm.end(), gap, 0);
            } while (pcm.size() < outFs * 3 * speed && o.size() < outFs * 3);
            // WAV, its rate lowered for slow motion
            const uint32_t rate = (uint32_t)(outFs * speed), bytes = (uint32_t)(pcm.size() * 2);
            FILE* f = fopen(wav.c_str(), "wb");
            if (!f) { return false; }
            auto w32 = [&](uint32_t v) { fwrite(&v, 4, 1, f); };
            auto w16 = [&](uint16_t v) { fwrite(&v, 2, 1, f); };
            fwrite("RIFF", 1, 4, f); w32(36 + bytes); fwrite("WAVEfmt ", 1, 8, f);
            w32(16); w16(1); w16(1); w32(rate); w32(rate * 2); w16(2); w16(16);
            fwrite("data", 1, 4, f); w32(bytes);
            fwrite(pcm.data(), 2, pcm.size(), f);
            fclose(f);
            return true;
        }

        // on/off pattern of env[a..b): OOK, and whether its pulses follow a pattern (a
        // few distinct lengths, like every coded transmission) or are random
        // (interference, fragments). Hysteresis of +-2 dB around thr; flickers shorter
        // than 3 smoothing lengths don't count.
        static void pulseStats(const std::vector<float>& env, size_t a, size_t b, float thr, float lo, float hi, double fs, int sm, Capture& c) {
            if (b <= a) { return; }
            const float depth = 20 * log10f(std::max(hi, 1e-9f) / std::max(lo, 1e-9f));
            const float up = thr * 1.26f, down = thr / 1.26f;
            std::vector<std::pair<bool, double>> runs;  // state, length in samples
            bool st = env[a] > thr;
            size_t start = a;
            for (size_t i = a + 1; i < b; i++) {
                const bool v = st ? env[i] > down : env[i] > up;
                if (v != st) {
                    runs.push_back({ st, (double)(i - start) });
                    st = v;
                    start = i;
                }
            }
            runs.push_back({ st, (double)(b - start) });
            // merge flickers into their neighbours
            const double minLen = 1.5 * sm;
            std::vector<std::pair<bool, double>> m;
            for (auto& r : runs) {
                if (!m.empty() && (r.second < minLen || m.back().first == r.first)) { m.back().second += r.second; }
                else { m.push_back(r); }
            }
            std::vector<double> on, off;
            for (size_t i = 1; i + 1 < m.size(); i++) { (m[i].first ? on : off).push_back(m[i].second / fs * 1e6); }
            if (on.size() < 4 || depth <= 8) { return; }
            c.pulsed = true;
            // cluster lengths: a new group starts more than 35 % above the group's first
            auto groups = [](std::vector<double> v) {
                std::sort(v.begin(), v.end());
                std::vector<std::pair<double, int>> g;
                for (double x : v) {
                    if (!g.empty() && x <= g.back().first * 1.35) { g.back().second++; }
                    else { g.push_back({ x, 1 }); }
                }
                int n = 0, covered = 0;
                for (auto& e : g) {
                    if (e.second * 10 >= (int)v.size()) {
                        n++;
                        covered += e.second;
                    }
                }
                return std::make_pair(n, (double)covered / std::max<size_t>(1, v.size()));
            };
            auto gOn = groups(on), gOff = groups(off);
            c.irregular = gOn.first > 4 || gOn.second < 0.75 || (off.size() >= 4 && gOff.second < 0.6);
            const double mn = *std::min_element(on.begin(), on.end()), mx = *std::max_element(on.begin(), on.end());
            char t[200];
            snprintf(t, sizeof(t), "%d pulses, %.0f-%.0f us, %d pulse lengths (%.0f %% of pulses), depth %.0f dB%s", (int)on.size(), mn, mx, gOn.first,
                     gOn.second * 100, depth, c.irregular ? " - no pattern" : "");
            c.pulses = t;
        }

        // smoothed envelope and its levels, as process() uses them
        static void envelope(const std::vector<cf>& x, double fs, std::vector<float>& env, int& sm, float& lo, float& hi, float& thr, size_t& a, size_t& b) {
            const size_t n = x.size();
            sm = std::max(1, (int)(fs * 0.00005));  // 50 us: short OOK pulses stay visible
            env.resize(n);
            double acc = 0;
            for (size_t i = 0; i < n; i++) {
                acc += std::norm(x[i]);
                if (i >= (size_t)sm) { acc -= std::norm(x[i - sm]); }
                env[i] = (float)sqrt(std::max(0.0, acc / std::min<size_t>(i + 1, sm)));
            }
            std::vector<float> se = env;
            std::sort(se.begin(), se.end());
            lo = se.empty() ? 0 : se[se.size() / 10];
            hi = se.empty() ? 0 : se[se.size() - 1 - se.size() / 100];
            thr = sqrtf(std::max(lo, 1e-9f) * std::max(hi, 1e-9f));
            a = 0;
            b = n;
            for (size_t i = 0; i < n; i++) { if (env[i] > thr) { a = i; break; } }
            for (size_t i = n; i > a; i--) { if (env[i - 1] > thr) { b = i; break; } }
        }

    public:
        // low-pass to the signal width and decimate to about 3x it (at least 8 kHz)
        static std::vector<cf> narrow(const std::vector<cf>& in, double fsIn, double width, double& fsOut) {
            const double target = std::max(3.0 * width, 8000.0);
            const int D = std::max(1, (int)(fsIn / target));
            fsOut = fsIn / D;
            const double cut = std::min(0.45 * fsOut, std::max(width * 0.75, 500.0)) / fsIn;
            const int nt = std::min(8 * D + 1, 801) | 1;
            std::vector<float> taps(nt);
            double sum = 0;
            for (int k = 0; k < nt; k++) {
                const double m = k - (nt - 1) / 2.0;
                const double sv = m == 0 ? 2 * cut : sin(2 * M_PI * cut * m) / (M_PI * m);
                const double w = 0.42 - 0.5 * cos(2 * M_PI * k / (nt - 1)) + 0.08 * cos(4 * M_PI * k / (nt - 1));
                taps[k] = (float)(sv * w);
                sum += taps[k];
            }
            for (auto& t : taps) { t = (float)(t / sum); }
            std::vector<cf> out;
            for (size_t i = nt; i < in.size(); i += D) {
                cf acc(0, 0);
                for (int k = 0; k < nt; k++) { acc += in[i - k] * taps[k]; }
                out.push_back(acc);
            }
            return out;
        }

        // mean power density inside +-width/2 against the median density outside, dB
        static float inbandSnr(const std::vector<cf>& x, double fs, double width) {
            if (x.size() < 256) { return 0; }
            std::vector<float> s;
            const double res = digital_analyzer::spectrumDb(x, fs, s);
            const int n = (int)s.size(), c = n / 2;
            const int hw = std::max(1, (int)(width / 2 / res));
            double in = 0;
            int cnt = 0;
            std::vector<float> out;
            for (int i = 0; i < n; i++) {
                if (abs(i - c) <= hw) { in += pow(10.0, s[i] / 10.0); cnt++; }
                else if (abs(i - c) > hw * 2) { out.push_back(s[i]); }
            }
            if (!cnt || out.empty()) { return 0; }
            return (float)(10 * log10(in / cnt) - digital_analyzer::median(out));
        }

    private:
        Capture process(Job& j) {
            Capture c;
            c.seen = std::chrono::steady_clock::now();
            c.tStart = j.tStart;
            c.tEnd = j.tEnd;
            c.freq = j.freq;
            c.width = j.width;
            c.snr = j.snr;
            c.continuous = j.continuous;
            {
                const std::time_t t = std::chrono::system_clock::to_time_t(j.when);
                const int ms = (int)(std::chrono::duration_cast<std::chrono::milliseconds>(j.when.time_since_epoch()).count() % 1000);
                char tb[32];
                std::strftime(tb, sizeof(tb), "%H:%M:%S", std::localtime(&t));
                char tb2[40];
                snprintf(tb2, sizeof(tb2), "%s.%03d", tb, ms);
                c.time = tb2;
            }
            std::vector<cf> x = channelize(j.iq, j.fsIn, j.offset, j.width, c.fs);
            std::vector<cf>().swap(j.iq);
            {
                std::lock_guard<std::mutex> lck(listMtx);
                c.id = nextId++;
            }

            // active part: smoothed envelope above the middle between noise and peak (in dB)
            const size_t n = x.size();
            std::vector<float> env;
            int sm;
            float lo, hi, thr;
            size_t a, b;
            envelope(x, c.fs, env, sm, lo, hi, thr, a, b);
            c.duration = (double)(b - a) / c.fs;

            pulseStats(env, a, b, thr, lo, hi, c.fs, sm, c);

            // plots over the whole capture
            const int P = 600;
            c.envPlot.assign(P, 0);
            c.freqPlot.assign(P, 0);
            if (n > 1) {
                for (int p = 0; p < P; p++) {
                    const size_t s0 = n * p / P, s1 = std::max(s0 + 1, n * (p + 1) / P);
                    float m = 0;
                    double fsum = 0;
                    int fc = 0;
                    for (size_t i = s0; i < s1 && i < n; i++) {
                        m = std::max(m, env[i]);
                        if (i > 0 && env[i] > thr) {
                            fsum += std::arg(x[i] * std::conj(x[i - 1])) * c.fs / (2 * M_PI);
                            fc++;
                        }
                    }
                    c.envPlot[p] = m;
                    c.freqPlot[p] = fc ? (float)(fsum / fc / 1000.0) : 0.0f;
                }
            }

            // modulation of the active part, filtered down to the signal itself (the
            // capture is wide for rtl_433; a narrow signal would drown in its noise)
            if (b > a + 256) {
                std::vector<cf> act(x.begin() + a, x.begin() + b);
                double fsN = c.fs;
                if (c.width * 3 < c.fs / 2) { act = narrow(act, c.fs, c.width, fsN); }
                c.inbandSnr = inbandSnr(act, fsN, c.width);
                if (c.inbandSnr >= 10 && act.size() >= 1024) { c.dig = digital_analyzer::analyze(act, fsN, c.width, c.freq); }
                if (c.pulsed) {
                    // switched on and off: OOK, whatever the phase features said
                    c.dig.valid = true;
                    c.dig.digital = !c.irregular;
                    c.dig.modulation = c.irregular ? "" : "OOK/ASK";
                    c.dig.symbolRate = 0;
                    c.dig.systems = c.irregular ? "" : fabs(c.freq - 1090e6) < 2e6 ? "ADS-B / Mode S"
                                     : (c.freq >= 129e6 && c.freq <= 137e6) ? "ACARS (aircraft data burst)"
                                     : "Remote control / sensor (OOK)";
                    if (c.irregular) { c.kind = "Random pulses: interference or fragments, no data"; }
                }
                else if (!c.dig.digital && c.width < 3000 && c.inbandSnr >= 10) { c.kind = "Carrier / CW blip"; }
                else if (c.inbandSnr < 10) { c.kind = "Too weak to classify"; }
            }

            // a frame sync word settles the system (DMR vs P25 vs NXDN, POCSAG vs noise)
            // where modulation features can only guess
            if (c.width < 40000) {
                const auto sd = sync_detect::detect(x, c.fs);
                if (sd.found) {
                    c.dig.valid = true;
                    c.dig.digital = true;
                    c.dig.modulation = sd.modulation;
                    c.dig.symbolRate = sd.symbolRate;
                    c.dig.systems = sd.system;
                    c.dig.verified = sd.summary;
                    c.dig.whyEn = sd.whyEn;
                    c.dig.whyDe = sd.whyDe;
                    c.dig.confidence = 1;
                    c.irregular = false;
                    c.kind.clear();
                }
            }

            // file, named so that rtl_433 knows frequency, rate and format
            char fn[512];
            snprintf(fn, sizeof(fn), "%s/cap%05d_%.4fM_%.3fk.cf32", dir.c_str(), c.id, c.freq / 1e6, c.fs / 1000.0);
            c.file = fn;
            // full scale for rtl_433, whose level detector has a fixed threshold
            {
                float pk = 0;
                for (auto& v : x) { pk = std::max(pk, std::abs(v)); }
                if (pk > 0) {
                    const float g = 0.7f / pk;
                    for (auto& v : x) { v *= g; }
                }
            }
            if (FILE* f = fopen(fn, "wb")) {
                fwrite(x.data(), sizeof(cf), n, f);
                fclose(f);
            }

            if (!rtl433.empty()) { runRtl433(c); }  // always, on every band
            runOffline(c, x);

            // list text: a decoded device, else a known system, else rtl_433's guess,
            // else the modulation
            if (c.summary.empty() && !c.dig.verified.empty()) { c.summary = c.dig.verified; }
            if (c.summary.empty()) {
                if (c.dig.digital && (!c.dig.systems.empty() || c.guess.empty())) {
                    c.summary = c.dig.modulation;
                    if (c.dig.symbolRate > 0) {
                        char r[32];
                        snprintf(r, sizeof(r), " %.0f Bd", c.dig.symbolRate);
                        c.summary += r;
                    }
                    if (!c.dig.systems.empty()) { c.summary += " - " + c.dig.systems.substr(0, c.dig.systems.find(", ")) + "?"; }
                }
                else if (!c.guess.empty()) { c.summary = c.guess; }
                else if (!c.kind.empty()) { c.summary = c.kind; }
                else { c.summary = c.continuous ? "continuous signal" : "unknown"; }
            }
            return c;
        }

        // every offline decoder on the recording at the same time, one thread each:
        // short bursts are decoded even when no live decoder was on them
        void runOffline(Capture& c, const std::vector<cf>& x) {
            if (offline.empty() || x.size() < 64) { return; }
            std::vector<const OfflineDecoder*> use;
            for (auto& d : offline) {
                if (!offlineAllowed || offlineAllowed(d.id)) { use.push_back(&d); }
            }
            std::vector<std::future<OfflineResult>> fut;
            for (auto* d : use) {
                fut.push_back(std::async(std::launch::async, [d, &x, fs = c.fs]() {
                    try { return d->fn(x.data(), x.size(), fs); }
                    catch (...) { return OfflineResult(); }
                }));
            }
            const OfflineResult* best = nullptr;
            std::vector<OfflineResult> res;
            for (auto& f : fut) { res.push_back(f.get()); }
            c.offlineTried.clear();
            for (size_t i = 0; i < res.size(); i++) {
                const OfflineResult& r = res[i];
                char l[160];
                snprintf(l, sizeof(l), "%s: %s, %d ok / %d bad\n", use[i]->system.c_str(), r.synced ? "decoded" : "no sync", r.framesOk, r.framesBad);
                c.offlineTried += l;
                if (r.synced && (!best || r.framesOk > best->framesOk)) { best = &r; }
            }
            if (!best) { return; }
            c.offlineBy = best->system.empty() ? "decoder" : best->system;
            c.offlineLabel = best->label.empty() ? c.offlineBy : best->label;
            c.summary = c.offlineLabel;
            if (c.decoded.empty() && !best->text.empty()) { c.decoded = best->text.substr(0, 4000); }
            c.dig.valid = true;
            c.dig.verified = c.offlineBy;
        }

        void runRtl433(Capture& c) {
            const auto decs = decoders();
            std::string cmd = "\"" + rtl433 + "\" -r \"" + c.file + "\" -A -F log -F json -M level";
            for (auto& [name, d] : decs) { if (!d.spec.empty()) { cmd += " -X '" + d.spec + "'"; } }
            cmd += " 2>&1";
            FILE* p = popen(cmd.c_str(), "r");
            if (!p) { return; }
            std::string out;
            char line[4096];
            while (fgets(line, sizeof(line), p)) { out += line; }
            pclose(p);

            std::string analysis;
            size_t pos = 0;
            while (pos < out.size()) {
                size_t e = out.find('\n', pos);
                if (e == std::string::npos) { e = out.size(); }
                std::string l = out.substr(pos, e - pos);
                pos = e + 1;
                if (l.rfind("rtl_433 version", 0) == 0 || l.rfind("Use \"-F log\"", 0) == 0 || l.rfind("Input:", 0) == 0) { continue; }
                if (!l.empty() && l[0] == '{') {
                    // a known device: model and its values
                    try {
                        auto js = nlohmann::json::parse(l);
                        std::string s, model;
                        if (js.contains("model")) { model = js["model"].get<std::string>(); }
                        // an own decoder with fields produces its own named line below;
                        // skip rtl_433's raw flex dump for it
                        auto it = decs.find(model);
                        if (it != decs.end() && !it->second.fields.empty()) { continue; }
                        for (auto& [k, v] : js.items()) {
                            if (k == "time" || k == "model" || k == "mic" || k == "mod" || k == "freq" || k == "rssi" || k == "snr" || k == "noise") { continue; }
                            s += (s.empty() ? "" : ", ") + k + "=" + (v.is_string() ? v.get<std::string>() : v.dump());
                        }
                        c.decoded += model + ": " + s + "\n";
                        if (c.summary.empty()) { c.summary = model; }
                    }
                    catch (...) {}
                    continue;
                }
                analysis += l + "\n";
                size_t k = l.find("codes [");
                if (k != std::string::npos) { c.bits += l.substr(k + 6) + "\n"; }
                if (l.rfind("view at ", 0) == 0 && c.pdv.empty()) { c.pdv = l.substr(8); }
                size_t fx = l.find("-X '");
                if (fx != std::string::npos && c.flex.empty()) {
                    size_t e2 = l.find('\'', fx + 4);
                    if (e2 != std::string::npos) { c.flex = l.substr(fx + 4, e2 - fx - 4); }
                }
            }
            c.analysis = analysis;
            size_t g = analysis.find("Guessing modulation: ");
            if (g != std::string::npos) {
                size_t e = analysis.find('\n', g);
                c.guess = analysis.substr(g + 21, e - g - 21);
            }

            // own decoders with fields: turn the sliced bits into named values. The
            // bits of an own decoder appear in rtl_433's analyzer output (c.bits); each
            // decoder with fields reads them and prepends readable lines to c.decoded.
            if (!c.bits.empty()) {
                std::string named;
                for (auto& [name, d] : decs) {
                    if (d.fields.empty()) { continue; }
                    named += proto_decoder::applyRows(d, c.bits);
                }
                if (!named.empty()) {
                    c.decoded = named + c.decoded;
                    if (c.summary.empty() || c.summary == c.guess) {
                        c.summary = named.substr(0, named.find('\n'));
                    }
                }
            }
        }
    };
}
