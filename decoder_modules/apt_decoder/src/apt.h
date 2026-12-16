#pragma once
// Streaming NOAA APT decoder core for the CR34L fork.
//
// Input: demodulated FM audio resampled to 20800 Hz (= 5 * 4160 words/s). APT
// carries the image as a 2400 Hz AM subcarrier; this recovers the envelope, drops
// to the 4160 words/s word rate, finds the sync-A pulse train to align each line,
// normalises adaptively, and emits one 2080-pixel grayscale line at a time.
//
// The algorithm was validated offline against a real NOAA pass recording: it
// produces a correctly synchronised two-channel APT image with telemetry wedges.

#include <cstdint>
#include <cmath>
#include <vector>
#include <deque>
#include <algorithm>
#include <functional>

namespace apt {

    static const int WORD_RATE = 4160;     // words per second
    static const int LINE_WIDTH = 2080;    // words per line (2 lines/s)
    static const double SUBCARRIER = 2400.0;

    class Decoder {
    public:
        // onLine(pixels[LINE_WIDTH], lineIndex)
        void init(std::function<void(const uint8_t*, int)> onLine, double inRate = 20800.0) {
            _onLine = onLine;
            _inRate = inRate;
            _dec = (int)std::round(inRate / (double)WORD_RATE);
            if (_dec < 1) { _dec = 1; }
            _dlt = 2.0 * M_PI * SUBCARRIER / inRate;
            _sinDlt = std::sin(_dlt);
            _cosDlt = std::cos(_dlt);
            buildTemplate();
            reset();
        }

        void reset() {
            _prev = 0;
            _accum = 0;
            _accumN = 0;
            _words.clear();
            _base = 0;
            _nextStart = -1;
            _lineIndex = 0;
            _lo = 0; _hi = 1; _haveNorm = false;
        }

        // audio: real samples at _inRate
        void process(const float* audio, int count) {
            for (int i = 0; i < count; i++) {
                // AM envelope of the 2400 Hz subcarrier (single-tone quadrature detector)
                double x = audio[i];
                double v = _prevX * _prevX + x * x - 2.0 * _prevX * x * _cosDlt;
                double env = (v > 0) ? std::sqrt(v) / _sinDlt : 0.0;
                _prevX = x;

                // decimate to the word rate
                _accum += env;
                if (++_accumN >= _dec) {
                    _words.push_back((float)(_accum / _accumN));
                    _accum = 0; _accumN = 0;
                }
            }
            drainLines();
        }

    private:
        void buildTemplate() {
            _tmpl.clear();
            for (int i = 0; i < 4; i++) { _tmpl.push_back(-1.0f); }
            for (int c = 0; c < 7; c++) {
                _tmpl.push_back(1.0f); _tmpl.push_back(1.0f);
                _tmpl.push_back(-1.0f); _tmpl.push_back(-1.0f);
            }
            _tl = (int)_tmpl.size();
        }

        // absolute word index -> deque index
        inline float wordAt(long idx) { return _words[(size_t)(idx - _base)]; }
        inline bool have(long idx) { return (idx - _base) >= 0 && (idx - _base) < (long)_words.size(); }

        float corrAt(long p) {
            if (!have(p) || !have(p + _tl - 1)) { return -1e30f; }
            float lo = _haveNorm ? _lo : 0.0f, hi = _haveNorm ? _hi : 1.0f;
            float span = (hi > lo) ? (hi - lo) : 1.0f;
            float m = 0;
            for (int k = 0; k < _tl; k++) { m += (wordAt(p + k) - lo) / span; }
            m /= _tl;
            float s = 0;
            for (int k = 0; k < _tl; k++) { s += ((wordAt(p + k) - lo) / span - m) * _tmpl[k]; }
            return s;
        }

        long bestSync(long center, int radius) {
            long best = center; float bc = -1e30f;
            for (long d = -radius; d <= radius; d++) {
                float c = corrAt(center + d);
                if (c > bc) { bc = c; best = center + d; }
            }
            return best;
        }

        void updateNorm(long start) {
            // adaptive normalisation from this line's 1st/99th percentile
            std::vector<float> row(LINE_WIDTH);
            for (int k = 0; k < LINE_WIDTH; k++) { row[k] = wordAt(start + k); }
            std::sort(row.begin(), row.end());
            float lo = row[(size_t)(LINE_WIDTH * 0.01)];
            float hi = row[(size_t)(LINE_WIDTH * 0.99)];
            if (hi <= lo) { hi = lo + 1.0f; }
            if (!_haveNorm) { _lo = lo; _hi = hi; _haveNorm = true; }
            else {
                // slow follow so the image keeps a steady contrast
                _lo = 0.95f * _lo + 0.05f * lo;
                _hi = 0.95f * _hi + 0.05f * hi;
            }
        }

        void emitLine(long start) {
            updateNorm(start);
            float span = (_hi > _lo) ? (_hi - _lo) : 1.0f;
            uint8_t px[LINE_WIDTH];
            for (int k = 0; k < LINE_WIDTH; k++) {
                float v = (wordAt(start + k) - _lo) / span;
                v = v < 0 ? 0 : (v > 1 ? 1 : v);
                px[k] = (uint8_t)(v * 255.0f);
            }
            if (_onLine) { _onLine(px, _lineIndex); }
            _lineIndex++;
        }

        void drainLines() {
            // first line: once we have ~2 lines buffered, find the strongest sync
            if (_nextStart < 0) {
                if ((long)_words.size() < 2 * LINE_WIDTH) { return; }
                long best = _base; float bc = -1e30f;
                for (long p = _base; p < _base + LINE_WIDTH; p++) {
                    float c = corrAt(p);
                    if (c > bc) { bc = c; best = p; }
                }
                _nextStart = best;
            }
            // emit while a full line (+sync search margin) is available
            while (have(_nextStart + LINE_WIDTH + SYNC_RADIUS)) {
                long s = bestSync(_nextStart, SYNC_RADIUS);
                if (!have(s + LINE_WIDTH - 1)) { break; }
                emitLine(s);
                _nextStart = s + LINE_WIDTH;
                // drop consumed words to keep memory bounded
                long keepFrom = _nextStart - SYNC_RADIUS - 8;
                if (keepFrom > _base) {
                    long drop = keepFrom - _base;
                    if (drop > 0 && drop <= (long)_words.size()) {
                        _words.erase(_words.begin(), _words.begin() + drop);
                        _base += drop;
                    }
                }
            }
        }

        static const int SYNC_RADIUS = 40;

        std::function<void(const uint8_t*, int)> _onLine;
        double _inRate = 20800.0, _dlt = 0, _sinDlt = 1, _cosDlt = 1;
        int _dec = 5;
        double _prevX = 0;
        double _accum = 0; int _accumN = 0;
        // kept for API symmetry
        double _prev = 0;

        std::deque<float> _words;
        long _base = 0;          // absolute index of _words[0]
        long _nextStart = -1;
        int _lineIndex = 0;

        std::vector<float> _tmpl;
        int _tl = 0;
        float _lo = 0, _hi = 1; bool _haveNorm = false;
    };

}
