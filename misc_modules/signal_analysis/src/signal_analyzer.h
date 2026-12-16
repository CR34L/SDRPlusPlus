#pragma once
#include <vector>
#include <string>
#include <algorithm>
#include <cmath>
#include <cstdio>

// Guesses the modulation of the signal at a frequency from one FFT line.
// Rules of thumb, not a decoder: occupied bandwidth, a strong carrier in the
// middle, and where the signal sits around the tuned frequency.
namespace signal_analyzer {
    // radio module demodulator IDs
    enum Mode { NFM = 0, WFM = 1, AM = 2, DSB = 3, USB = 4, CW = 5, LSB = 6, RAW = 7, UNKNOWN = -1 };

    struct Result {
        bool signal = false;   // anything above the noise at all
        int mode = UNKNOWN;    // suggestion
        double width = 0;      // occupied bandwidth in Hz
        double center = 0;     // middle of the occupied band in Hz
        bool carrier = false;  // strong carrier in the signal
        float snr = 0;         // peak above the noise in dB
        std::string text;      // short explanation for the menu
    };

    // fft: dB values, low to high, covering [fftStart, fftStart + fftSpan]
    inline Result analyze(const std::vector<float>& fft, double fftStart, double fftSpan, double freq) {
        Result r;
        const int n = (int)fft.size();
        if (n < 16 || fftSpan <= 0) { return r; }
        const double binHz = fftSpan / n;

        // groups of ~200 Hz, averaged, to calm the noise
        const int g = std::max(1, (int)std::lround(200.0 / binHz));
        const double groupHz = g * binHz;
        const double half = 120000.0;  // look at +-120 kHz (wide FM fits)
        int lo = std::max(0, (int)((freq - half - fftStart) / binHz));
        int hi = std::min(n - 1, (int)((freq + half - fftStart) / binHz));
        if (hi - lo < 4 * g) { return r; }
        std::vector<float> grp;
        for (int i = lo; i + g <= hi; i += g) {
            float s = 0;
            for (int k = 0; k < g; k++) { s += fft[i + k]; }
            grp.push_back(s / g);
        }
        const int m = (int)grp.size();
        auto freqOf = [&](int i) { return fftStart + (lo + (i + 0.5) * g) * binHz; };
        const int center = std::clamp<int>((int)((freq - fftStart) / binHz - lo) / g, 0, m - 1);

        // noise: a low percentile of the window
        std::vector<float> sorted = grp;
        std::nth_element(sorted.begin(), sorted.begin() + m / 5, sorted.end());
        const float noise = sorted[m / 5];
        const float thr = noise + 8.0f;

        // strongest group near the tuned frequency (+-6 kHz)
        const int near = std::max(1, (int)(6000.0 / groupHz));
        int peak = center;
        for (int i = std::max(0, center - near); i <= std::min(m - 1, center + near); i++) {
            if (grp[i] > grp[peak]) { peak = i; }
        }
        if (grp[peak] < thr) {
            r.text = "No signal above the noise";
            return r;
        }
        r.signal = true;
        r.snr = grp[peak] - noise;

        // occupied band: grow from the peak while above threshold, bridging
        // gaps up to ~1.5 kHz (speech pauses, FM sidebands)
        const int gap = std::max(1, (int)(1500.0 / groupHz));
        int left = peak, right = peak;
        for (int i = peak - 1, miss = 0; i >= 0 && miss <= gap; i--) {
            if (grp[i] >= thr) { left = i; miss = 0; } else { miss++; }
        }
        for (int i = peak + 1, miss = 0; i < m && miss <= gap; i++) {
            if (grp[i] >= thr) { right = i; miss = 0; } else { miss++; }
        }
        r.width = (right - left + 1) * groupHz;

        // carrier: the peak clearly above the rest of the occupied band
        std::vector<float> rest;
        for (int i = left; i <= right; i++) {
            if (std::abs(i - peak) > 1) { rest.push_back(grp[i]); }
        }
        float restMed = noise;
        if (!rest.empty()) {
            std::nth_element(rest.begin(), rest.begin() + rest.size() / 2, rest.end());
            restMed = rest[rest.size() / 2];
        }
        r.carrier = (grp[peak] - restMed) >= 10.0f && r.width > 1500.0;

        // where the tuned frequency sits in the band (0 = low edge, 1 = high edge)
        const double fl = freqOf(left) - groupHz / 2, fr = freqOf(right) + groupHz / 2;
        const double pos = (freq - fl) / std::max(1.0, fr - fl);
        r.center = (fl + fr) / 2;

        char buf[96];
        const double kHz = r.width / 1000.0;
        if (r.width >= 80000.0) {
            r.mode = WFM;
            snprintf(buf, sizeof(buf), "Wide FM (%.0f kHz wide)", kHz);
        }
        else if (r.width < 600.0) {
            r.mode = CW;
            snprintf(buf, sizeof(buf), "Narrow carrier / CW (%.0f Hz)", r.width);
        }
        else if (r.carrier && r.width >= 3000.0 && r.width <= 14000.0) {
            r.mode = AM;
            snprintf(buf, sizeof(buf), "AM: carrier with sidebands (%.1f kHz)", kHz);
        }
        else if (!r.carrier && r.width >= 1500.0 && r.width <= 4000.0) {
            // SSB: the suppressed carrier is at the low edge for USB, high edge
            // for LSB; if the tuning doesn't tell, the usual convention
            if (pos < 0.3) { r.mode = USB; }
            else if (pos > 0.7) { r.mode = LSB; }
            else { r.mode = (freq < 10e6) ? LSB : USB; }
            snprintf(buf, sizeof(buf), "SSB, %s (%.1f kHz, no carrier)", r.mode == USB ? "upper" : "lower", kHz);
        }
        else if (r.width > 4000.0 && r.width <= 40000.0) {
            r.mode = NFM;
            snprintf(buf, sizeof(buf), "Narrow FM (%.1f kHz%s)", kHz, r.carrier ? ", carrier" : "");
        }
        else {
            snprintf(buf, sizeof(buf), "Unclear (%.1f kHz%s)", kHz, r.carrier ? ", carrier" : "");
        }
        r.text = buf;
        return r;
    }
}
