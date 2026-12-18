#pragma once
// Offline VDL Mode 2 decoder for Signal Analysis. Standard library only (vdl2_dsp.h uses no SDR++ headers).
#include <complex>
#include <cstdio>
#include <map>
#include <set>
#include <string>
#include <vector>
#include "vdl2_dsp.h"

namespace vdl2_decoder_offline {

struct Result {
    bool synced = false;
    int framesOk = 0, framesBad = 0;
    std::string system;
    std::string label;
    std::string text;
};

// One line per frame: "3C6544 > GS 10A3B2 I ACARS .D-AIBC H1 LH1234: text"
inline std::string frameLine(const vdl2::Frame& f) {
    std::string s = vdl2::addrString(f.src, f.srcType) + " > " + vdl2::addrString(f.dst, f.dstType) + " " + f.type;
    if (!f.payloadType.empty()) { s += " " + f.payloadType; }
    if (f.payloadType == "ACARS") {
        if (!f.reg.empty()) { s += " ." + f.reg; }
        if (!f.label.empty()) { s += " " + f.label; }
        if (!f.flight.empty()) { s += " " + f.flight; }
        if (!f.text.empty()) { s += ": " + f.text; }
    }
    return s;
}

inline Result decode(const std::complex<float>* iq, size_t n, double fs) {
    Result r;
    r.system = "VDL Mode 2";
    if (!iq || n == 0 || !(fs > 0)) { return r; }

    vdl2::Receiver rx;
    std::vector<vdl2::Frame> frames;
    rx.onFrame = [&](const vdl2::Frame& f) { frames.push_back(f); };

    vdl2::Resampler rs(fs);
    std::vector<std::complex<float>> buf;
    const size_t CHUNK = 65536;
    for (size_t off = 0; off < n; off += CHUNK) {
        buf.clear();
        rs.process(iq + off, std::min(CHUNK, n - off), buf);
        rx.process(buf.data(), buf.size());
    }
    // flush: push some silence so bursts ending at the end of the recording complete
    std::vector<std::complex<float>> zeros(4096, 0);
    buf.clear();
    rs.process(zeros.data(), zeros.size(), buf);
    rx.process(buf.data(), buf.size());

    r.framesOk = (int)rx.framesOk;
    r.framesBad = (int)(rx.framesBad + rx.burstsBad);
    r.synced = rx.framesOk > 0;
    for (auto& f : frames) { r.text += frameLine(f) + "\n"; }

    if (r.synced) {
        // label: aircraft (registration if known) and whether it talks to a ground station
        std::string ac, reg, gs;
        for (auto& f : frames) {
            if (f.srcType == vdl2::ADDR_AIRCRAFT && ac.empty()) { ac = vdl2::addrString(f.src, f.srcType); }
            if (f.dstType == vdl2::ADDR_AIRCRAFT && ac.empty()) { ac = vdl2::addrString(f.dst, f.dstType); }
            if (!f.reg.empty() && reg.empty()) { reg = f.reg; }
            if (f.srcIsGround() && gs.empty()) { gs = vdl2::addrString(f.src, f.srcType); }
            if (f.dstIsGround() && gs.empty()) { gs = vdl2::addrString(f.dst, f.dstType); }
        }
        if (!reg.empty()) { r.label = "VDL2 ." + reg; }
        else if (!ac.empty()) { r.label = "VDL2 " + ac + (gs.empty() ? "" : ">GS"); }
        else if (!gs.empty()) { r.label = "VDL2 " + gs; }
        else { r.label = "VDL2"; }
        if (r.label.size() > 40) { r.label.resize(40); }
    }
    return r;
}

} // namespace vdl2_decoder_offline
