#pragma once
// Generic AX.25 frame parser (all frame types, modulo 8 control field). GUI independent, std only.
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

namespace ax25 {
    struct Frame {
        std::string src, dst;
        std::vector<std::string> path; // digipeaters, '*' appended when has-been-repeated
        uint8_t control = 0;
        std::string kind;              // I, RR, RNR, REJ, SREJ, UI, SABM, SABME, DISC, DM, UA, FRMR, XID, TEST, U?
        char cr = '?';                 // 'C' command, 'R' response, '?' AX.25 v1 / unknown
        bool pf = false;               // poll / final bit
        int ns = -1, nr = -1;          // sequence numbers, -1 if not present
        int pid = -1;                  // protocol id, -1 if not present
        std::string info;              // information field (raw bytes)

        bool isAprs() const { return kind == "UI" && pid == 0xF0; }

        // "DST,DIGI1*,DIGI2"
        std::string via() const {
            std::string s = dst;
            for (auto& p : path) { s += "," + p; }
            return s;
        }

        // e.g. "I C P S2 R5", "RR R F R3", "SABM C P", "UI C"
        std::string typeString() const {
            std::string s = kind;
            if (cr != '?') { s += ' '; s += cr; }
            if (pf) { s += (cr == 'R') ? " F" : " P"; }
            char buf[16];
            if (ns >= 0) { snprintf(buf, sizeof(buf), " S%d", ns); s += buf; }
            if (nr >= 0) { snprintf(buf, sizeof(buf), " R%d", nr); s += buf; }
            return s;
        }
    };

    inline std::string pidName(int pid) {
        switch (pid) {
        case -1: return "";
        case 0x01: return "X.25 PLP";
        case 0x06: return "C-TCP/IP";
        case 0x07: return "U-TCP/IP";
        case 0x08: return "Segment";
        case 0xC3: return "TEXNET";
        case 0xC4: return "LQP";
        case 0xCA: return "AppleTalk";
        case 0xCB: return "AppleTalk ARP";
        case 0xCC: return "IP";
        case 0xCD: return "ARP";
        case 0xCE: return "FlexNet";
        case 0xCF: return "NET/ROM";
        case 0xF0: return "Text";
        case 0xFF: return "Escape";
        default: break;
        }
        char buf[8];
        snprintf(buf, sizeof(buf), "0x%02X", pid);
        return buf;
    }

    // Printable ASCII as is, CR/LF/TAB as \r \n \t, everything else as <XX>
    inline std::string escapeText(const std::string& in, size_t maxLen = 0) {
        std::string out;
        char buf[8];
        for (unsigned char c : in) {
            if (c >= 0x20 && c < 0x7F) { out += (char)c; }
            else if (c == '\r') { out += "\\r"; }
            else if (c == '\n') { out += "\\n"; }
            else if (c == '\t') { out += "\\t"; }
            else {
                snprintf(buf, sizeof(buf), "<%02X>", c);
                out += buf;
            }
            if (maxLen && out.size() >= maxLen) {
                out += "...";
                break;
            }
        }
        return out;
    }

    namespace detail {
        inline std::string addr(const uint8_t* a, bool& cbit, bool& last) {
            std::string call;
            for (int i = 0; i < 6; i++) {
                char c = (char)(a[i] >> 1);
                if (c != ' ') { call += c; }
            }
            int ssid = (a[6] >> 1) & 0x0F;
            if (ssid) { call += "-" + std::to_string(ssid); }
            cbit = (a[6] & 0x80) != 0;
            last = (a[6] & 0x01) != 0;
            return call;
        }
    }

    // Parse an AX.25 frame (without FCS). Returns false if the address/control fields are incomplete.
    inline bool parse(const uint8_t* d, int len, Frame& f) {
        if (len < 15) { return false; }
        bool cDst, cSrc, h, last;
        f.dst = detail::addr(d, cDst, last);
        if (last) { return false; }
        f.src = detail::addr(d + 7, cSrc, last);
        f.cr = (cDst && !cSrc) ? 'C' : (!cDst && cSrc) ? 'R' : '?';
        int pos = 14;
        while (!last) {
            if (pos + 7 > len || f.path.size() >= 8) { return false; }
            std::string digi = detail::addr(d + pos, h, last);
            f.path.push_back(h ? digi + "*" : digi);
            pos += 7;
        }
        if (pos + 1 > len) { return false; }
        uint8_t c = d[pos++];
        f.control = c;
        f.pf = (c & 0x10) != 0;
        bool hasInfo = false;
        if ((c & 0x01) == 0) {
            f.kind = "I";
            f.ns = (c >> 1) & 7;
            f.nr = (c >> 5) & 7;
            hasInfo = true;
        }
        else if ((c & 0x03) == 0x01) {
            static const char* s[] = { "RR", "RNR", "REJ", "SREJ" };
            f.kind = s[(c >> 2) & 3];
            f.nr = (c >> 5) & 7;
        }
        else {
            switch (c & 0xEF) {
            case 0x03: f.kind = "UI"; hasInfo = true; break;
            case 0x2F: f.kind = "SABM"; break;
            case 0x6F: f.kind = "SABME"; break;
            case 0x43: f.kind = "DISC"; break;
            case 0x0F: f.kind = "DM"; break;
            case 0x63: f.kind = "UA"; break;
            case 0x87: f.kind = "FRMR"; break;
            case 0xAF: f.kind = "XID"; break;
            case 0xE3: f.kind = "TEST"; break;
            default: {
                char buf[16];
                snprintf(buf, sizeof(buf), "U?%02X", c);
                f.kind = buf;
                break;
            }
            }
        }
        if (hasInfo) {
            if (pos + 1 > len) { return false; }
            f.pid = d[pos++];
        }
        if (pos < len) { f.info.assign((const char*)d + pos, len - pos); }
        return true;
    }
}
