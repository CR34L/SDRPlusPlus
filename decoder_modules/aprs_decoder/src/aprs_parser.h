#pragma once
// AX.25 UI frame and APRS payload parser. GUI independent.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

namespace aprs {
    struct Packet {
        // AX.25
        std::string src;
        std::string dst;
        std::vector<std::string> path; // digipeaters, '*' appended when has-been-repeated
        bool isUI = false;
        std::string info;              // raw information field

        // APRS
        std::string type = "Raw";      // Position, Mic-E, Object, Item, Status, Message, Weather, Telemetry, ...
        std::string summary;
        bool hasPos = false;
        double lat = 0.0, lon = 0.0;
        char symTable = 0, symCode = 0;
        std::string comment;
        std::string name;              // object / item name (station key if set)
        bool killed = false;
        // Message
        std::string addressee, msgText, msgId;
        bool isAck = false, isRej = false;

        std::string pathString() const {
            std::string s = dst;
            for (auto& p : path) { s += "," + p; }
            return s;
        }
    };

    namespace detail {
        inline std::string printable(const std::string& in) {
            std::string out;
            char buf[8];
            for (unsigned char c : in) {
                if (c >= 0x20 && c < 0x7F) { out += (char)c; }
                else {
                    snprintf(buf, sizeof(buf), "<%02X>", c);
                    out += buf;
                }
            }
            return out;
        }

        inline std::string trim(const std::string& s) {
            size_t a = s.find_first_not_of(' ');
            if (a == std::string::npos) { return ""; }
            size_t b = s.find_last_not_of(' ');
            return s.substr(a, b - a + 1);
        }

        inline std::string fmt(const char* f, double v) {
            char buf[64];
            snprintf(buf, sizeof(buf), f, v);
            return buf;
        }

        inline std::string posString(double lat, double lon) {
            char buf[64];
            snprintf(buf, sizeof(buf), "%.5f %c, %.5f %c", std::fabs(lat), lat >= 0 ? 'N' : 'S', std::fabs(lon), lon >= 0 ? 'E' : 'W');
            return buf;
        }

        inline bool isDigits(const std::string& s, size_t pos, size_t n) {
            if (pos + n > s.size()) { return false; }
            for (size_t i = pos; i < pos + n; i++) {
                if (s[i] < '0' || s[i] > '9') { return false; }
            }
            return true;
        }

        inline bool base91(const std::string& s, size_t pos, size_t n, long& out) {
            if (pos + n > s.size()) { return false; }
            out = 0;
            for (size_t i = pos; i < pos + n; i++) {
                int c = (unsigned char)s[i] - 33;
                if (c < 0 || c > 90) { return false; }
                out = out * 91 + c;
            }
            return true;
        }

        // Decode an AX.25 address (7 bytes). Returns callsign with SSID.
        inline std::string decodeAddr(const uint8_t* a, bool& hbit, bool& last) {
            std::string call;
            for (int i = 0; i < 6; i++) {
                char c = (char)(a[i] >> 1);
                if (c != ' ') { call += c; }
            }
            int ssid = (a[6] >> 1) & 0x0F;
            if (ssid) { call += "-" + std::to_string(ssid); }
            hbit = (a[6] & 0x80) != 0;
            last = (a[6] & 0x01) != 0;
            return call;
        }

        // Weather fields from a string like "220/004g005t077r000p000P000h50b09900"
        inline std::string parseWeather(const std::string& s) {
            std::string out;
            auto add = [&](const std::string& t) {
                if (!out.empty()) { out += ", "; }
                out += t;
            };
            size_t i = 0;
            // Leading wind direction / speed "ccc/sss"
            if (s.size() >= 7 && s[3] == '/' && (isDigits(s, 0, 3) || s.substr(0, 3) == "...") && (isDigits(s, 4, 3) || s.substr(4, 3) == "...")) {
                if (isDigits(s, 0, 3) && isDigits(s, 4, 3)) {
                    add("Wind " + std::to_string(atoi(s.substr(0, 3).c_str())) + " deg " + std::to_string(atoi(s.substr(4, 3).c_str())) + " mph");
                }
                i = 7;
            }
            while (i < s.size()) {
                char k = s[i];
                int len;
                switch (k) {
                case 'c': case 's': case 'g': case 't': case 'r': case 'p': case 'P': case 'L': case 'l': case '#': len = 3; break;
                case 'h': len = 2; break;
                case 'b': len = 5; break;
                default: len = -1; break;
                }
                if (len < 0 || i + 1 + len > s.size()) { break; }
                std::string v = s.substr(i + 1, len);
                bool valid = true;
                for (size_t j = 0; j < v.size(); j++) {
                    char c = v[j];
                    if (!((c >= '0' && c <= '9') || (c == '-' && j == 0) || c == '.' || c == ' ')) { valid = false; }
                }
                if (!valid) { break; }
                bool missing = (v.find_first_of("0123456789") == std::string::npos);
                int n = missing ? 0 : atoi(v.c_str());
                if (!missing) {
                    switch (k) {
                    case 'c': add("Wind " + std::to_string(n) + " deg"); break;
                    case 's': add("Speed " + std::to_string(n) + " mph"); break;
                    case 'g': add("Gust " + std::to_string(n) + " mph"); break;
                    case 't': add("Temp " + std::to_string(n) + " F (" + fmt("%.1f", (n - 32) * 5.0 / 9.0) + " C)"); break;
                    case 'r': add("Rain 1h " + fmt("%.2f", n / 100.0) + " in"); break;
                    case 'p': add("Rain 24h " + fmt("%.2f", n / 100.0) + " in"); break;
                    case 'P': add("Rain midnight " + fmt("%.2f", n / 100.0) + " in"); break;
                    case 'h': add("Hum " + std::to_string(n == 0 ? 100 : n) + "%"); break;
                    case 'b': add("Baro " + fmt("%.1f", n / 10.0) + " hPa"); break;
                    case 'L': add("Lum " + std::to_string(n) + " W/m2"); break;
                    case 'l': add("Lum " + std::to_string(n + 1000) + " W/m2"); break;
                    case '#': add("Rain raw " + std::to_string(n)); break;
                    default: break;
                    }
                }
                i += 1 + len;
            }
            return out;
        }

        // Extract "/A=nnnnnn" altitude (feet) from comment
        inline std::string altitudeInfo(const std::string& c) {
            size_t p = c.find("/A=");
            if (p != std::string::npos && isDigits(c, p + 3, 6)) {
                return "Alt " + std::to_string(atoi(c.substr(p + 3, 6).c_str())) + " ft";
            }
            return "";
        }

        // Parse a position at s[pos]: uncompressed (19 chars) or compressed (13 chars).
        // Fills position, symbol, comment, and summary (with extensions). Returns false if invalid.
        inline bool parsePosition(Packet& p, const std::string& s, size_t pos) {
            if (pos >= s.size()) { return false; }
            char c0 = s[pos];
            std::string ext;
            if ((c0 >= '0' && c0 <= '9') || c0 == ' ') {
                // Uncompressed: DDMM.mmN/DDDMM.mmW$
                if (pos + 19 > s.size()) { return false; }
                std::string la = s.substr(pos, 8);
                std::string lo = s.substr(pos + 9, 9);
                for (auto& c : la) { if (c == ' ') { c = '0'; } }
                for (auto& c : lo) { if (c == ' ') { c = '0'; } }
                if (!isDigits(la, 0, 4) || la[4] != '.' || !isDigits(la, 5, 2)) { return false; }
                if (!isDigits(lo, 0, 5) || lo[5] != '.' || !isDigits(lo, 6, 2)) { return false; }
                char ns = la[7], ew = lo[8];
                if ((ns != 'N' && ns != 'S') || (ew != 'E' && ew != 'W')) { return false; }
                double lat = atoi(la.substr(0, 2).c_str()) + atof(la.substr(2, 5).c_str()) / 60.0;
                double lon = atoi(lo.substr(0, 3).c_str()) + atof(lo.substr(3, 5).c_str()) / 60.0;
                if (lat > 90.0 || lon > 180.0) { return false; }
                p.lat = (ns == 'S') ? -lat : lat;
                p.lon = (ew == 'W') ? -lon : lon;
                p.symTable = s[pos + 8];
                p.symCode = s[pos + 18];
                p.hasPos = true;
                std::string rest = s.substr(pos + 19);
                // Data extensions
                if (p.symCode != '_' && rest.size() >= 7 && rest[3] == '/' && isDigits(rest, 0, 3) && isDigits(rest, 4, 3)) {
                    ext = "Course " + std::to_string(atoi(rest.substr(0, 3).c_str())) + " deg, " + std::to_string(atoi(rest.substr(4, 3).c_str())) + " kn";
                    rest = rest.substr(7);
                }
                else if (rest.size() >= 7 && rest.compare(0, 3, "PHG") == 0) {
                    ext = rest.substr(0, 7);
                    rest = rest.substr(7);
                }
                else if (rest.size() >= 7 && rest.compare(0, 3, "RNG") == 0) {
                    ext = "Range " + std::to_string(atoi(rest.substr(3, 4).c_str())) + " mi";
                    rest = rest.substr(7);
                }
                p.comment = rest;
            }
            else if (c0 == '/' || c0 == '\\' || (c0 >= 'A' && c0 <= 'Z') || (c0 >= 'a' && c0 <= 'j')) {
                // Compressed: T YYYY XXXX $ cs t
                if (pos + 13 > s.size()) { return false; }
                long y, x;
                if (!base91(s, pos + 1, 4, y) || !base91(s, pos + 5, 4, x)) { return false; }
                p.lat = 90.0 - y / 380926.0;
                p.lon = -180.0 + x / 190463.0;
                if (std::fabs(p.lat) > 90.0 || std::fabs(p.lon) > 180.0) { return false; }
                p.symTable = c0;
                p.symCode = s[pos + 9];
                p.hasPos = true;
                char c = s[pos + 10], sp = s[pos + 11], t = s[pos + 12];
                if (c != ' ') {
                    int ci = c - 33, si = sp - 33, ti = t - 33;
                    if (((ti >> 3) & 3) == 2) {
                        // GGA altitude
                        long cs = (long)ci * 91 + si;
                        ext = "Alt " + std::to_string((long)std::lround(std::pow(1.002, (double)cs))) + " ft";
                    }
                    else if (ci >= 0 && ci <= 89) {
                        int speed = (int)std::lround(std::pow(1.08, si) - 1.0);
                        if (p.symCode == '_') {
                            ext = "Wind " + std::to_string(ci * 4) + " deg " + std::to_string((int)std::lround(speed * 1.15078)) + " mph";
                        }
                        else {
                            ext = "Course " + std::to_string(ci * 4) + " deg, " + std::to_string(speed) + " kn";
                        }
                    }
                    else if (ci == '{' - 33) {
                        ext = "Range " + fmt("%.1f", 2.0 * std::pow(1.08, si)) + " mi";
                    }
                }
                p.comment = s.substr(pos + 13);
            }
            else {
                return false;
            }

            std::string sum = posString(p.lat, p.lon);
            if (p.symCode == '_') {
                // Weather station with position
                p.type = "Weather";
                std::string wx = parseWeather(p.comment);
                if (!ext.empty()) { sum += ", " + ext; }
                if (!wx.empty()) { sum += ", " + wx; }
            }
            else {
                if (!ext.empty()) { sum += ", " + ext; }
                std::string alt = altitudeInfo(p.comment);
                if (!alt.empty()) { sum += ", " + alt; }
                if (!trim(p.comment).empty()) { sum += " - " + printable(trim(p.comment)); }
            }
            p.summary = sum;
            return true;
        }

        inline void parseMicE(Packet& p) {
            const std::string& s = p.info;
            std::string d = p.dst;
            size_t dash = d.find('-');
            if (dash != std::string::npos) { d = d.substr(0, dash); }
            if (d.size() != 6 || s.size() < 9) {
                p.type = "Mic-E";
                p.summary = "Invalid Mic-E: " + printable(s);
                return;
            }
            int digits[6];
            int msgBits = 0;
            bool custom = false;
            for (int i = 0; i < 6; i++) {
                char c = d[i];
                int bit = 0;
                if (c >= '0' && c <= '9') { digits[i] = c - '0'; }
                else if (c >= 'A' && c <= 'J') { digits[i] = c - 'A'; bit = 1; custom = true; }
                else if (c == 'K') { digits[i] = 0; bit = 1; custom = true; }
                else if (c == 'L') { digits[i] = 0; }
                else if (c >= 'P' && c <= 'Y') { digits[i] = c - 'P'; bit = 1; }
                else if (c == 'Z') { digits[i] = 0; bit = 1; }
                else {
                    p.type = "Mic-E";
                    p.summary = "Invalid Mic-E destination: " + printable(s);
                    return;
                }
                if (i < 3) { msgBits = (msgBits << 1) | bit; }
            }
            bool north = (d[3] >= 'P' && d[3] <= 'Z');
            bool lonOffset = (d[4] >= 'P' && d[4] <= 'Z');
            bool west = (d[5] >= 'P' && d[5] <= 'Z');
            double lat = digits[0] * 10 + digits[1] + (digits[2] * 10 + digits[3] + (digits[4] * 10 + digits[5]) / 100.0) / 60.0;

            int lonDeg = (unsigned char)s[1] - 28;
            if (lonOffset) { lonDeg += 100; }
            if (lonDeg >= 180 && lonDeg <= 189) { lonDeg -= 80; }
            else if (lonDeg >= 190 && lonDeg <= 199) { lonDeg -= 190; }
            int lonMin = (unsigned char)s[2] - 28;
            if (lonMin >= 60) { lonMin -= 60; }
            int lonHun = (unsigned char)s[3] - 28;
            double lon = lonDeg + (lonMin + lonHun / 100.0) / 60.0;

            int sp = (unsigned char)s[4] - 28, dc = (unsigned char)s[5] - 28, se = (unsigned char)s[6] - 28;
            int speed = sp * 10 + dc / 10;
            if (speed >= 800) { speed -= 800; }
            int course = (dc % 10) * 100 + se;
            if (course >= 400) { course -= 400; }

            p.type = "Mic-E";
            p.lat = north ? lat : -lat;
            p.lon = west ? -lon : lon;
            p.hasPos = (lat <= 90.0 && lon <= 180.0);
            p.symCode = s[7];
            p.symTable = s[8];
            std::string comment = s.substr(9);

            // Optional altitude "xxx}" (base91, meters - 10000), possibly after a type byte
            std::string alt;
            for (size_t off = 0; off <= 1 && off + 4 <= comment.size(); off++) {
                long v;
                if (comment[off + 3] == '}' && base91(comment, off, 3, v)) {
                    alt = "Alt " + std::to_string(v - 10000) + " m";
                    comment = comment.substr(0, off) + comment.substr(off + 4);
                    break;
                }
            }
            // Strip leading radio type byte
            if (!comment.empty() && (comment[0] == '>' || comment[0] == ']' || comment[0] == '`' || comment[0] == '\'')) {
                comment = comment.substr(1);
            }
            p.comment = comment;

            static const char* const stdMsgs[8] = { "Emergency", "Priority", "Special", "Committed", "Returning", "In Service", "En Route", "Off Duty" };
            std::string status = custom ? ("Custom-" + std::to_string(7 - msgBits)) : stdMsgs[msgBits];
            if (msgBits == 0) { status = "Emergency"; }

            std::string sum = posString(p.lat, p.lon) + ", " + status;
            if (speed > 0 || course > 0) { sum += ", Course " + std::to_string(course) + " deg, " + std::to_string(speed) + " kn"; }
            if (!alt.empty()) { sum += ", " + alt; }
            if (!trim(comment).empty()) { sum += " - " + printable(trim(comment)); }
            p.summary = sum;
        }

        inline void parseMessage(Packet& p) {
            const std::string& s = p.info;
            if (s.size() < 11 || s[10] != ':') {
                p.type = "Message";
                p.summary = printable(s);
                return;
            }
            p.addressee = trim(s.substr(1, 9));
            std::string text = s.substr(11);
            // Telemetry definitions sent as messages
            if (text.compare(0, 5, "PARM.") == 0 || text.compare(0, 5, "UNIT.") == 0 || text.compare(0, 5, "EQNS.") == 0 || text.compare(0, 5, "BITS.") == 0) {
                p.type = "Telemetry";
                p.summary = "Definition for " + p.addressee + ": " + printable(text);
                return;
            }
            p.type = (p.addressee.compare(0, 3, "BLN") == 0) ? "Bulletin" : "Message";
            if ((text.compare(0, 3, "ack") == 0 || text.compare(0, 3, "rej") == 0) && text.size() <= 8) {
                p.isAck = (text[0] == 'a');
                p.isRej = !p.isAck;
                p.msgId = text.substr(3);
                p.type = p.isAck ? "Ack" : "Reject";
                p.summary = std::string(p.isAck ? "Ack" : "Reject") + " to " + p.addressee + " #" + printable(p.msgId);
                return;
            }
            size_t brace = text.rfind('{');
            if (brace != std::string::npos && text.size() - brace <= 6) {
                p.msgId = text.substr(brace + 1);
                // Reply-ack format "{MM}AA"
                size_t rb = p.msgId.find('}');
                if (rb != std::string::npos) { p.msgId = p.msgId.substr(0, rb); }
                text = text.substr(0, brace);
            }
            p.msgText = text;
            p.summary = "To " + p.addressee + ": " + printable(text);
            if (!p.msgId.empty()) { p.summary += " {" + printable(p.msgId) + "}"; }
        }

        inline bool parseNmea(Packet& p) {
            // $GPRMC,hhmmss,A,ddmm.mm,N,dddmm.mm,W,... or $GPGGA,hhmmss,ddmm.mm,N,dddmm.mm,W,...
            std::vector<std::string> f;
            std::string cur;
            for (char c : p.info) {
                if (c == ',' || c == '*') { f.push_back(cur); cur.clear(); }
                else { cur += c; }
            }
            f.push_back(cur);
            int li = -1;
            if (f[0].size() == 6 && f[0].compare(3, 3, "RMC") == 0 && f.size() > 6) { li = 3; }
            if (f[0].size() == 6 && f[0].compare(3, 3, "GGA") == 0 && f.size() > 5) { li = 2; }
            if (li < 0 || f[li].size() < 4 || f[li + 2].size() < 5) { return false; }
            double la = atof(f[li].c_str()), lo = atof(f[li + 2].c_str());
            double lat = std::floor(la / 100.0) + std::fmod(la, 100.0) / 60.0;
            double lon = std::floor(lo / 100.0) + std::fmod(lo, 100.0) / 60.0;
            p.lat = (f[li + 1] == "S") ? -lat : lat;
            p.lon = (f[li + 3] == "W") ? -lon : lon;
            p.hasPos = true;
            p.summary = posString(p.lat, p.lon) + " (NMEA " + f[0].substr(1) + ")";
            return true;
        }
    }

    inline void parseAprs(Packet& p);

    // Parse an AX.25 frame (without FCS). Returns false if the address field is invalid.
    inline bool parseAx25(const uint8_t* d, int len, Packet& p) {
        if (len < 15) { return false; }
        bool h, last;
        p.dst = detail::decodeAddr(d, h, last);
        p.src = detail::decodeAddr(d + 7, h, last);
        int pos = 14;
        int ndigi = 0;
        while (!last) {
            if (pos + 7 > len || ndigi >= 8) { return false; }
            std::string digi = detail::decodeAddr(d + pos, h, last);
            p.path.push_back(h ? digi + "*" : digi);
            pos += 7;
            ndigi++;
        }
        if (pos + 1 > len) { return false; }
        uint8_t control = d[pos++];
        p.isUI = ((control & 0xEF) == 0x03);
        if (p.isUI) {
            if (pos + 1 > len) { return false; }
            uint8_t pid = d[pos++];
            p.info.assign((const char*)d + pos, len - pos);
            if (pid == 0xF0) {
                parseAprs(p);
            }
            else {
                p.type = "AX.25 UI";
                char buf[32];
                snprintf(buf, sizeof(buf), "PID 0x%02X: ", pid);
                p.summary = buf + detail::printable(p.info);
            }
        }
        else {
            p.type = "AX.25";
            char buf[32];
            snprintf(buf, sizeof(buf), "Control 0x%02X", control);
            p.summary = buf;
            p.info.assign((const char*)d + pos, len - pos);
        }
        return true;
    }

    // Parse an APRS information field (p.info) given p.src/p.dst
    inline void parseAprs(Packet& p) {
        using namespace detail;
        const std::string& s = p.info;
        if (s.empty()) {
            p.type = "Empty";
            p.summary = "";
            return;
        }
        char dti = s[0];
        switch (dti) {
        case '!':
        case '=':
            p.type = "Position";
            if (!parsePosition(p, s, 1)) {
                // Some stations put the position after a short prefix; fall back to raw
                p.type = "Raw";
                p.summary = printable(s);
            }
            return;
        case '/':
        case '@':
            p.type = "Position";
            if (s.size() < 8 || !parsePosition(p, s, 8)) {
                p.type = "Raw";
                p.summary = printable(s);
            }
            return;
        case '`':
        case '\'':
        case 0x1C:
        case 0x1D:
            parseMicE(p);
            return;
        case ';': {
            p.type = "Object";
            if (s.size() < 18 || (s[10] != '*' && s[10] != '_')) {
                p.summary = printable(s);
                return;
            }
            p.name = trim(s.substr(1, 9));
            p.killed = (s[10] == '_');
            if (!parsePosition(p, s, 18)) {
                p.type = "Object";
                p.summary = printable(s);
                return;
            }
            p.summary = p.name + (p.killed ? " (killed)" : "") + ": " + p.summary;
            if (p.type == "Weather") { p.type = "Object"; }
            return;
        }
        case ')': {
            p.type = "Item";
            size_t end = s.find_first_of("!_", 1);
            if (end == std::string::npos || end < 4 || end > 10) {
                p.summary = printable(s);
                return;
            }
            p.name = trim(s.substr(1, end - 1));
            p.killed = (s[end] == '_');
            if (!parsePosition(p, s, end + 1)) {
                p.type = "Item";
                p.summary = printable(s);
                return;
            }
            p.type = "Item";
            p.summary = p.name + (p.killed ? " (killed)" : "") + ": " + p.summary;
            return;
        }
        case '>': {
            p.type = "Status";
            std::string t = s.substr(1);
            if (t.size() >= 7 && isDigits(t, 0, 6) && t[6] == 'z') { t = t.substr(7); }
            p.comment = t;
            p.summary = printable(t);
            return;
        }
        case ':':
            parseMessage(p);
            return;
        case 'T':
            if (s.size() > 2 && s[1] == '#') {
                p.type = "Telemetry";
                std::string t = s.substr(2);
                size_t c = t.find(',');
                std::string seq = (c == std::string::npos) ? t : t.substr(0, c);
                std::string vals = (c == std::string::npos) ? "" : t.substr(c + 1);
                p.summary = "Seq " + printable(seq) + ": " + printable(vals);
                return;
            }
            break;
        case '_':
            // Positionless weather: _MMDDHHMM then fields
            if (s.size() >= 9 && isDigits(s, 1, 8)) {
                p.type = "Weather";
                p.summary = parseWeather(s.substr(9));
                if (p.summary.empty()) { p.summary = printable(s); }
                return;
            }
            break;
        case '$':
            p.type = "NMEA";
            if (!parseNmea(p)) { p.summary = printable(s); }
            return;
        case '}': {
            // Third party: SRC>DST,PATH:info
            std::string inner = s.substr(1);
            size_t gt = inner.find('>');
            size_t colon = inner.find(':');
            if (gt != std::string::npos && colon != std::string::npos && gt < colon) {
                Packet q;
                q.src = inner.substr(0, gt);
                std::string hdr = inner.substr(gt + 1, colon - gt - 1);
                size_t comma = hdr.find(',');
                q.dst = hdr.substr(0, comma);
                q.info = inner.substr(colon + 1);
                parseAprs(q);
                p.type = "3rd party";
                p.name = "";
                p.hasPos = false; // position belongs to the inner station, not the gateway
                p.summary = "From " + q.src + " (" + q.type + "): " + q.summary;
                return;
            }
            break;
        }
        case '<':
            p.type = "Capabilities";
            p.summary = printable(s.substr(1));
            return;
        case '?':
            p.type = "Query";
            p.summary = printable(s);
            return;
        default:
            break;
        }
        // Unknown: show raw. Positions may also appear later in the info field ('!' within 40 chars).
        size_t bang = s.find('!');
        if (bang != std::string::npos && bang > 0 && bang < 40) {
            Packet q = p;
            if (detail::parsePosition(q, s, bang + 1)) {
                p = q;
                if (p.type == "Raw") { p.type = "Position"; }
                return;
            }
        }
        p.type = "Raw";
        p.summary = printable(s);
    }
}
