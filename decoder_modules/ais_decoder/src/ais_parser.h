#pragma once
// AIS message parser (ITU-R M.1371) and NMEA 0183 !AIVDM encoder. Standard library only.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

namespace ais {
    struct Message {
        int type = 0;
        int repeat = 0;
        uint32_t mmsi = 0;
        std::string cls;          // "A", "B", "Base", "AtoN", "SAR", ...
        bool hasPos = false;
        double lat = 0, lon = 0;
        double sog = -1, cog = -1; // knots, degrees; -1 = n/a
        int heading = -1;
        int navStatus = -1;
        int shipType = -1;
        int partNo = -1;          // type 24
        std::string name, callsign, destination;
        int imo = 0;
        std::string summary;      // human readable one line
    };

    namespace detail {
        class Bits {
        public:
            Bits(const std::vector<uint8_t>& b) : d(b) {}
            int size() const { return (int)d.size() * 8; }
            uint32_t u(int start, int len) const {
                uint32_t v = 0;
                for (int i = start; i < start + len; i++) {
                    int bit = (i < size()) ? ((d[i >> 3] >> (7 - (i & 7))) & 1) : 0;
                    v = (v << 1) | (uint32_t)bit;
                }
                return v;
            }
            int32_t s(int start, int len) const {
                uint32_t v = u(start, len);
                if (len < 32 && (v & (1u << (len - 1)))) { v |= ~((1u << len) - 1); }
                return (int32_t)v;
            }
            std::string str(int start, int len) const {
                std::string out;
                for (int i = 0; i + 6 <= len && start + i + 6 <= size(); i += 6) {
                    int c = (int)u(start + i, 6);
                    out += (char)(c < 32 ? c + 64 : c);
                }
                // '@' is padding
                size_t at = out.find('@');
                if (at != std::string::npos) { out.erase(at); }
                while (!out.empty() && out.back() == ' ') { out.pop_back(); }
                size_t f = out.find_first_not_of(' ');
                return f == std::string::npos ? std::string() : out.substr(f);
            }

        private:
            const std::vector<uint8_t>& d;
        };

        inline bool posValid(double lat, double lon) {
            return std::fabs(lat) <= 90.0 && std::fabs(lon) <= 180.0 && !(lat == 0.0 && lon == 0.0);
        }

        inline std::string fmt(const char* f, double a) {
            char buf[64];
            snprintf(buf, sizeof(buf), f, a);
            return buf;
        }
    }

    inline const char* shipTypeName(int t) {
        if (t < 0) { return ""; }
        if (t >= 20 && t <= 29) { return "WIG"; }
        switch (t) {
            case 30: return "Fishing";
            case 31: case 32: return "Towing";
            case 33: return "Dredging";
            case 34: return "Diving";
            case 35: return "Military";
            case 36: return "Sailing";
            case 37: return "Pleasure";
            case 50: return "Pilot";
            case 51: return "SAR";
            case 52: return "Tug";
            case 53: return "Port tender";
            case 54: return "Anti-pollution";
            case 55: return "Law enforcement";
            case 58: return "Medical";
            default: break;
        }
        if (t >= 40 && t <= 49) { return "High speed craft"; }
        if (t >= 60 && t <= 69) { return "Passenger"; }
        if (t >= 70 && t <= 79) { return "Cargo"; }
        if (t >= 80 && t <= 89) { return "Tanker"; }
        if (t >= 90 && t <= 99) { return "Other"; }
        return "Unknown";
    }

    inline const char* navStatusName(int s) {
        static const char* names[] = { "under way (engine)", "at anchor", "not under command", "restricted manoeuvrability",
                                       "constrained by draught", "moored", "aground", "fishing", "under way (sailing)" };
        if (s >= 0 && s <= 8) { return names[s]; }
        if (s == 14) { return "AIS-SART"; }
        return "";
    }

    // payload: message bits, MSB first. Returns false if too short to be a message.
    inline bool parse(const std::vector<uint8_t>& payload, Message& m) {
        using namespace detail;
        Bits b(payload);
        if (b.size() < 38) { return false; }
        m.type = (int)b.u(0, 6);
        m.repeat = (int)b.u(6, 2);
        m.mmsi = b.u(8, 30);
        if (m.type < 1 || m.type > 27) { return false; }
        const int n = b.size();

        auto setPos = [&](int lonStart, int latStart) {
            double lon = b.s(lonStart, 28) / 600000.0;
            double lat = b.s(latStart, 27) / 600000.0;
            if (posValid(lat, lon)) { m.hasPos = true; m.lat = lat; m.lon = lon; }
        };
        auto setSogCog = [&](int sogStart, int cogStart, int hdgStart) {
            uint32_t sog = b.u(sogStart, 10), cog = b.u(cogStart, 12), hdg = b.u(hdgStart, 9);
            if (sog != 1023) { m.sog = sog / 10.0; }
            if (cog < 3600) { m.cog = cog / 10.0; }
            if (hdg < 360) { m.heading = (int)hdg; }
        };
        auto posText = [&]() -> std::string {
            if (!m.hasPos) { return "no position"; }
            char buf[64];
            snprintf(buf, sizeof(buf), "%.5f %.5f", m.lat, m.lon);
            return buf;
        };
        auto motionText = [&]() -> std::string {
            std::string s;
            if (m.sog >= 0) { s += fmt(" SOG %.1f kn", m.sog); }
            if (m.cog >= 0) { s += fmt(" COG %.1f", m.cog); }
            if (m.heading >= 0) { s += fmt(" HDG %.0f", m.heading); }
            return s;
        };

        switch (m.type) {
            case 1: case 2: case 3:
                if (n < 149) { return false; }
                m.cls = "A";
                m.navStatus = (int)b.u(38, 4);
                setPos(61, 89);
                setSogCog(50, 116, 128);
                m.summary = "Position A: " + posText() + motionText();
                if (navStatusName(m.navStatus)[0]) { m.summary += std::string(", ") + navStatusName(m.navStatus); }
                break;
            case 4: case 11: {
                if (n < 134) { return false; }
                m.cls = m.type == 4 ? "Base" : "";
                setPos(79, 107);
                char buf[64];
                snprintf(buf, sizeof(buf), "%04u-%02u-%02u %02u:%02u:%02u UTC", b.u(38, 14), b.u(52, 4), b.u(56, 5),
                         b.u(61, 5), b.u(66, 6), b.u(72, 6));
                m.summary = std::string(m.type == 4 ? "Base station: " : "UTC response: ") + posText() + ", " + buf;
                break;
            }
            case 5:
                if (n < 420) { return false; }
                m.cls = "A";
                m.imo = (int)b.u(40, 30);
                m.callsign = b.str(70, 42);
                m.name = b.str(112, 120);
                m.shipType = (int)b.u(232, 8);
                m.destination = b.str(302, 120);
                m.summary = "Static A: " + m.name + " / " + m.callsign + ", " + shipTypeName(m.shipType);
                if (m.imo) { m.summary += ", IMO " + std::to_string(m.imo); }
                if (!m.destination.empty()) { m.summary += ", to " + m.destination; }
                {
                    uint32_t dr = b.u(294, 8);
                    if (dr) { m.summary += fmt(", draught %.1f m", dr / 10.0); }
                }
                break;
            case 9:
                if (n < 146) { return false; }
                m.cls = "SAR";
                setPos(61, 89);
                {
                    uint32_t sog = b.u(50, 10), cog = b.u(116, 12);
                    if (sog != 1023) { m.sog = sog; }
                    if (cog < 3600) { m.cog = cog / 10.0; }
                }
                m.summary = "SAR aircraft: " + posText() + motionText() + fmt(", alt %.0f m", b.u(38, 12));
                break;
            case 18:
                if (n < 140) { return false; }
                m.cls = "B";
                setPos(57, 85);
                setSogCog(46, 112, 124);
                m.summary = "Position B: " + posText() + motionText();
                break;
            case 19:
                if (n < 301) { return false; }
                m.cls = "B";
                setPos(57, 85);
                setSogCog(46, 112, 124);
                m.name = b.str(143, 120);
                m.shipType = (int)b.u(263, 8);
                m.summary = "Extended B: " + m.name + ", " + shipTypeName(m.shipType) + ", " + posText() + motionText();
                break;
            case 21: {
                if (n < 268) { return false; }
                m.cls = "AtoN";
                int aid = (int)b.u(38, 5);
                m.name = b.str(43, 120);
                if (n > 272) { m.name += b.str(272, std::min(88, (n - 272) / 6 * 6)); }
                setPos(164, 192);
                bool virt = b.u(269, 1);
                m.summary = "Aid to navigation: " + m.name + " (type " + std::to_string(aid) + (virt ? ", virtual" : "") + "), " + posText();
                break;
            }
            case 24:
                m.cls = "B";
                m.partNo = (int)b.u(38, 2);
                if (m.partNo == 0) {
                    if (n < 160) { return false; }
                    m.name = b.str(40, 120);
                    m.summary = "Static B part A: " + m.name;
                }
                else if (m.partNo == 1) {
                    if (n < 162) { return false; }
                    m.shipType = (int)b.u(40, 8);
                    m.callsign = b.str(90, 42);
                    m.summary = "Static B part B: " + m.callsign + ", " + shipTypeName(m.shipType);
                }
                else { m.summary = "Static B (invalid part)"; }
                break;
            case 27: {
                if (n < 95) { return false; }
                m.cls = "A";
                m.navStatus = (int)b.u(40, 4);
                double lon = b.s(44, 18) / 600.0, lat = b.s(62, 17) / 600.0;
                if (posValid(lat, lon)) { m.hasPos = true; m.lat = lat; m.lon = lon; }
                uint32_t sog = b.u(79, 6), cog = b.u(85, 9);
                if (sog != 63) { m.sog = sog; }
                if (cog != 511) { m.cog = cog; }
                m.summary = "Long range position: " + posText() + motionText();
                break;
            }
            default: {
                static const char* names[28] = { "", "", "", "", "", "", "Binary addressed", "Binary ack", "Binary broadcast",
                                                 "", "UTC inquiry", "", "Safety addressed", "Safety ack", "Safety broadcast",
                                                 "Interrogation", "Assignment", "DGNSS", "", "", "Data link mgmt", "",
                                                 "Channel mgmt", "Group assignment", "", "Single slot binary",
                                                 "Multi slot binary", "" };
                m.summary = std::string("Type ") + std::to_string(m.type) + " " + names[m.type];
                if (m.type == 14 && n > 40) { m.summary += ": " + b.str(40, (n - 40) / 6 * 6); }
                break;
            }
        }
        return true;
    }

    // NMEA !AIVDM sentences (with CRLF stripped), channel "A", "B" or "".
    inline std::vector<std::string> toNmea(const std::vector<uint8_t>& payload, const std::string& channel, int seqId) {
        const int nbits = (int)payload.size() * 8;
        std::string armored;
        for (int i = 0; i < nbits; i += 6) {
            int v = 0;
            for (int k = 0; k < 6; k++) {
                int bi = i + k;
                int bit = bi < nbits ? ((payload[bi >> 3] >> (7 - (bi & 7))) & 1) : 0;
                v = (v << 1) | bit;
            }
            char c = (char)(v + 48);
            if (c > 87) { c += 8; }
            armored += c;
        }
        int fill = (6 - nbits % 6) % 6;
        const size_t maxChars = 60;
        int count = (int)((armored.size() + maxChars - 1) / maxChars);
        std::vector<std::string> out;
        for (int i = 0; i < count; i++) {
            std::string body = "AIVDM," + std::to_string(count) + "," + std::to_string(i + 1) + "," +
                               (count > 1 ? std::to_string(seqId % 10) : std::string()) + "," + channel + "," +
                               armored.substr(i * maxChars, maxChars) + "," + std::to_string(i == count - 1 ? fill : 0);
            uint8_t cs = 0;
            for (char c : body) { cs ^= (uint8_t)c; }
            char buf[8];
            snprintf(buf, sizeof(buf), "*%02X", cs);
            out.push_back("!" + body + buf);
        }
        return out;
    }
}
