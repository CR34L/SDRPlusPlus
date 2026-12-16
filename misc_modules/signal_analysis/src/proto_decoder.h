#pragma once
#include <vector>
#include <string>
#include <cstdint>
#include <cstdio>
#include <algorithm>
#include <json.hpp>

// A small, modular decoder layer for the simple digital protocols on 433/868 MHz
// (sensors, remotes, meters). rtl_433 slices a burst into raw bit rows like
// "{40}8f4a2c0155"; this turns those bits into named fields the user defines once
// (ID, button, temperature, ...), the way rtl_433's built-in device decoders do.
//
// A decoder is: the rtl_433 flex spec that produces the bits (reused unchanged),
// an optional minimum bit length, an optional fixed prefix the row must start with
// (sync/preamble, as hex), and a list of fields. Everything is plain data, saved as
// JSON in the module config, and the field extraction is tested on bit strings with
// no radio involved.
namespace proto_decoder {

    struct Field {
        std::string name;
        int start = 0;            // bit offset from the first bit of the row (MSB first)
        int len = 1;              // number of bits
        std::string type = "uint"; // uint | int | bool | hex
        double scale = 1.0;       // value = raw * scale + offset  (uint/int)
        double offset = 0.0;
        std::string unit;         // shown after the value, e.g. "C", "%"
    };

    struct Decoder {
        std::string name;
        std::string spec;         // rtl_433 -X flex spec (modulation + timing)
        int minBits = 0;          // rows shorter than this are ignored (0 = any)
        std::string prefixHex;    // row must start with these bits (hex), "" = any
        std::vector<Field> fields;
    };

    // "{40}8f4a2c0155" or "8f4a..." (bit count optional) -> MSB-first bit vector
    inline std::vector<uint8_t> parseRow(const std::string& row) {
        std::vector<uint8_t> bits;
        size_t i = 0;
        int count = -1;
        if (i < row.size() && row[i] == '{') {
            size_t e = row.find('}', i);
            if (e != std::string::npos) {
                count = atoi(row.substr(i + 1, e - i - 1).c_str());
                i = e + 1;
            }
        }
        for (; i < row.size(); i++) {
            const char c = row[i];
            int nib;
            if (c >= '0' && c <= '9') { nib = c - '0'; }
            else if (c >= 'a' && c <= 'f') { nib = c - 'a' + 10; }
            else if (c >= 'A' && c <= 'F') { nib = c - 'A' + 10; }
            else { continue; }
            for (int b = 3; b >= 0; b--) { bits.push_back((nib >> b) & 1); }
        }
        if (count >= 0 && count <= (int)bits.size()) { bits.resize(count); }
        return bits;
    }

    // read len bits from start as an unsigned integer (MSB first)
    inline uint64_t readBits(const std::vector<uint8_t>& bits, int start, int len) {
        uint64_t v = 0;
        for (int i = 0; i < len; i++) {
            const int idx = start + i;
            v = (v << 1) | (idx >= 0 && idx < (int)bits.size() ? bits[idx] : 0);
        }
        return v;
    }

    inline std::string toHex(const std::vector<uint8_t>& bits, int start, int len) {
        std::string s;
        for (int i = 0; i < len; i += 4) {
            int nib = 0, got = 0;
            for (int b = 0; b < 4 && i + b < len; b++) {
                const int idx = start + i + b;
                nib = (nib << 1) | (idx >= 0 && idx < (int)bits.size() ? bits[idx] : 0);
                got++;
            }
            nib <<= (4 - got);  // left-align a short final nibble
            s += "0123456789abcdef"[nib & 0xf];
        }
        return s;
    }

    // does the row begin with the decoder's prefix bits?
    inline bool prefixMatches(const std::vector<uint8_t>& bits, const std::string& prefixHex) {
        if (prefixHex.empty()) { return true; }
        const std::vector<uint8_t> pre = parseRow(prefixHex);
        if ((int)bits.size() < (int)pre.size()) { return false; }
        for (size_t i = 0; i < pre.size(); i++) { if (bits[i] != pre[i]) { return false; } }
        return true;
    }

    // one field -> "name=value unit"
    inline std::string formatField(const Field& f, const std::vector<uint8_t>& bits) {
        char out[128];
        if (f.type == "hex") {
            snprintf(out, sizeof(out), "%s=%s", f.name.c_str(), toHex(bits, f.start, f.len).c_str());
            return out;
        }
        if (f.type == "bool") {
            snprintf(out, sizeof(out), "%s=%d", f.name.c_str(), (int)(readBits(bits, f.start, f.len) != 0));
            return out;
        }
        int64_t raw = (int64_t)readBits(bits, f.start, f.len);
        if (f.type == "int" && f.len > 0 && f.len < 64) {
            const uint64_t sign = 1ull << (f.len - 1);
            if ((uint64_t)raw & sign) { raw -= (int64_t)(sign << 1); }  // two's complement
        }
        const double v = raw * f.scale + f.offset;
        if (f.scale == 1.0 && f.offset == 0.0) {
            snprintf(out, sizeof(out), "%s=%lld%s%s", f.name.c_str(), (long long)raw, f.unit.empty() ? "" : " ", f.unit.c_str());
        }
        else {
            snprintf(out, sizeof(out), "%s=%.3g%s%s", f.name.c_str(), v, f.unit.empty() ? "" : " ", f.unit.c_str());
        }
        return out;
    }

    // apply a decoder to one bit row; "" if it does not match (too short / wrong prefix)
    inline std::string applyRow(const Decoder& d, const std::vector<uint8_t>& bits) {
        if ((int)bits.size() < d.minBits) { return ""; }
        if (!prefixMatches(bits, d.prefixHex)) { return ""; }
        std::string s;
        for (const auto& f : d.fields) {
            if (f.start + f.len > (int)bits.size()) { continue; }  // field runs past the row
            s += (s.empty() ? "" : ", ") + formatField(f, bits);
        }
        return s;
    }

    // apply to a block of rows (one per line, with or without "{N}"); the distinct
    // decoded lines, so repeats of the same telegram collapse to one
    inline std::string applyRows(const Decoder& d, const std::string& rows) {
        std::vector<std::string> seen;
        std::string out;
        size_t p = 0;
        while (p < rows.size()) {
            size_t e = rows.find('\n', p);
            if (e == std::string::npos) { e = rows.size(); }
            std::string row = rows.substr(p, e - p);
            p = e + 1;
            // a row may be a list "{40}ab, {40}cd"
            size_t q = 0;
            while (q < row.size()) {
                size_t comma = row.find(',', q);
                if (comma == std::string::npos) { comma = row.size(); }
                std::string one = row.substr(q, comma - q);
                q = comma + 1;
                // trim
                while (!one.empty() && (one.front() == ' ' || one.front() == '[' || one.front() == ']')) { one.erase(one.begin()); }
                while (!one.empty() && (one.back() == ' ' || one.back() == '[' || one.back() == ']')) { one.pop_back(); }
                if (one.empty()) { continue; }
                const std::string r = applyRow(d, parseRow(one));
                if (!r.empty() && std::find(seen.begin(), seen.end(), r) == seen.end()) {
                    seen.push_back(r);
                    out += d.name + ": " + r + "\n";
                }
            }
        }
        return out;
    }

    inline nlohmann::json toJson(const Decoder& d) {
        nlohmann::json j;
        j["spec"] = d.spec;
        if (d.minBits) { j["minBits"] = d.minBits; }
        if (!d.prefixHex.empty()) { j["prefix"] = d.prefixHex; }
        nlohmann::json jf = nlohmann::json::array();
        for (const auto& f : d.fields) {
            nlohmann::json o;
            o["name"] = f.name;
            o["start"] = f.start;
            o["len"] = f.len;
            o["type"] = f.type;
            if (f.scale != 1.0) { o["scale"] = f.scale; }
            if (f.offset != 0.0) { o["offset"] = f.offset; }
            if (!f.unit.empty()) { o["unit"] = f.unit; }
            jf.push_back(o);
        }
        if (!jf.empty()) { j["fields"] = jf; }
        return j;
    }

    // accepts either a bare spec string (old config) or the full object
    inline Decoder fromJson(const std::string& name, const nlohmann::json& j) {
        Decoder d;
        d.name = name;
        if (j.is_string()) { d.spec = j.get<std::string>(); return d; }
        if (j.contains("spec") && j["spec"].is_string()) { d.spec = j["spec"].get<std::string>(); }
        if (j.contains("minBits")) { d.minBits = j["minBits"].get<int>(); }
        if (j.contains("prefix") && j["prefix"].is_string()) { d.prefixHex = j["prefix"].get<std::string>(); }
        if (j.contains("fields") && j["fields"].is_array()) {
            for (const auto& o : j["fields"]) {
                Field f;
                if (o.contains("name")) { f.name = o["name"].get<std::string>(); }
                if (o.contains("start")) { f.start = o["start"].get<int>(); }
                if (o.contains("len")) { f.len = o["len"].get<int>(); }
                if (o.contains("type")) { f.type = o["type"].get<std::string>(); }
                if (o.contains("scale")) { f.scale = o["scale"].get<double>(); }
                if (o.contains("offset")) { f.offset = o["offset"].get<double>(); }
                if (o.contains("unit")) { f.unit = o["unit"].get<std::string>(); }
                d.fields.push_back(f);
            }
        }
        return d;
    }
}
