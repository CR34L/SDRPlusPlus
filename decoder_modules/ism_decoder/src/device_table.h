#pragma once
// Table of devices decoded by rtl_433, grouped by model + id + channel, newest first.
// No SDR++ dependencies besides the bundled nlohmann json, so it can be tested on its own.
#include <json.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <mutex>
#include <string>
#include <vector>

class DeviceTable {
public:
    using clock = std::chrono::steady_clock;

    struct Device {
        std::string key;
        std::string model;
        std::string id;
        std::string channel;
        std::string values;   // formatted readings
        std::string raw;      // last JSON line
        double rssi = NAN;
        double snr = NAN;
        double freqMHz = NAN;
        int protocol = -1;
        uint64_t count = 0;
        clock::time_point lastSeen;
    };

    explicit DeviceTable(size_t maxDevices = 100) : maxDevices(maxDevices) {}

    // Parse one rtl_433 JSON line. Returns false if it is not a device message.
    bool addLine(const std::string& line, clock::time_point now = clock::now()) {
        nlohmann::json j;
        try {
            j = nlohmann::json::parse(line);
        }
        catch (...) {
            badLines++;
            return false;
        }
        if (!j.is_object() || !j.contains("model")) {
            badLines++;
            return false;
        }

        Device d;
        d.model = valueToString(j["model"]);
        if (j.contains("id")) { d.id = valueToString(j["id"]); }
        if (j.contains("channel")) { d.channel = valueToString(j["channel"]); }
        d.key = d.model + "\x1f" + d.id + "\x1f" + d.channel;
        d.values = formatValues(j);
        d.raw = line;
        if (j.contains("rssi") && j["rssi"].is_number()) { d.rssi = j["rssi"].get<double>(); }
        if (j.contains("snr") && j["snr"].is_number()) { d.snr = j["snr"].get<double>(); }
        if (j.contains("freq") && j["freq"].is_number()) { d.freqMHz = j["freq"].get<double>(); }
        if (j.contains("protocol") && j["protocol"].is_number()) { d.protocol = j["protocol"].get<int>(); }
        d.lastSeen = now;

        std::lock_guard<std::mutex> lck(mtx);
        auto it = std::find_if(devices.begin(), devices.end(), [&](const Device& e) { return e.key == d.key; });
        if (it != devices.end()) {
            d.count = it->count + 1;
            devices.erase(it);
        }
        else {
            d.count = 1;
        }
        devices.insert(devices.begin(), d);
        if (devices.size() > maxDevices) { devices.resize(maxDevices); }
        messages++;
        return true;
    }

    void clear() {
        std::lock_guard<std::mutex> lck(mtx);
        devices.clear();
        messages = 0;
        badLines = 0;
    }

    std::vector<Device> snapshot() {
        std::lock_guard<std::mutex> lck(mtx);
        return devices;
    }

    static std::string valueToString(const nlohmann::json& v) {
        if (v.is_string()) { return v.get<std::string>(); }
        if (v.is_boolean()) { return v.get<bool>() ? "true" : "false"; }
        if (v.is_number_integer()) { return std::to_string(v.get<long long>()); }
        if (v.is_number_unsigned()) { return std::to_string(v.get<unsigned long long>()); }
        if (v.is_number_float()) { return formatNumber(v.get<double>()); }
        return v.dump();
    }

    // up to 3 decimals, trailing zeros removed
    static std::string formatNumber(double x) {
        char buf[64];
        snprintf(buf, sizeof(buf), "%.3f", x);
        std::string s = buf;
        if (s.find('.') != std::string::npos) {
            while (s.back() == '0') { s.pop_back(); }
            if (s.back() == '.') { s.pop_back(); }
        }
        if (s == "-0") { s = "0"; }
        return s;
    }

    // Known readings first (with units), the remaining fields as key=value
    static std::string formatValues(const nlohmann::json& j) {
        struct Known { const char* key; const char* label; const char* unit; };
        static const Known known[] = {
            { "temperature_C", "", " C" },       { "temperature_F", "", " F" },
            { "temperature_1_C", "t1 ", " C" },  { "temperature_2_C", "t2 ", " C" },
            { "humidity", "", " %" },            { "pressure_hPa", "", " hPa" },
            { "pressure_kPa", "", " kPa" },      { "pressure_PSI", "", " PSI" },
            { "wind_avg_km_h", "wind ", " km/h" }, { "wind_avg_m_s", "wind ", " m/s" },
            { "wind_avg_mi_h", "wind ", " mph" }, { "wind_max_km_h", "gust ", " km/h" },
            { "wind_max_m_s", "gust ", " m/s" }, { "wind_max_mi_h", "gust ", " mph" },
            { "wind_dir_deg", "dir ", " deg" },  { "rain_mm", "rain ", " mm" },
            { "rain_in", "rain ", " in" },       { "rain_rate_mm_h", "rain ", " mm/h" },
            { "uv", "UV ", "" },                 { "light_lux", "", " lux" },
        };
        static const char* skip[] = { "time", "model", "id", "channel", "mod", "freq", "freq1", "freq2",
                                      "rssi", "snr", "noise", "protocol", "mic", "battery_ok" };
        std::string out;
        auto add = [&](const std::string& s) {
            if (!out.empty()) { out += ", "; }
            out += s;
        };
        for (const auto& k : known) {
            if (j.contains(k.key)) { add(std::string(k.label) + valueToString(j[k.key]) + k.unit); }
        }
        if (j.contains("battery_ok")) {
            const auto& b = j["battery_ok"];
            bool ok = b.is_number() ? b.get<double>() >= 0.5 : (b.is_boolean() && b.get<bool>());
            if (b.is_number() && b.get<double>() > 0.0 && b.get<double>() < 1.0) {
                add("batt " + formatNumber(b.get<double>() * 100.0) + " %");
            }
            else {
                add(ok ? "batt OK" : "batt LOW");
            }
        }
        for (auto it = j.begin(); it != j.end(); ++it) {
            const std::string& k = it.key();
            bool isKnown = std::any_of(std::begin(known), std::end(known), [&](const Known& e) { return k == e.key; });
            bool isSkipped = std::any_of(std::begin(skip), std::end(skip), [&](const char* e) { return k == e; });
            if (!isKnown && !isSkipped) { add(k + "=" + valueToString(it.value())); }
        }
        return out;
    }

    static std::string formatAge(clock::duration age) {
        long long s = std::chrono::duration_cast<std::chrono::seconds>(age).count();
        if (s < 60) { return std::to_string(s) + "s"; }
        if (s < 3600) { return std::to_string(s / 60) + "m"; }
        if (s < 86400) { return std::to_string(s / 3600) + "h"; }
        return std::to_string(s / 86400) + "d";
    }

    std::atomic<uint64_t> messages{ 0 };
    std::atomic<uint64_t> badLines{ 0 };

private:
    size_t maxDevices;
    std::mutex mtx;
    std::vector<Device> devices;
};
