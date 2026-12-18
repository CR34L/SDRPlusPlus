#include <config.h>
#include <utils/flog.h>
#include <fstream>

#include <filesystem>

ConfigManager::ConfigManager() {
}

ConfigManager::~ConfigManager() {
    disableAutoSave();
}

void ConfigManager::setPath(std::string file) {
    path = std::filesystem::absolute(file).string();
}

void ConfigManager::load(json def, bool lock) {
    if (lock) { mtx.lock(); }
    if (path == "") {
        flog::error("Config manager tried to load file with no path specified");
        return;
    }
    if (!std::filesystem::exists(path)) {
        flog::warn("Config file '{0}' does not exist, creating it", path);
        conf = def;
        save(false);
    }
    if (!std::filesystem::is_regular_file(path)) {
        flog::error("Config file '{0}' isn't a file", path);
        return;
    }

    try {
        std::ifstream file(path.c_str());
        file >> conf;
        file.close();
    }
    catch (const std::exception& e) {
        // Keep the broken file for inspection/recovery instead of silently losing it
        std::error_code ec;
        std::filesystem::copy_file(path, path + ".corrupt", std::filesystem::copy_options::overwrite_existing, ec);
        flog::error("Config file '{}' is corrupted, resetting it (old copy: {}.corrupt): {}", path, path, e.what());
        conf = def;
        save(false);
    }
    if (lock) { mtx.unlock(); }
}

void ConfigManager::save(bool lock) {
    if (lock) { mtx.lock(); }
    // Write to a temp file and rename it over the config: a crash mid-write
    // must never leave a truncated (empty) config behind.
    std::string tmp = path + ".tmp";
    bool ok = false;
    {
        std::ofstream file(tmp.c_str(), std::ios::trunc);
        file << conf.dump(4);
        file.flush();
        ok = file.good();
    }
    std::error_code ec;
    if (ok) { std::filesystem::rename(tmp, path, ec); }
    if (!ok || ec) {
        flog::error("Could not save config file '{}': {}", path, ec ? ec.message() : "write failed");
        std::filesystem::remove(tmp, ec);
    }
    if (lock) { mtx.unlock(); }
}

void ConfigManager::enableAutoSave() {
    if (autoSaveEnabled) { return; }
    autoSaveEnabled = true;
    termFlag = false;
    autoSaveThread = std::thread(&ConfigManager::autoSaveWorker, this);
}

void ConfigManager::disableAutoSave() {
    if (!autoSaveEnabled) { return; }
    {
        std::lock_guard<std::mutex> lock(termMtx);
        autoSaveEnabled = false;
        termFlag = true;
    }
    termCond.notify_one();
    if (autoSaveThread.joinable()) { autoSaveThread.join(); }
}

void ConfigManager::acquire() {
    mtx.lock();
}

void ConfigManager::release(bool modified) {
    changed |= modified;
    mtx.unlock();
}

void ConfigManager::autoSaveWorker() {
    while (autoSaveEnabled) {
        if (!mtx.try_lock()) {
            flog::warn("ConfigManager locked, waiting...");
            std::this_thread::sleep_for(std::chrono::milliseconds(1000));
            continue;
        }
        if (changed) {
            changed = false;
            save(false);
        }
        mtx.unlock();

        // Sleep but listen for wakeup call
        {
            std::unique_lock<std::mutex> lock(termMtx);
            termCond.wait_for(lock, std::chrono::milliseconds(1000), [this]() { return termFlag; });
        }
    }
}