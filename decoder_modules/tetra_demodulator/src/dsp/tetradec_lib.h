#pragma once
// Per-instance loader for the TETRA C decoder (osmo-tetra + ETSI ACELP codec).
//
// The C decoder keeps state in globals (t_phy_state, the cell data incl. the
// scrambling code, the speech decoder state, ...), written for one decoder per
// process. SDR++ runs all module instances in one process, so the decoder is
// built as its own shared library (libtetradec) and every module instance loads
// a private copy of it: dlopen() on a copied file gives a separate image with
// its own globals, so several carriers can be decoded in parallel without
// touching the decoder/codec sources.

#include <dlfcn.h>
#include <string>
#include <vector>
#include <cstdio>
#include <cstdlib>
#include <unistd.h>
#include <fcntl.h>
#include <utils/flog.h>

struct tetra_mac_state;
struct tetra_crypto_state;
struct tetra_rx_state;

namespace dsp {
    class TetraDecLib {
    public:
        void (*mac_state_init)(struct tetra_mac_state*) = nullptr;
        void (*crypto_state_init)(struct tetra_crypto_state*) = nullptr;
        void (*init_decod_tetra)(void) = nullptr;
        int (*burst_sync_in)(struct tetra_rx_state*, uint8_t*, unsigned int) = nullptr;

        ~TetraDecLib() { unload(); }

        bool loaded() const { return handle != nullptr; }

        bool load() {
            if (handle) { return true; }
            std::string src = findLibrary();
            if (src.empty()) {
                flog::error("TETRA: decoder library {0} not found next to the module or in ../Frameworks", LIB_NAME);
                return false;
            }

            // Private copy -> separate image with its own globals
            std::string tmpl = tempDir() + "/sdrpp-tetradec-XXXXXX" + LIB_EXT;
            std::vector<char> path(tmpl.begin(), tmpl.end());
            path.push_back(0);
            int fd = mkstemps(path.data(), (int)strlen(LIB_EXT));
            if (fd < 0) {
                flog::error("TETRA: cannot create a temporary copy of {0}", src);
                return false;
            }
            bool copied = copyFile(src, fd);
            close(fd);
            if (copied) { handle = dlopen(path.data(), RTLD_NOW | RTLD_LOCAL); }
            if (!handle) { flog::error("TETRA: cannot load decoder library copy: {0}", copied ? dlerror() : "copy failed"); }
            unlink(path.data()); // stays mapped while loaded
            if (!handle) { return false; }

            mac_state_init = (void (*)(struct tetra_mac_state*))dlsym(handle, "tetra_mac_state_init");
            crypto_state_init = (void (*)(struct tetra_crypto_state*))dlsym(handle, "tetra_crypto_state_init");
            init_decod_tetra = (void (*)(void))dlsym(handle, "Init_Decod_Tetra");
            burst_sync_in = (int (*)(struct tetra_rx_state*, uint8_t*, unsigned int))dlsym(handle, "tetra_burst_sync_in");
            if (!mac_state_init || !crypto_state_init || !init_decod_tetra || !burst_sync_in) {
                flog::error("TETRA: decoder library {0} lacks an expected symbol", src);
                unload();
                return false;
            }
            return true;
        }

        void unload() {
            if (handle) { dlclose(handle); }
            handle = nullptr;
            mac_state_init = nullptr;
            crypto_state_init = nullptr;
            init_decod_tetra = nullptr;
            burst_sync_in = nullptr;
        }

        // Address of a global inside this instance's copy (used by tests)
        void* symbol(const char* name) { return handle ? dlsym(handle, name) : nullptr; }

    private:
#ifdef __APPLE__
        static constexpr const char* LIB_NAME = "libtetradec.dylib";
        static constexpr const char* LIB_EXT = ".dylib";
#else
        static constexpr const char* LIB_NAME = "libtetradec.so";
        static constexpr const char* LIB_EXT = ".so";
#endif

        static std::string tempDir() {
            const char* t = getenv("TMPDIR");
            std::string d = (t && *t) ? t : "/tmp";
            while (d.size() > 1 && d.back() == '/') { d.pop_back(); }
            return d;
        }

        // Look next to this module first (build tree), then in the app bundle's
        // Frameworks folder and the parent folder (Linux lib dir)
        static std::string findLibrary() {
            Dl_info info;
            if (!dladdr((void*)&TetraDecLib::findLibrary, &info) || !info.dli_fname) { return ""; }
            std::string self = info.dli_fname;
            std::string dir = self.substr(0, self.find_last_of('/'));
            const std::string candidates[] = {
                dir + "/" + LIB_NAME,
                dir + "/../Frameworks/" + LIB_NAME,
                dir + "/../" + LIB_NAME,
            };
            for (const auto& c : candidates) {
                if (access(c.c_str(), R_OK) == 0) { return c; }
            }
            return "";
        }

        static bool copyFile(const std::string& src, int outFd) {
            FILE* in = fopen(src.c_str(), "rb");
            if (!in) { return false; }
            char buf[65536];
            size_t n;
            bool ok = true;
            while ((n = fread(buf, 1, sizeof(buf), in)) > 0) {
                if (write(outFd, buf, n) != (ssize_t)n) { ok = false; break; }
            }
            fclose(in);
            return ok;
        }

        void* handle = nullptr;
    };
}
