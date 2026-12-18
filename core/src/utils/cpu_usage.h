#pragma once
// CPU usage of this process and its child processes (nothing else on the
// system), sampled about once a second.
// percent(): like Activity Monitor / top, 100 % = one fully used core.
#include <algorithm>
#include <chrono>
#include <cstring>
#include <thread>
#include <vector>
#ifdef _WIN32
#include <windows.h>
#else
#include <sys/resource.h>
#include <unistd.h>
#endif
#ifdef __APPLE__
#include <libproc.h>
#include <mach/mach_time.h>
#endif
#ifdef __linux__
#include <dirent.h>
#include <cstdio>
#include <cstdlib>
#endif

namespace cpu_usage {
#ifdef __APPLE__
    // CPU seconds of the running descendants of pid (recursive)
    inline double childrenCpuSeconds(pid_t pid, int depth = 0) {
        if (depth > 8) { return 0.0; }
        static mach_timebase_info_data_t tb = [] { mach_timebase_info_data_t t; mach_timebase_info(&t); return t; }();
        std::vector<pid_t> kids(256);
        int n = proc_listchildpids(pid, kids.data(), (int)(kids.size() * sizeof(pid_t)));
        if (n <= 0) { return 0.0; }
        n = std::min<int>(n, (int)kids.size());
        double sum = 0.0;
        for (int i = 0; i < n; i++) {
            struct proc_taskinfo ti;
            if (proc_pidinfo(kids[i], PROC_PIDTASKINFO, 0, &ti, sizeof(ti)) == (int)sizeof(ti)) {
                // pti_total_* are in Mach absolute time units
                sum += (double)(ti.pti_total_user + ti.pti_total_system) * tb.numer / tb.denom * 1e-9;
            }
            sum += childrenCpuSeconds(kids[i], depth + 1);
        }
        return sum;
    }
#elif defined(__linux__)
    // CPU seconds of the running descendants of pid, from /proc/<pid>/stat
    inline double childrenCpuSeconds(pid_t root, int = 0) {
        static const double hz = (double)sysconf(_SC_CLK_TCK);
        std::vector<std::pair<pid_t, pid_t>> procs; // pid, ppid
        std::vector<double> secs;
        DIR* d = opendir("/proc");
        if (!d) { return 0.0; }
        while (struct dirent* e = readdir(d)) {
            pid_t pid = (pid_t)atoi(e->d_name);
            if (pid <= 0) { continue; }
            char path[64], buf[1024];
            snprintf(path, sizeof(path), "/proc/%d/stat", pid);
            FILE* f = fopen(path, "r");
            if (!f) { continue; }
            size_t len = fread(buf, 1, sizeof(buf) - 1, f);
            fclose(f);
            buf[len] = 0;
            char* p = strrchr(buf, ')'); // the command name may contain spaces
            if (!p) { continue; }
            char state; int ppid; unsigned long ut = 0, st = 0;
            if (sscanf(p + 2, "%c %d %*d %*d %*d %*d %*u %*u %*u %*u %*u %lu %lu", &state, &ppid, &ut, &st) != 4) { continue; }
            procs.push_back({ pid, (pid_t)ppid });
            secs.push_back((ut + st) / hz);
        }
        closedir(d);
        std::vector<pid_t> tree{ root };
        double sum = 0.0;
        for (size_t i = 0; i < tree.size(); i++) {
            for (size_t j = 0; j < procs.size(); j++) {
                if (procs[j].second == tree[i]) { tree.push_back(procs[j].first); sum += secs[j]; }
            }
        }
        return sum;
    }
#endif

    // CPU time (user + system) used by this process and its children so far, in seconds
    inline double processCpuSeconds() {
#ifdef _WIN32
        FILETIME c, e, k, u;
        if (!GetProcessTimes(GetCurrentProcess(), &c, &e, &k, &u)) { return 0.0; }
        auto ft = [](const FILETIME& f) { return (double)(((unsigned long long)f.dwHighDateTime << 32) | f.dwLowDateTime) * 1e-7; };
        return ft(k) + ft(u);
#else
        auto tv = [](const struct rusage& r) {
            return (double)r.ru_utime.tv_sec + r.ru_utime.tv_usec * 1e-6 + (double)r.ru_stime.tv_sec + r.ru_stime.tv_usec * 1e-6;
        };
        struct rusage self, kids;
        double sum = 0.0;
        if (getrusage(RUSAGE_SELF, &self) == 0) { sum += tv(self); }
        if (getrusage(RUSAGE_CHILDREN, &kids) == 0) { sum += tv(kids); } // children that have exited
#if defined(__APPLE__) || defined(__linux__)
        sum += childrenCpuSeconds(getpid());                             // children still running
#endif
        return sum;
#endif
    }

    inline int coreCount() {
        static int n = std::max(1u, std::thread::hardware_concurrency());
        return n;
    }

    // Call from the UI thread; updates once per second (Windows: this process only)
    inline float percent() {
        using clock = std::chrono::steady_clock;
        static clock::time_point lastWall = clock::now();
        static double lastCpu = processCpuSeconds();
        static float value = 0.0f;
        auto now = clock::now();
        double wall = std::chrono::duration<double>(now - lastWall).count();
        if (wall >= 1.0) {
            double cpu = processCpuSeconds();
            // a running child that exits without being reaped drops out of the sum
            value = (float)(std::max(0.0, cpu - lastCpu) / wall * 100.0);
            lastCpu = cpu;
            lastWall = now;
        }
        return value;
    }
}
