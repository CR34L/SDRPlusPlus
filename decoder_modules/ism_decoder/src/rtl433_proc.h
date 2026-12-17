#pragma once
// rtl_433 child process: IQ samples go into its stdin through a ring buffer and a
// writer thread, its stdout (JSON lines) is read by a reader thread.
// The producer (DSP thread) never blocks: when the ring buffer is full, samples are dropped.
// No SDR++ dependencies, so it can be tested on its own.
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cctype>
#include <cstdio>
#include <cstring>
#include <deque>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <spawn.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

extern char** environ;

class Rtl433Process {
public:
    using LineHandler = std::function<void(const std::string&)>;

    // ringBytes: capacity of the sample ring buffer (a multiple of 8 = one cf32 sample)
    Rtl433Process(size_t ringBytes = 2 * 1024 * 1024) : ring(ringBytes - (ringBytes % 8)) {}
    ~Rtl433Process() { stop(); }

    // Look for the rtl_433 binary in PATH and in common install locations
    // (apps started from Finder get a minimal PATH without Homebrew).
    static std::string findBinary() {
        std::vector<std::string> dirs;
        const char* path = getenv("PATH");
        if (path) {
            std::string p = path;
            size_t start = 0;
            while (start <= p.size()) {
                size_t end = p.find(':', start);
                if (end == std::string::npos) { end = p.size(); }
                if (end > start) { dirs.push_back(p.substr(start, end - start)); }
                start = end + 1;
            }
        }
        for (const char* d : { "/opt/homebrew/bin", "/usr/local/bin", "/opt/local/bin", "/usr/bin" }) { dirs.push_back(d); }
        for (const auto& d : dirs) {
            std::string f = d + "/rtl_433";
            struct stat st;
            if (stat(f.c_str(), &st) == 0 && S_ISREG(st.st_mode) && access(f.c_str(), X_OK) == 0) { return f; }
        }
        return "";
    }

    // Command line for streaming cf32 IQ on stdin. Center frequency and sample rate are
    // given in the -r spec ("433920000Hz:250k:cf32:-"); the frequency is metadata only.
    // protocolFilter: comma/space separated -R values, e.g. "19, 30" or "-78"; empty = defaults.
    static std::vector<std::string> makeArgs(const std::string& bin, double freqHz, int sampleRate, const std::string& protocolFilter) {
        char spec[96];
        snprintf(spec, sizeof(spec), "%.0fHz:%dsps:cf32:-", freqHz, sampleRate);
        std::vector<std::string> args = { bin, "-r", spec, "-F", "json", "-M", "level", "-M", "time:iso", "-M", "protocol" };
        std::string tok;
        for (size_t i = 0; i <= protocolFilter.size(); i++) {
            char c = i < protocolFilter.size() ? protocolFilter[i] : ',';
            if (isdigit((unsigned char)c) || (c == '-' && tok.empty())) {
                tok += c;
                continue;
            }
            if (!tok.empty() && tok != "-") {
                args.push_back("-R");
                args.push_back(tok);
            }
            tok.clear();
        }
        return args;
    }

    // Spawn the child. args[0] is the program path. Returns false on failure (see lastError()).
    bool start(const std::vector<std::string>& args, LineHandler onLine) {
        stop();
        int in[2] = { -1, -1 }, out[2] = { -1, -1 }, err[2] = { -1, -1 };
        auto closeAll = [&]() { for (int fd : { in[0], in[1], out[0], out[1], err[0], err[1] }) { if (fd >= 0) { close(fd); } } };
        if (pipe(in) || pipe(out) || pipe(err)) {
            setError(std::string("pipe() failed: ") + strerror(errno));
            closeAll();
            return false;
        }
        // keep the pipes out of any other child spawned by SDR++
        for (int fd : { in[0], in[1], out[0], out[1], err[0], err[1] }) { fcntl(fd, F_SETFD, FD_CLOEXEC); }

        posix_spawn_file_actions_t fa;
        posix_spawn_file_actions_init(&fa);
        posix_spawn_file_actions_adddup2(&fa, in[0], 0);
        posix_spawn_file_actions_adddup2(&fa, out[1], 1);
        posix_spawn_file_actions_adddup2(&fa, err[1], 2);
        posix_spawnattr_t attr;
        posix_spawnattr_init(&attr);
        short flags = POSIX_SPAWN_SETSIGDEF | POSIX_SPAWN_SETSIGMASK;
#ifdef POSIX_SPAWN_CLOEXEC_DEFAULT
        flags |= POSIX_SPAWN_CLOEXEC_DEFAULT; // only fds 0-2 are inherited
#endif
        posix_spawnattr_setflags(&attr, flags);
        sigset_t all, none;
        sigfillset(&all);
        sigemptyset(&none);
        posix_spawnattr_setsigdefault(&attr, &all);
        posix_spawnattr_setsigmask(&attr, &none);

        std::vector<char*> argv;
        for (const auto& a : args) { argv.push_back(const_cast<char*>(a.c_str())); }
        argv.push_back(nullptr);

        pid_t p = -1;
        int rc = posix_spawn(&p, args[0].c_str(), &fa, &attr, argv.data(), environ);
        posix_spawn_file_actions_destroy(&fa);
        posix_spawnattr_destroy(&attr);
        close(in[0]);
        close(out[1]);
        close(err[1]);
        if (rc != 0) {
            close(in[1]);
            close(out[0]);
            close(err[0]);
            setError("cannot start " + args[0] + ": " + strerror(rc));
            return false;
        }

        fdIn = in[1];
        fdOut = out[0];
        fdErr = err[0];
        fcntl(fdIn, F_SETFL, fcntl(fdIn, F_GETFL) | O_NONBLOCK);
        fcntl(fdOut, F_SETFL, fcntl(fdOut, F_GETFL) | O_NONBLOCK);
        fcntl(fdErr, F_SETFL, fcntl(fdErr, F_GETFL) | O_NONBLOCK);
#ifdef F_SETNOSIGPIPE
        fcntl(fdIn, F_SETNOSIGPIPE, 1); // writing to a dead child must not raise SIGPIPE in SDR++
#else
        signal(SIGPIPE, SIG_IGN);
#endif
        {
            std::lock_guard<std::mutex> lck(procMtx);
            pid = p;
            exitText.clear();
        }
        {
            std::lock_guard<std::mutex> lck(errMtx);
            stderrLines.clear();
        }
        {
            std::lock_guard<std::mutex> lck(ringMtx);
            ringHead = 0;
            ringSize = 0;
            accepting = true;
        }
        stopReq = false;
        handler = onLine;
        writerThread = std::thread(&Rtl433Process::writerLoop, this);
        readerThread = std::thread(&Rtl433Process::readerLoop, this);
        started = true;
        return true;
    }

    // Stop the child (SIGTERM, then SIGKILL after 1 s), reap it and join the threads.
    void stop() {
        if (!started) { return; }
        {
            std::lock_guard<std::mutex> lck(ringMtx);
            accepting = false;
            stopReq = true;
        }
        ringCnd.notify_all();
        if (writerThread.joinable()) { writerThread.join(); }
        close(fdIn);
        fdIn = -1;

        pid_t p;
        {
            std::lock_guard<std::mutex> lck(procMtx);
            p = pid;
        }
        if (p > 0) {
            kill(p, SIGTERM);
            bool reaped = false;
            for (int i = 0; i < 100 && !reaped; i++) {
                reaped = reap(false);
                if (!reaped) { std::this_thread::sleep_for(std::chrono::milliseconds(10)); }
            }
            if (!reaped) {
                kill(p, SIGKILL);
                reap(true);
            }
        }
        if (readerThread.joinable()) { readerThread.join(); }
        close(fdOut);
        close(fdErr);
        fdOut = fdErr = -1;
        started = false;
    }

    // Child spawned and not stopped (it may have died meanwhile: see isAlive())
    bool isStarted() { return started; }

    // Reaps the child if it has exited. Call regularly while started.
    bool isAlive() {
        if (!started) { return false; }
        reap(false);
        std::lock_guard<std::mutex> lck(procMtx);
        return pid > 0;
    }

    int getPid() {
        std::lock_guard<std::mutex> lck(procMtx);
        return pid;
    }

    // "exited with code N" / "killed by signal N" after the child is gone
    std::string exitDescription() {
        std::lock_guard<std::mutex> lck(procMtx);
        return exitText;
    }

    std::string lastError() {
        std::lock_guard<std::mutex> lck(procMtx);
        return error;
    }

    // Last few lines the child printed on stderr
    std::vector<std::string> stderrTail() {
        std::lock_guard<std::mutex> lck(errMtx);
        return std::vector<std::string>(stderrLines.begin(), stderrLines.end());
    }

    // Called from the DSP thread: never blocks on the pipe, drops what does not fit.
    void push(const void* data, size_t bytes) {
        std::lock_guard<std::mutex> lck(ringMtx);
        if (!accepting) { return; }
        size_t space = ring.size() - ringSize;
        size_t n = std::min(bytes, space);
        n -= n % 8;
        if (n < bytes) { droppedBytes += bytes - n; }
        if (n == 0) { return; }
        size_t tail = (ringHead + ringSize) % ring.size();
        size_t first = std::min(n, ring.size() - tail);
        memcpy(&ring[tail], data, first);
        if (n > first) { memcpy(&ring[0], (const uint8_t*)data + first, n - first); }
        ringSize += n;
        ringCnd.notify_one();
    }

    std::atomic<uint64_t> droppedBytes{ 0 };
    std::atomic<uint64_t> writtenBytes{ 0 };

private:
    void setError(const std::string& e) {
        std::lock_guard<std::mutex> lck(procMtx);
        error = e;
    }

    // waitpid wrapper; true if the child is gone (now or before)
    bool reap(bool block) {
        std::lock_guard<std::mutex> lck(procMtx);
        if (pid <= 0) { return true; }
        int st = 0;
        pid_t r;
        do { r = waitpid(pid, &st, block ? 0 : WNOHANG); } while (r < 0 && errno == EINTR);
        if (r == 0) { return false; }
        if (r == pid) {
            if (WIFEXITED(st)) { exitText = "exited with code " + std::to_string(WEXITSTATUS(st)); }
            else if (WIFSIGNALED(st)) { exitText = "killed by signal " + std::to_string(WTERMSIG(st)); }
            else { exitText = "exited"; }
        }
        else { exitText = "lost (waitpid failed)"; }
        pid = -1;
        return true;
    }

    void writerLoop() {
        std::vector<uint8_t> chunk;
        chunk.reserve(65536);
        while (true) {
            {
                std::unique_lock<std::mutex> lck(ringMtx);
                ringCnd.wait_for(lck, std::chrono::milliseconds(200), [this] { return stopReq || ringSize > 0; });
                if (stopReq) { return; }
                if (ringSize == 0) { continue; }
                size_t n = std::min<size_t>(ringSize, 65536);
                size_t first = std::min(n, ring.size() - ringHead);
                chunk.assign(ring.begin() + ringHead, ring.begin() + ringHead + first);
                if (n > first) { chunk.insert(chunk.end(), ring.begin(), ring.begin() + (n - first)); }
                ringHead = (ringHead + n) % ring.size();
                ringSize -= n;
            }
            size_t off = 0;
            while (off < chunk.size()) {
                if (stopReq) { return; }
                ssize_t w = write(fdIn, chunk.data() + off, chunk.size() - off);
                if (w > 0) {
                    off += w;
                    writtenBytes += w;
                }
                else if (w < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
                    pollfd pfd = { fdIn, POLLOUT, 0 };
                    poll(&pfd, 1, 100);
                }
                else if (w < 0 && errno == EINTR) {
                    continue;
                }
                else {
                    // child closed its stdin (died): stop feeding, the supervisor restarts it
                    std::lock_guard<std::mutex> lck(ringMtx);
                    accepting = false;
                    return;
                }
            }
        }
    }

    void readerLoop() {
        std::string bufOut, bufErr;
        pollfd pfds[2] = { { fdOut, POLLIN, 0 }, { fdErr, POLLIN, 0 } };
        char tmp[4096];
        while (!stopReq && (pfds[0].fd >= 0 || pfds[1].fd >= 0)) {
            int r = poll(pfds, 2, 200);
            if (r <= 0) { continue; }
            for (int i = 0; i < 2; i++) {
                if (pfds[i].fd < 0 || !(pfds[i].revents & (POLLIN | POLLHUP | POLLERR))) { continue; }
                std::string& buf = i ? bufErr : bufOut;
                while (true) {
                    ssize_t n = read(pfds[i].fd, tmp, sizeof(tmp));
                    if (n > 0) {
                        buf.append(tmp, n);
                        continue;
                    }
                    if (n < 0 && errno == EINTR) { continue; }
                    if (n == 0 || (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK)) {
                        pfds[i].fd = -1; // EOF: poll ignores negative fds
                        if (!buf.empty()) { buf.push_back('\n'); }
                    }
                    break;
                }
                size_t pos;
                while ((pos = buf.find('\n')) != std::string::npos) {
                    std::string line = buf.substr(0, pos);
                    buf.erase(0, pos + 1);
                    if (!line.empty() && line.back() == '\r') { line.pop_back(); }
                    if (line.empty()) { continue; }
                    if (i == 0) {
                        if (handler) { handler(line); }
                    }
                    else {
                        std::lock_guard<std::mutex> lck(errMtx);
                        stderrLines.push_back(line);
                        while (stderrLines.size() > 8) { stderrLines.pop_front(); }
                    }
                }
                // guard against a child writing endless data without newlines
                if (buf.size() > 1024 * 1024) { buf.clear(); }
            }
        }
    }

    // ring buffer (DSP thread -> writer thread)
    std::vector<uint8_t> ring;
    size_t ringHead = 0;
    size_t ringSize = 0;
    bool accepting = false;
    std::mutex ringMtx;
    std::condition_variable ringCnd;

    std::mutex procMtx;
    pid_t pid = -1;
    std::string exitText;
    std::string error;

    std::mutex errMtx;
    std::deque<std::string> stderrLines;

    int fdIn = -1, fdOut = -1, fdErr = -1;
    std::atomic<bool> stopReq{ false };
    std::atomic<bool> started{ false };
    LineHandler handler;
    std::thread writerThread;
    std::thread readerThread;
};
