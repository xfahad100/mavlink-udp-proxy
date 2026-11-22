#pragma once
// Per-session, timestamped file log shared by the tracker, VINS and the proxy.
//
//   <log_dir>/<YYYY-MM-DD>/<app>_<YYYYMMDD-HHMMSS>_p<pid>.log   one file per process start
//   <log_dir>/<app>-latest.log                                   symlink to the newest session
//
// Every line:  2026-11-22T12:46:03.412+05:00 t+123.456 WARN  component: message
//   * wall time (local, with UTC offset, ms) for humans;
//   * t+SECONDS is monotonic time since the session started. It never jumps, so
//     lines stay orderable even when a Raspberry Pi without an RTC steps its clock
//     after NTP syncs. A wall-clock step is reported by a "clock:" line.
//
// Real-time rules: log() only copies a short string into a bounded queue; a
// writer thread does all timestamp formatting and file I/O. If the queue is full (slow SD
// card) lines are DROPPED AND COUNTED instead of blocking the caller. Nothing in
// here throws into the caller or stops navigation. Requires -pthread.
#include "config.hpp"
#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <deque>
#include <dirent.h>
#include <fcntl.h>
#include <functional>
#include <mutex>
#include <string>
#include <sys/stat.h>
#include <sys/timex.h>
#include <thread>
#include <unistd.h>
#include <vector>

namespace navbridge {
enum class LogLevel { Debug = 0, Info = 1, Warn = 2, Error = 3 };

struct LogOptions {
    bool enabled = true;
    std::string dir;                        // empty: $HOME/vnav-logs, else /var/tmp/vnav-logs
    int keep_days = 14;                     // age limit (skipped while the clock is unsynced)
    uint64_t max_total_bytes = 500ULL << 20; // per app, oldest sessions deleted first
    size_t max_files = 1000;                // per app; a crash-restart loop makes many tiny files
    uint64_t max_file_bytes = 64ULL << 20;   // a session rolls to *_part2.log etc. past this
    size_t queue_lines = 8192;              // bounded; overflow drops and counts
    size_t queue_bytes = 2u << 20;
    int sync_interval_ms = 1000;            // writer fsync cadence (errors fsync at once)
    bool allow_fallback = true;             // try /tmp/vnav-logs if dir is unusable
    int write_delay_ms = 0;                 // TEST ONLY: simulate a stalled disk
    // Injectable clocks for tests; empty means the system clocks.
    std::function<int64_t()> wall_ns;
    std::function<uint64_t()> mono_ns;
    std::function<bool()> clock_synced;
};

inline std::string default_log_dir() {
    const char *home = std::getenv("HOME");
    return home && *home ? std::string(home) + "/vnav-logs" : "/var/tmp/vnav-logs";
}

class SessionLog {
    struct Entry {
        int64_t wall_ns;
        uint64_t mono_ns;
        LogLevel level;
        std::string component, message;
    };
    LogOptions opt;
    std::string app_name, file_path, base_path, root_dir, error_text;
    int fd = -1;
    int part = 1;
    uint64_t file_bytes = 0;
    int64_t start_wall = 0, wall_offset = 0;
    uint64_t start_mono = 0;
    std::mutex mu;
    std::condition_variable cv, drained_cv;
    std::deque<Entry> queue;
    size_t queued_bytes = 0;
    uint64_t dropped_pending = 0, in_flight = 0;
    std::atomic<bool> active{false};
    std::atomic<uint64_t> dropped_total{0}, written_lines{0};
    bool stopping = false;
    std::thread writer;

    int64_t now_wall() const {
        return opt.wall_ns ? opt.wall_ns()
                           : int64_t(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                         std::chrono::system_clock::now().time_since_epoch())
                                         .count());
    }
    uint64_t now_mono() const {
        return opt.mono_ns ? opt.mono_ns()
                           : uint64_t(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                          std::chrono::steady_clock::now().time_since_epoch())
                                          .count());
    }
    static bool system_synced() {
        timex tx{};
        tx.modes = 0; // read-only query
        const int r = adjtimex(&tx);
        if (r < 0)
            return true; // unknown (e.g. sandbox): do not claim it is wrong
        return r != TIME_ERROR && !(tx.status & STA_UNSYNC);
    }
    static tm local_tm(int64_t wall_ns, int *ms, long *gmtoff) {
        int64_t sec = wall_ns / 1000000000LL, rem = wall_ns % 1000000000LL;
        if (rem < 0) {
            rem += 1000000000LL;
            --sec;
        }
        const time_t t = time_t(sec);
        tm lt{};
        localtime_r(&t, &lt);
        *ms = int(rem / 1000000);
        *gmtoff = lt.tm_gmtoff;
        return lt;
    }
    static std::string stamp(int64_t wall_ns) {
        int ms = 0;
        long off = 0;
        const tm lt = local_tm(wall_ns, &ms, &off);
        char sign = off < 0 ? '-' : '+';
        off = off < 0 ? -off : off;
        char b[64];
        std::snprintf(b, sizeof(b), "%04d-%02d-%02dT%02d:%02d:%02d.%03d%c%02ld:%02ld", lt.tm_year + 1900,
                      lt.tm_mon + 1, lt.tm_mday, lt.tm_hour, lt.tm_min, lt.tm_sec, ms, sign,
                      off / 3600, (off % 3600) / 60);
        return b;
    }
    static std::string clean(const std::string &s, size_t limit) {
        std::string r;
        r.reserve(std::min(s.size(), limit) + 16);
        for (unsigned char c : s) {
            if (r.size() >= limit) {
                r += "...[truncated]";
                break;
            }
            r += (c == '\n' || c == '\r' || c == '\t') ? ' ' : (c < 32 ? '?' : char(c));
        }
        while (!r.empty() && r.back() == ' ') // "message\n" from printf-style callers
            r.pop_back();
        return r;
    }
    static const char *level_text(LogLevel l) {
        switch (l) {
        case LogLevel::Debug: return "DEBUG";
        case LogLevel::Info: return "INFO ";
        case LogLevel::Warn: return "WARN ";
        default: return "ERROR";
        }
    }
    static bool make_dirs(const std::string &path) {
        if (path.empty())
            return false;
        std::string cur;
        for (size_t i = 0; i <= path.size(); ++i) {
            if (i == path.size() || path[i] == '/') {
                if (!cur.empty() && mkdir(cur.c_str(), 0755) && errno != EEXIST)
                    return false;
            }
            if (i < path.size())
                cur += path[i];
        }
        struct stat st {};
        return stat(path.c_str(), &st) == 0 && S_ISDIR(st.st_mode);
    }
    static bool all_digits(const std::string &s, size_t from, size_t count) {
        if (s.size() < from + count)
            return false;
        for (size_t i = from; i < from + count; ++i)
            if (s[i] < '0' || s[i] > '9')
                return false;
        return true;
    }
    static bool is_date_dir(const std::string &n) {
        return n.size() == 10 && all_digits(n, 0, 4) && n[4] == '-' && all_digits(n, 5, 2) &&
               n[7] == '-' && all_digits(n, 8, 2);
    }
    static std::vector<std::string> list_dir(const std::string &path) {
        std::vector<std::string> names;
        if (DIR *d = opendir(path.c_str())) {
            while (dirent *e = readdir(d))
                if (e->d_name[0] != '.')
                    names.push_back(e->d_name);
            closedir(d);
        }
        return names;
    }
    // Deletes only this app's own "<app>_*.log" files inside YYYY-MM-DD folders.
    // The newest few sessions and the current file are never deleted, and age-based
    // deletion is skipped while the wall clock is unsynced (it could be wildly wrong).
    void prune(bool synced) const {
        struct File {
            std::string path;
            time_t mtime;
            uint64_t size;
        };
        std::vector<File> files;
        const std::string prefix = app_name + "_";
        for (const auto &day : list_dir(root_dir)) {
            if (!is_date_dir(day))
                continue;
            for (const auto &name : list_dir(root_dir + "/" + day)) {
                if (name.compare(0, prefix.size(), prefix) != 0 || name.size() < 5 ||
                    name.compare(name.size() - 4, 4, ".log") != 0)
                    continue;
                const std::string path = root_dir + "/" + day + "/" + name;
                struct stat st {};
                if (lstat(path.c_str(), &st) == 0 && S_ISREG(st.st_mode))
                    files.push_back({path, st.st_mtime, uint64_t(st.st_size)});
            }
        }
        std::sort(files.begin(), files.end(), [](const File &a, const File &b) {
            return a.mtime != b.mtime ? a.mtime < b.mtime : a.path < b.path;
        });
        const size_t protect_newest = 5;
        const size_t deletable = files.size() > protect_newest ? files.size() - protect_newest : 0;
        const time_t now = time_t(now_wall() / 1000000000LL);
        uint64_t total = 0;
        size_t remaining = files.size();
        for (const auto &f : files)
            total += f.size;
        for (size_t i = 0; i < deletable; ++i) {
            const auto &f = files[i];
            if (f.path == base_path || f.path == file_path)
                continue;
            const bool too_old = synced && opt.keep_days > 0 && now - f.mtime > time_t(opt.keep_days) * 86400;
            const bool too_big = total > opt.max_total_bytes;
            const bool too_many = remaining > opt.max_files;
            if ((too_old || too_big || too_many) && unlink(f.path.c_str()) == 0) {
                total -= std::min(total, f.size);
                --remaining;
            }
        }
        for (const auto &day : list_dir(root_dir))
            if (is_date_dir(day))
                rmdir((root_dir + "/" + day).c_str()); // only succeeds when empty
    }
    bool open_session(const std::string &dir, bool synced) {
        if (!make_dirs(dir)) {
            error_text = "cannot create " + dir + ": " + std::strerror(errno);
            return false;
        }
        int ms = 0;
        long off = 0;
        const tm lt = local_tm(start_wall, &ms, &off);
        char day[48], stampbuf[64];
        std::snprintf(day, sizeof(day), "%04d-%02d-%02d", lt.tm_year + 1900, lt.tm_mon + 1, lt.tm_mday);
        std::snprintf(stampbuf, sizeof(stampbuf), "%04d%02d%02d-%02d%02d%02d", lt.tm_year + 1900,
                      lt.tm_mon + 1, lt.tm_mday, lt.tm_hour, lt.tm_min, lt.tm_sec);
        const std::string folder = dir + "/" + day;
        if (!make_dirs(folder)) {
            error_text = "cannot create " + folder + ": " + std::strerror(errno);
            return false;
        }
        root_dir = dir;
        const std::string stem = app_name + "_" + stampbuf + "_p" + std::to_string(getpid()) +
                                 (synced ? "" : "_clock-unsynced");
        for (int attempt = 1; attempt <= 100; ++attempt) {
            const std::string path = folder + "/" + stem + (attempt > 1 ? "-" + std::to_string(attempt) : "") + ".log";
            fd = open(path.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_APPEND | O_CLOEXEC | O_NOFOLLOW, 0644);
            if (fd >= 0) {
                file_path = base_path = path;
                return true;
            }
            if (errno != EEXIST) {
                error_text = "cannot create " + path + ": " + std::strerror(errno);
                return false;
            }
        }
        error_text = "no free session file name";
        return false;
    }
    void update_latest() const {
        if (file_path.size() <= root_dir.size() + 1)
            return;
        const std::string link = root_dir + "/" + app_name + "-latest.log", tmp = link + ".tmp";
        const std::string target = file_path.substr(root_dir.size() + 1); // relative
        unlink(tmp.c_str());
        if (symlink(target.c_str(), tmp.c_str()) == 0 && rename(tmp.c_str(), link.c_str()) != 0)
            unlink(tmp.c_str());
    }
    void write_all(const std::string &data) {
        if (fd < 0)
            return;
        size_t off = 0;
        while (off < data.size()) {
            const ssize_t n = write(fd, data.data() + off, data.size() - off);
            if (n < 0 && errno == EINTR)
                continue;
            if (n <= 0) { // disk full / removed: stop writing, keep running
                close(fd);
                fd = -1;
                return;
            }
            off += size_t(n);
        }
        file_bytes += data.size();
    }
    void roll_if_needed() {
        if (fd < 0 || file_bytes < opt.max_file_bytes)
            return;
        fsync(fd);
        close(fd);
        const std::string stem = base_path.substr(0, base_path.size() - 4);
        fd = -1;
        for (int p = part + 1; p < part + 100; ++p) {
            const std::string path = stem + "_part" + std::to_string(p) + ".log";
            fd = open(path.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_APPEND | O_CLOEXEC | O_NOFOLLOW, 0644);
            if (fd >= 0) {
                part = p;
                file_path = path;
                file_bytes = 0;
                return;
            }
            if (errno != EEXIST)
                return;
        }
    }
    std::string render(const Entry &e) const {
        const double up = (int64_t(e.mono_ns) - int64_t(start_mono)) * 1e-9;
        char head[48];
        std::snprintf(head, sizeof(head), " t+%.3f ", up);
        return stamp(e.wall_ns) + head + level_text(e.level) + " " + e.component + ": " + e.message + "\n";
    }
    void writer_loop() {
        auto last_sync = std::chrono::steady_clock::now();
        for (;;) {
            std::deque<Entry> batch;
            uint64_t dropped = 0;
            bool done = false;
            {
                std::unique_lock<std::mutex> lock(mu);
                cv.wait_for(lock, std::chrono::milliseconds(std::max(50, opt.sync_interval_ms)),
                            [&] { return !queue.empty() || stopping; });
                batch.swap(queue);
                queued_bytes = 0;
                dropped = dropped_pending;
                dropped_pending = 0;
                in_flight = batch.size();
                done = stopping && batch.empty() && dropped == 0;
            }
            if (opt.write_delay_ms > 0 && !batch.empty())
                std::this_thread::sleep_for(std::chrono::milliseconds(opt.write_delay_ms));
            bool urgent = false;
            std::string out;
            for (const auto &e : batch) {
                // Wall-clock step (NTP sync, manual set): report it once, keep t+ authoritative.
                const int64_t offset = e.wall_ns - int64_t(e.mono_ns);
                if (std::llabs(offset - wall_offset) > 500000000LL) {
                    Entry note{e.wall_ns, e.mono_ns, LogLevel::Warn, "clock",
                               "wall clock stepped by " + std::to_string((offset - wall_offset) * 1e-9) +
                                   " s (NTP sync or manual set); t+ column is monotonic and unaffected"};
                    out += render(note);
                    wall_offset = offset;
                }
                out += render(e);
                urgent = urgent || e.level >= LogLevel::Error;
            }
            if (dropped) {
                const int64_t w = now_wall();
                Entry note{w, now_mono(), LogLevel::Warn, "logger",
                           "dropped " + std::to_string(dropped) + " line(s): writer could not keep up"};
                out += render(note);
            }
            if (!out.empty()) {
                write_all(out);
                roll_if_needed();
                written_lines += batch.size();
            }
            const auto now = std::chrono::steady_clock::now();
            if (fd >= 0 && !out.empty() &&
                (urgent || now - last_sync >= std::chrono::milliseconds(opt.sync_interval_ms))) {
                fsync(fd);
                last_sync = now;
            }
            {
                std::lock_guard<std::mutex> lock(mu);
                in_flight = 0;
            }
            drained_cv.notify_all();
            if (done)
                break;
        }
        if (fd >= 0) {
            fsync(fd);
            close(fd);
            fd = -1;
        }
    }

  public:
    SessionLog() = default;
    SessionLog(const SessionLog &) = delete;
    SessionLog &operator=(const SessionLog &) = delete;
    ~SessionLog() { stop(); }

    bool running() const { return active.load(); }
    const std::string &path() const { return file_path; }
    const std::string &last_error() const { return error_text; }
    uint64_t dropped() const { return dropped_total.load(); }
    uint64_t lines_written() const { return written_lines.load(); }

    // Never throws. Returns false (and logging stays off) if no directory is usable.
    bool start(const std::string &app, const LogOptions &options) {
        if (active.load())
            return true;
        opt = options;
        app_name = app;
        error_text.clear();
        file_path.clear();
        base_path.clear();
        fd = -1;
        part = 1;
        file_bytes = 0;
        if (!opt.enabled)
            return false;
        start_wall = now_wall();
        start_mono = now_mono();
        wall_offset = start_wall - int64_t(start_mono);
        const bool synced = opt.clock_synced ? opt.clock_synced() : system_synced();
        std::string dir = opt.dir.empty() ? default_log_dir() : opt.dir;
        std::string failure;
        bool ok = open_session(dir, synced);
        if (!ok && opt.allow_fallback && dir != "/tmp/vnav-logs") {
            failure = error_text;
            ok = open_session("/tmp/vnav-logs", synced);
        }
        if (!ok)
            return false;
        try {
            prune(synced);
            update_latest();
            stopping = false;
            active = true;
            writer = std::thread([this] { writer_loop(); });
        } catch (...) {
            active = false;
            if (fd >= 0)
                close(fd);
            fd = -1;
            error_text = "cannot start log writer thread";
            return false;
        }
        char host[64] = "?";
        gethostname(host, sizeof(host) - 1);
        int ms = 0;
        long off = 0;
        local_tm(start_wall, &ms, &off);
        log(LogLevel::Info, "session",
            "start app=" + app_name + " pid=" + std::to_string(getpid()) + " host=" + host +
                " file=" + file_path + " utc_offset_s=" + std::to_string(off) +
                " clock_synced=" + (synced ? "yes" : "NO (wall time may be wrong until NTP syncs; use t+)") +
                " build=" + __DATE__ + " " + __TIME__);
        if (!failure.empty())
            log(LogLevel::Warn, "session", "requested log_dir unusable (" + failure + "); using fallback " + root_dir);
        return true;
    }

    void log(LogLevel level, const std::string &component, const std::string &message) {
        if (!active.load())
            return;
        Entry e{now_wall(), now_mono(), level, clean(component, 15), clean(message, 4000)};
        const size_t cost = e.message.size() + e.component.size() + 64;
        {
            std::lock_guard<std::mutex> lock(mu);
            if (stopping)
                return;
            // Errors may use twice the space so a flood of INFO never hides a failure.
            const size_t mult = level >= LogLevel::Error ? 2 : 1;
            if (queue.size() >= opt.queue_lines * mult || queued_bytes + cost > opt.queue_bytes * mult) {
                ++dropped_pending;
                ++dropped_total;
                return;
            }
            queued_bytes += cost;
            queue.push_back(std::move(e));
        }
        cv.notify_one();
    }

    // Blocks (bounded) until everything queued so far is written. For fatal paths only.
    void flush(int timeout_ms = 1000) {
        if (!active.load())
            return;
        std::unique_lock<std::mutex> lock(mu);
        cv.notify_one();
        drained_cv.wait_for(lock, std::chrono::milliseconds(timeout_ms),
                            [&] { return queue.empty() && in_flight == 0 && dropped_pending == 0; });
    }

    void stop(const std::string &reason = "") {
        if (!active.load())
            return;
        if (!reason.empty())
            log(LogLevel::Info, "session", "end reason=" + reason);
        {
            std::lock_guard<std::mutex> lock(mu);
            stopping = true;
        }
        cv.notify_all();
        if (writer.joinable())
            writer.join();
        active = false;
    }
};

inline SessionLog &session_log() {
    static SessionLog instance;
    return instance;
}

// "Log it when it changes", throttled. Call every loop with the current value;
// it returns true when the value differs from the last logged one AND at least
// min_interval has passed since the last emit. A change held back by the throttle
// is simply seen again on a later call, so the final state is never lost; the
// number of held-back calls is available from take_suppressed().
class ChangeLog {
    std::string last_;
    bool have_ = false;
    uint64_t last_emit_ns_ = 0, min_ns_;
    uint64_t suppressed_ = 0;

  public:
    explicit ChangeLog(double min_interval_s = 0.25) : min_ns_(uint64_t(min_interval_s * 1e9)) {}
    bool changed(const std::string &value, uint64_t now_ns) {
        if (have_ && value == last_)
            return false;
        if (have_ && now_ns - last_emit_ns_ < min_ns_) {
            ++suppressed_;
            return false;
        }
        last_ = value;
        have_ = true;
        last_emit_ns_ = now_ns;
        return true;
    }
    uint64_t take_suppressed() {
        const uint64_t n = suppressed_;
        suppressed_ = 0;
        return n;
    }
};
inline void log_line(LogLevel level, const char *component, const std::string &message) {
    session_log().log(level, component, message);
}
#if defined(__GNUC__)
__attribute__((format(printf, 3, 4)))
#endif
inline void logf(LogLevel level, const char *component, const char *format, ...) {
    if (!session_log().running())
        return;
    char buffer[1024];
    va_list args;
    va_start(args, format);
    std::vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);
    session_log().log(level, component, buffer);
}

// Reads the optional log_* keys (all default sensibly). Call before Config::finish()
// so the strict unknown-key check accepts them, then pass the result to
// start_session_log() once the configuration is known to be valid.
inline LogOptions read_log_options(Config &c) {
    LogOptions o;
    o.enabled = c.boolean("log_enabled", true);
    o.dir = c.text("log_dir", "");
    o.keep_days = int(c.number("log_keep_days", 14, 1, 365));
    o.max_total_bytes = uint64_t(c.number("log_max_total_mb", 500, 10, 100000)) << 20;
    o.max_file_bytes = uint64_t(c.number("log_max_file_mb", 64, 1, 1024)) << 20;
    o.max_files = size_t(c.number("log_max_files", 1000, 10, 100000));
    return o;
}
inline bool start_session_log(const std::string &app, const LogOptions &options) {
    return session_log().start(app, options);
}
} // namespace navbridge
