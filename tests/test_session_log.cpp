// Tests the shared per-session file logger (identical copy lives in all three repos).
#include "navbridge/session_log.hpp"
#include <cassert>
#include <fstream>
#include <iostream>
#include <set>
#include <sstream>
#include <sys/time.h>
using namespace navbridge;

static std::string slurp(const std::string &path) {
    std::ifstream f(path);
    std::stringstream s;
    s << f.rdbuf();
    return s.str();
}
static std::vector<std::string> lines_of(const std::string &text) {
    std::vector<std::string> v;
    std::stringstream s(text);
    std::string l;
    while (std::getline(s, l))
        v.push_back(l);
    return v;
}
static bool has(const std::string &hay, const std::string &needle) { return hay.find(needle) != std::string::npos; }
static std::string temp_dir() {
    char t[] = "/tmp/vnav-log-test-XXXXXX";
    assert(mkdtemp(t));
    return t;
}
static std::vector<std::string> files_under(const std::string &root) {
    std::vector<std::string> out;
    if (DIR *d = opendir(root.c_str())) {
        while (dirent *e = readdir(d)) {
            if (e->d_name[0] == '.')
                continue;
            const std::string p = root + "/" + e->d_name;
            struct stat st {};
            if (lstat(p.c_str(), &st))
                continue;
            if (S_ISDIR(st.st_mode)) {
                for (auto &f : files_under(p))
                    out.push_back(f);
            } else
                out.push_back(p);
        }
        closedir(d);
    }
    std::sort(out.begin(), out.end());
    return out;
}
static int64_t epoch_ns_utc(int y, int mo, int d, int h, int mi, int s, int ms) {
    tm t{};
    t.tm_year = y - 1900; t.tm_mon = mo - 1; t.tm_mday = d; t.tm_hour = h; t.tm_min = mi; t.tm_sec = s;
    return int64_t(timegm(&t)) * 1000000000LL + int64_t(ms) * 1000000LL;
}
static void touch(const std::string &path, const std::string &body, time_t mtime) {
    std::ofstream(path) << body;
    timeval tv[2] = {{mtime, 0}, {mtime, 0}};
    assert(utimes(path.c_str(), tv) == 0);
}

int main() {
    setenv("TZ", "PKT-5", 1); // POSIX TZ string: UTC+05:00 without needing tzdata
    tzset();
    const std::string pid = std::to_string(getpid());

    // ---- 1. layout, naming, timestamp format, latest symlink --------------------------
    {
        const auto dir = temp_dir();
        int64_t wall = epoch_ns_utc(2026, 11, 22, 7, 46, 3, 412); // 12:46:03.412 at +05:00
        uint64_t mono = 5000000000ULL;
        LogOptions o;
        o.dir = dir;
        o.wall_ns = [&] { return wall; };
        o.mono_ns = [&] { return mono; };
        o.clock_synced = [] { return true; };
        SessionLog log;
        assert(log.start("proxy", o));
        mono += 1500000000ULL; wall += 1500000000LL;
        log.log(LogLevel::Warn, "nav", "hello world");
        log.stop("test");
        const auto path = log.path();
        assert(path == dir + "/2026-11-22/proxy_20261122-124603_p" + pid + ".log");
        const auto text = slurp(path);
        const auto ls = lines_of(text);
        assert(ls.size() == 3);
        assert(ls[0].rfind("2026-11-22T12:46:03.412+05:00 t+0.000 INFO  session: start app=", 0) == 0);
        assert(has(ls[0], "app=proxy pid=" + pid) && has(ls[0], "clock_synced=yes") && has(ls[0], "build="));
        assert(ls[1] == "2026-11-22T12:46:04.912+05:00 t+1.500 WARN  nav: hello world");
        assert(has(ls[2], "session: end reason=test"));
        char target[512];
        const auto n = readlink((dir + "/proxy-latest.log").c_str(), target, sizeof(target) - 1);
        assert(n > 0);
        target[n] = 0;
        assert(std::string(target) == "2026-11-22/proxy_20261122-124603_p" + pid + ".log");
        assert(slurp(dir + "/proxy-latest.log") == text); // symlink resolves
    }

    // ---- 2. every start is a separate file, even within the same second ---------------
    {
        const auto dir = temp_dir();
        LogOptions o;
        o.dir = dir;
        o.wall_ns = [] { return epoch_ns_utc(2026, 11, 22, 7, 0, 0, 0); };
        SessionLog a, b;
        assert(a.start("vins", o) && b.start("vins", o));
        a.log(LogLevel::Info, "x", "only-in-a");
        b.log(LogLevel::Info, "x", "only-in-b");
        a.stop();
        b.stop();
        assert(a.path() != b.path());
        const auto ta = slurp(a.path()), tb = slurp(b.path());
        assert(has(ta, "only-in-a") && !has(ta, "only-in-b"));
        assert(has(tb, "only-in-b") && !has(tb, "only-in-a"));
        assert(files_under(dir + "/2026-11-22").size() == 2);
    }

    // ---- 3. one log line per record: newlines/control chars removed, long text cut ----
    {
        const auto dir = temp_dir();
        LogOptions o;
        o.dir = dir;
        SessionLog log;
        assert(log.start("tracker", o));
        log.log(LogLevel::Info, "a b/very-long-component-name", "line1\nline2\r\x01ok\ttab");
        log.log(LogLevel::Info, "big", std::string(9000, 'x'));
        log.log(LogLevel::Info, "nl", "printf style message\n");
        log.stop();
        const auto ls = lines_of(slurp(log.path()));
        assert(ls.size() == 4); // start banner + three records
        assert(has(ls[1], "line1 line2 ?ok tab"));
        assert(has(ls[2], "[truncated]") && ls[2].size() < 4200 && ls[2].size() > 4000); // long JSON diagnostics fit
        assert(ls[3].size() > 10 && ls[3].back() == 'e'); // trailing newline from printf-style callers is dropped
    }

    // ---- 4. wall-clock step is reported once and t+ stays continuous ------------------
    {
        const auto dir = temp_dir();
        int64_t wall = epoch_ns_utc(2026, 1, 1, 0, 0, 0, 0);
        uint64_t mono = 1000000000ULL;
        LogOptions o;
        o.dir = dir;
        o.wall_ns = [&] { return wall; };
        o.mono_ns = [&] { return mono; };
        o.clock_synced = [] { return false; };
        SessionLog log;
        assert(log.start("proxy", o));
        assert(has(log.path(), "_clock-unsynced.log"));
        mono += 2000000000ULL; wall += 2000000000LL;
        log.log(LogLevel::Info, "t", "before step");
        log.flush();
        mono += 1000000000ULL; wall += 1000000000LL + 3600LL * 1000000000LL * 24 * 200; // NTP jumps 200 days
        log.log(LogLevel::Info, "t", "after step");
        log.stop();
        const auto text = slurp(log.path());
        assert(has(text, "clock_synced=NO"));
        assert(has(text, "clock: wall clock stepped by 17280000"));
        assert(has(text, "t+3.000 INFO  t: after step"));
        const auto step = text.find("wall clock stepped"), after = text.find("after step");
        assert(step != std::string::npos && step < after);
        assert(text.find("wall clock stepped", step + 1) == std::string::npos); // once only
    }

    // ---- 5. a stalled disk never blocks the caller; overflow is counted and reported ---
    {
        const auto dir = temp_dir();
        LogOptions o;
        o.dir = dir;
        o.queue_lines = 10;
        o.write_delay_ms = 400;
        SessionLog log;
        assert(log.start("proxy", o));
        std::this_thread::sleep_for(std::chrono::milliseconds(100)); // writer busy with the banner
        const auto t0 = std::chrono::steady_clock::now();
        for (int i = 0; i < 2000; ++i)
            log.log(LogLevel::Info, "flood", "line " + std::to_string(i));
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        assert(ms < 100); // 2000 calls while the writer is stalled for 400 ms
        assert(log.dropped() > 1500);
        log.log(LogLevel::Error, "flood", "ERROR-STILL-QUEUED"); // errors get extra headroom
        log.stop();
        const auto text = slurp(log.path());
        assert(has(text, "logger: dropped "));
        assert(has(text, "ERROR-STILL-QUEUED")); // 2x headroom: a flood of INFO cannot hide an error
    }

    // ---- 6. size roll-over stays inside the same session, nothing lost ---------------
    {
        const auto dir = temp_dir();
        LogOptions o;
        o.dir = dir;
        o.max_file_bytes = 4000;
        SessionLog log;
        assert(log.start("proxy", o));
        for (int i = 0; i < 200; ++i) {
            log.log(LogLevel::Info, "roll", "record " + std::to_string(i) + std::string(60, '.'));
            if (i % 20 == 0)
                log.flush(); // let the writer see several batches so it can roll
        }
        log.stop();
        const auto files = files_under(dir);
        std::set<std::string> logs;
        size_t records = 0;
        for (auto &f : files)
            if (has(f, "/proxy_") && f.size() > 4 && f.compare(f.size() - 4, 4, ".log") == 0 && !has(f, "-latest")) {
                logs.insert(f);
                for (auto &l : lines_of(slurp(f)))
                    records += has(l, " roll: record ");
            }
        assert(logs.size() >= 3);
        assert(records == 200 && log.dropped() == 0);
        bool saw_part2 = false;
        for (auto &f : logs)
            saw_part2 = saw_part2 || has(f, "_part2.log");
        assert(saw_part2);
    }

    // ---- 7. retention: only our own old session logs go; neighbours are untouched -----
    {
        const auto dir = temp_dir();
        const time_t now = time(nullptr);
        mkdir((dir + "/2025-01-01").c_str(), 0755);
        mkdir((dir + "/2025-02-01").c_str(), 0755);
        touch(dir + "/2025-01-01/proxy_20250101-000000_p1.log", "old", now - 90 * 86400);
        touch(dir + "/2025-01-01/vins_20250101-000000_p1.log", "other app", now - 90 * 86400);
        touch(dir + "/2025-01-01/notes.txt", "keep me", now - 90 * 86400);
        for (int i = 0; i < 6; ++i) // six recent sessions: the 5 newest are always protected
            touch(dir + "/2025-02-01/proxy_2025020" + std::to_string(i + 1) + "-000000_p1.log", "recent",
                  now - (i + 1) * 3600);
        touch(dir + "/2025-02-01/proxy_20250201-111111_p2.log", "old2", now - 60 * 86400);
        LogOptions o;
        o.dir = dir;
        o.keep_days = 14;
        o.clock_synced = [] { return true; };
        {
            SessionLog log;
            assert(log.start("proxy", o));
            log.stop();
        }
        auto exists = [](const std::string &p) { return access(p.c_str(), F_OK) == 0; };
        assert(!exists(dir + "/2025-01-01/proxy_20250101-000000_p1.log")); // aged out
        assert(!exists(dir + "/2025-02-01/proxy_20250201-111111_p2.log")); // aged out
        assert(exists(dir + "/2025-01-01/vins_20250101-000000_p1.log"));   // other app
        assert(exists(dir + "/2025-01-01/notes.txt"));                     // not ours
        assert(exists(dir + "/2025-02-01/proxy_20250201-000000_p1.log"));  // recent kept
        // Unsynced clock: age-based deletion is suspended (the clock could be anything).
        const auto dir2 = temp_dir();
        mkdir((dir2 + "/2020-01-01").c_str(), 0755);
        for (int i = 0; i < 8; ++i)
            touch(dir2 + "/2020-01-01/proxy_2020010" + std::to_string(i + 1) + "-000000_p1.log", "x", now - 900 * 86400 + i);
        o.dir = dir2;
        o.clock_synced = [] { return false; };
        {
            SessionLog log;
            assert(log.start("proxy", o));
            log.stop();
        }
        assert(exists(dir2 + "/2020-01-01/proxy_20200101-000000_p1.log"));
        // Size budget deletes oldest first but never the newest five or the live file.
        const auto dir3 = temp_dir();
        mkdir((dir3 + "/2024-05-05").c_str(), 0755);
        for (int i = 0; i < 9; ++i)
            touch(dir3 + "/2024-05-05/proxy_2024050" + std::to_string(i + 1) + "-000000_p1.log", std::string(1000, 'x'),
                  now - 1000 + i);
        o.dir = dir3;
        o.clock_synced = [] { return true; };
        o.keep_days = 365;
        o.max_total_bytes = 3000;
        {
            SessionLog log;
            assert(log.start("proxy", o));
            const auto cur = log.path();
            log.stop();
            assert(exists(cur));
        }
        size_t left = 0;
        for (auto &f : files_under(dir3))
            left += has(f, "/proxy_") && !has(f, "-latest");
        assert(left == 5); // protected newest five (4 old + the live session)
        assert(!exists(dir3 + "/2024-05-05/proxy_20240501-000000_p1.log"));
        // File-count budget: a crash-restart loop must not leave thousands of tiny session files.
        const auto dir4 = temp_dir();
        mkdir((dir4 + "/2024-06-06").c_str(), 0755);
        for (int i = 0; i < 40; ++i)
            touch(dir4 + "/2024-06-06/proxy_20240606-0000" + (i < 10 ? "0" : "") + std::to_string(i) + "_p1.log", "tiny", now - 1000 + i);
        touch(dir4 + "/2024-06-06/vins_20240606-000000_p1.log", "other app", now - 5000);
        o.dir = dir4;
        o.max_total_bytes = 500ULL << 20;
        o.max_files = 12;
        {
            SessionLog log;
            assert(log.start("proxy", o));
            log.stop();
        }
        size_t kept = 0;
        for (auto &f : files_under(dir4))
            kept += has(f, "/proxy_") && !has(f, "-latest");
        assert(kept == 12);                                                  // 11 newest old + the live session
        assert(exists(dir4 + "/2024-06-06/proxy_20240606-000039_p1.log"));   // newest kept
        assert(!exists(dir4 + "/2024-06-06/proxy_20240606-000000_p1.log"));  // oldest gone
        assert(exists(dir4 + "/2024-06-06/vins_20240606-000000_p1.log"));    // other app untouched
    }

    // ---- 8. never fatal: unusable dir -> fallback, or off without throwing ------------
    {
        LogOptions bad;
        bad.dir = "/proc/definitely/not/writable";
        bad.allow_fallback = false;
        SessionLog off;
        assert(!off.start("proxy", bad));
        assert(!off.last_error().empty() && !off.running());
        off.log(LogLevel::Error, "x", "ignored"); // must be a harmless no-op
        off.flush();
        off.stop();
        bad.allow_fallback = true;
        SessionLog fb;
        assert(fb.start("proxy", bad));
        assert(has(fb.path(), "/tmp/vnav-logs/"));
        fb.stop();
        assert(has(slurp(fb.path()), "requested log_dir unusable"));
        LogOptions disabled;
        disabled.enabled = false;
        SessionLog none;
        assert(!none.start("proxy", disabled) && !none.running());
    }

    // ---- 9. many threads: no interleaved or lost-without-count lines ------------------
    {
        const auto dir = temp_dir();
        LogOptions o;
        o.dir = dir;
        SessionLog log;
        assert(log.start("vins", o));
        std::vector<std::thread> ts;
        for (int t = 0; t < 4; ++t)
            ts.emplace_back([&, t] {
                for (int i = 0; i < 1500; ++i)
                    log.log(LogLevel::Info, "thr" + std::to_string(t), "n=" + std::to_string(i));
            });
        for (auto &t : ts)
            t.join();
        log.stop();
        size_t seen = 0;
        for (auto &l : lines_of(slurp(log.path()))) {
            assert(l.size() > 30 && l[4] == '-' && l[10] == 'T'); // every line starts with a timestamp
            seen += has(l, " thr");
        }
        assert(seen + log.dropped() == 6000);
    }

    // ---- 10. config keys: defaults, overrides, validation, strict unknown-key rule ----
    {
        const auto dir = temp_dir();
        const auto conf = dir + "/c.conf";
        std::ofstream(conf) << "log_dir = " << dir << "/logs\nlog_keep_days = 3\nlog_max_total_mb = 20\n"
                            << "log_max_file_mb = 2\nlog_enabled = true\nlog_max_files = 77\n";
        Config c(conf);
        const auto o = read_log_options(c);
        c.finish(); // all six keys were consumed -> no "unknown key" error
        assert(o.dir == dir + "/logs" && o.keep_days == 3 && o.max_total_bytes == (20ULL << 20) &&
               o.max_file_bytes == (2ULL << 20) && o.enabled && o.max_files == 77);
        std::ofstream(dir + "/d.conf") << "log_keep_days = 0\n";
        Config bad(dir + "/d.conf");
        bool threw = false;
        try { read_log_options(bad); } catch (const std::exception &) { threw = true; }
        assert(threw);
        std::ofstream(dir + "/e.conf") << "warmup_s = 2\n";
        Config plain(dir + "/e.conf");
        const auto d = read_log_options(plain);
        assert(d.enabled && d.keep_days == 14 && d.dir.empty());
    }

    // ---- 11. process-wide helpers ----------------------------------------------------
    {
        const auto dir = temp_dir();
        LogOptions o;
        o.dir = dir;
        assert(start_session_log("proxy", o));
        logf(LogLevel::Info, "helper", "value=%d text=%s", 42, "ok");
        log_line(LogLevel::Warn, "helper", "plain");
        session_log().flush();
        const auto text = slurp(session_log().path());
        assert(has(text, "helper: value=42 text=ok") && has(text, "WARN  helper: plain"));
        session_log().stop("done");
    }
    // ---- 12. ChangeLog: logs transitions, throttles flapping, never loses the final state ----
    {
        ChangeLog c(0.25);
        assert(c.changed("a", 0));                   // first value always logs
        assert(!c.changed("a", 10));                 // unchanged
        assert(!c.changed("b", 100000000ULL));       // changed but inside throttle window (100 ms)
        assert(!c.changed("c", 200000000ULL));       // still held
        assert(c.take_suppressed() == 2);
        assert(c.changed("c", 300000000ULL));        // window passed: the LATEST value is emitted
        assert(!c.changed("c", 900000000ULL));
        assert(c.changed("a", 2000000000ULL));
        assert(c.take_suppressed() == 0);
    }
    std::cout << "PASS: session log layout, per-session files, timestamps, clock steps, non-blocking overflow, "
                 "roll-over, retention safety, fallback, threads, config keys\n";
}
