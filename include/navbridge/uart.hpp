#pragma once
// Non-blocking UART writer for MAVLink frames (moved out of my_mavlink_udp.cpp so it can be tested).
//
// Policy, unchanged in intent from the original: a measurement that sat in the
// transmit queue for more than stale_ns is never sent late. What changed is the
// consequence. The original threw (and the proxy exited) on a 50 ms stall, which
// by itself stops ODOMETRY for as long as the restart takes. Now:
//   * whole frames that have not started transmitting and are older than stale_ns
//     are dropped and counted; the process keeps running;
//   * a frame already partly on the wire is always finished, so the FC never sees
//     a torn frame from us;
//   * only "the link has refused every write for fatal_ns" (it is really gone) or
//     a write error throws, so a supervisor restarts the process. "Refused" is
//     measured from the first EAGAIN to the first write that moves a byte, and
//     is only judged when a write was actually attempted and refused.
//
// Losing the port is no longer fatal either (flight of 8 Dec: the USB adapter vanished for a moment
// 13.5 s after arming; the proxy exited, the supervisor restarted the whole stack 12 s later in the
// air, and the EKF had no position for the rest of the flight). Now a lost port is closed and
// reopened by the same process:
//   * a write error, or "refused every write for fatal_ns", throws LinkLost (the caller also throws
//     it for POLLERR/POLLHUP and read errors) and the caller answers with lost();
//   * while there is no port, send() drops and counts the frame, nothing is queued;
//   * reopen() tries again every retry_ns. A USB adapter can come back under another name
//     (ttyUSB0 -> ttyUSB1), so the adapter's /dev/serial/by-id name is looked up once at start and
//     tried first.
// Only the first open, at program start, still throws a plain error.
#include "posix.hpp"
#include "session_log.hpp"
#include "telemetry.hpp"
#include <deque>
#include <dirent.h>
#include <limits.h>
#include <stdlib.h>
#include <termios.h>

namespace navbridge {
// The port is gone or unusable. Not fatal: the owner closes it with lost() and keeps calling reopen().
struct LinkLost : std::runtime_error {
    explicit LinkLost(const std::string &what) : std::runtime_error(what) {}
};
// The /dev/serial/by-id name that currently points at `device`, or "" when there is none (an
// on-board UART, a test pty, no udev). That name follows the physical adapter across re-plugging.
inline std::string stable_serial_name(const std::string &device, const std::string &directory = "/dev/serial/by-id") {
    char target[PATH_MAX];
    if (!realpath(device.c_str(), target))
        return {};
    DIR *d = opendir(directory.c_str());
    if (!d)
        return {};
    std::string found;
    while (const dirent *e = readdir(d)) {
        if (e->d_name[0] == '.')
            continue;
        const std::string candidate = directory + "/" + e->d_name;
        char resolved[PATH_MAX];
        if (realpath(candidate.c_str(), resolved) && std::string(resolved) == target) {
            found = candidate;
            break;
        }
    }
    closedir(d);
    return found;
}
class Serial {
    struct Frame {
        std::vector<uint8_t> bytes;
        uint64_t queued_ns;
    };
    std::deque<Frame> frames;
    size_t head_offset = 0; // bytes of frames.front() already written
    uint64_t last_drop_log_ns = 0, unreported_drops = 0;
    uint64_t blocked_since_ns = 0; // first refusal of the current uninterrupted run of refusals; 0 = flowing
    uint64_t last_refusal_ns = 0;  // most recent refusal; a long gap between refusals restarts the run
    std::string device_;           // as given on the command line; "" for an adopted descriptor
    int baud_ = 0;
    uint64_t last_attempt_ns = 0, last_retry_log_ns = 0;

    // Opens and configures `path`. Returns -1 (errno set) instead of throwing.
    static int open_configured(const std::string &path, int baud) {
        const int f = open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
        if (f < 0)
            return -1;
        termios t{};
        if (tcgetattr(f, &t)) {
            const int e = errno;
            close(f);
            errno = e;
            return -1;
        }
        cfmakeraw(&t);
        t.c_cflag |= CLOCAL | CREAD;
        t.c_cflag &= ~CRTSCTS;
        speed_t speed = baud == 1500000
                            ? B1500000
                            : (baud == 921600 ? B921600 : (baud == 115200 ? B115200 : B57600));
        if (cfsetispeed(&t, speed) || cfsetospeed(&t, speed) || tcsetattr(f, TCSANOW, &t)) {
            const int e = errno;
            close(f);
            errno = e;
            return -1;
        }
        return f;
    }

    void drop_stale(uint64_t now) {
        for (auto it = frames.begin(); it != frames.end();) {
            const bool in_progress = it == frames.begin() && head_offset > 0;
            if (!in_progress && now - it->queued_ns > stale_ns) {
                it = frames.erase(it);
                ++dropped_stale;
                ++unreported_drops;
            } else
                ++it;
        }
        if (unreported_drops && now - last_drop_log_ns >= 1000000000ULL) {
            logf(LogLevel::Warn, "uart", "dropped %llu stale frame(s): UART backlog older than %.0f ms (total %llu)",
                 (unsigned long long)unreported_drops, stale_ns * 1e-6, (unsigned long long)dropped_stale);
            unreported_drops = 0;
            last_drop_log_ns = now;
        }
    }

  public:
    int fd = -1;
    uint64_t errors = 0, dropped_stale = 0, dropped_overflow = 0;
    uint64_t stale_ns = 50000000ULL;
    uint64_t fatal_ns = 2000000000ULL;
    size_t max_backlog_bytes = 8192;
    // Port loss and recovery (see the note at the top of this file).
    uint64_t disconnects = 0, reconnects = 0, dropped_disconnected = 0;
    uint64_t lost_ns = 0;                // when the port was lost; 0 while connected
    uint64_t retry_ns = 50000000ULL;     // time between attempts to reopen
    std::string stable_name;             // /dev/serial/by-id/... of this adapter, "" if none

    Serial(const std::string &device, int baud) : device_(device), baud_(baud) {
        fd = open_configured(device, baud);
        if (fd < 0)
            throw std::runtime_error("cannot open UART " + device + " (" + std::strerror(errno) + ")");
        stable_name = stable_serial_name(device);
    }
    // Test hook: adopt an already-open non-blocking descriptor (pipe/socket). Takes ownership.
    explicit Serial(int adopted_fd) : fd(adopted_fd) {}
    Serial(const Serial &) = delete;
    Serial &operator=(const Serial &) = delete;
    ~Serial() {
        if (fd >= 0)
            close(fd);
    }
    bool connected() const { return fd >= 0; }
    // Give the port up: close it and forget what was queued (it would be stale when the port is
    // back). Safe to call when already lost.
    void lost(uint64_t now, const std::string &why) {
        if (fd < 0)
            return;
        close(fd);
        fd = -1;
        frames.clear();
        head_offset = 0;
        blocked_since_ns = last_refusal_ns = 0;
        ++disconnects;
        ++errors;
        lost_ns = now ? now : 1;
        last_attempt_ns = last_retry_log_ns = now;
        logf(LogLevel::Error, "uart", "port lost: %s (loss %llu); VINS input keeps running, reopening %s every %.0f ms",
             why.c_str(), (unsigned long long)disconnects,
             stable_name.empty() ? device_.c_str() : (stable_name + " or " + device_).c_str(), retry_ns * 1e-6);
    }
    // Try to get the port back. True on the call that succeeds. Cheap to call on every loop pass.
    bool reopen(uint64_t now) {
        if (fd >= 0 || device_.empty() || now - last_attempt_ns < retry_ns)
            return false;
        last_attempt_ns = now;
        std::string opened;
        for (const std::string &path : {stable_name, device_}) {
            if (path.empty())
                continue;
            const int f = open_configured(path, baud_);
            if (f >= 0) {
                fd = f;
                opened = path;
                break;
            }
        }
        if (fd < 0) {
            if (now - last_retry_log_ns >= 2000000000ULL) {
                last_retry_log_ns = now;
                logf(LogLevel::Warn, "uart", "port still missing after %.1f s (%s); retrying",
                     (now - lost_ns) * 1e-9, std::strerror(errno));
            }
            return false;
        }
        ++reconnects;
        logf(LogLevel::Warn, "uart", "port reopened as %s after %.3f s without it (%llu frame(s) not sent meanwhile)",
             opened.c_str(), (now - lost_ns) * 1e-9, (unsigned long long)dropped_disconnected);
        lost_ns = 0;
        if (stable_name.empty())
            stable_name = stable_serial_name(device_);
        return true;
    }
    bool busy() const { return !frames.empty(); }
    bool partial() const { return head_offset > 0; } // a frame is half on the wire
    size_t queued() const { return frames.size(); }  // frames not yet fully written

    size_t backlog_bytes() const {
        size_t n = 0;
        for (const auto &f : frames)
            n += f.bytes.size();
        return n - head_offset;
    }
    void send(const mavlink_message_t &m) {
        if (fd < 0) { // no port: nothing is queued, so nothing old is sent when it returns
            ++dropped_disconnected;
            return;
        }
        uint8_t b[MAVLINK_MAX_PACKET_LEN];
        const auto n = mavlink_msg_to_send_buffer(b, &m);
        if (backlog_bytes() + n > max_backlog_bytes) {
            // The link is not draining. Refuse the NEW frame; flush() decides when it is fatal.
            ++dropped_overflow;
            ++errors;
            logf(LogLevel::Warn, "uart", "transmit backlog over %zu bytes; frame dropped (total %llu)", max_backlog_bytes,
                 (unsigned long long)dropped_overflow);
        } else
            frames.push_back({std::vector<uint8_t>(b, b + n), monotonic_ns()});
        flush();
    }
    void flush() {
        if (fd < 0)
            return;
        drop_stale(monotonic_ns());
        while (!frames.empty()) {
            auto &f = frames.front();
            const ssize_t n = write(fd, f.bytes.data() + head_offset, f.bytes.size() - head_offset);
            if (n > 0) {
                blocked_since_ns = 0;
                head_offset += size_t(n);
                if (head_offset == f.bytes.size()) {
                    frames.pop_front();
                    head_offset = 0;
                }
            } else if (n < 0 && errno == EINTR)
                continue;
            else if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
                const uint64_t t = monotonic_ns();
                if (!blocked_since_ns || t - last_refusal_ns > fatal_ns)
                    blocked_since_ns = t; // first refusal, or the last one was too long ago to be the same stall
                last_refusal_ns = t;
                if (t - blocked_since_ns > fatal_ns) {
                    throw LinkLost("UART refused every write for " + std::to_string(fatal_ns / 1000000ULL) + " ms");
                }
                return;
            }
            else
                throw LinkLost(std::string("UART write failure (") + std::strerror(errno) + ")");
        }
    }
};
} // namespace navbridge
