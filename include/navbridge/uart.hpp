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
#include "posix.hpp"
#include "session_log.hpp"
#include "telemetry.hpp"
#include <deque>
#include <termios.h>

namespace navbridge {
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

    Serial(const std::string &device, int baud) {
        fd = open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
        if (fd < 0)
            throw std::runtime_error("cannot open UART " + device);
        termios t{};
        if (tcgetattr(fd, &t))
            throw std::runtime_error("tcgetattr");
        cfmakeraw(&t);
        t.c_cflag |= CLOCAL | CREAD;
        t.c_cflag &= ~CRTSCTS;
        speed_t speed = baud == 1500000
                            ? B1500000
                            : (baud == 921600 ? B921600 : (baud == 115200 ? B115200 : B57600));
        if (cfsetispeed(&t, speed) || cfsetospeed(&t, speed) || tcsetattr(fd, TCSANOW, &t))
            throw std::runtime_error("UART settings");
    }
    // Test hook: adopt an already-open non-blocking descriptor (pipe/socket). Takes ownership.
    explicit Serial(int adopted_fd) : fd(adopted_fd) {}
    Serial(const Serial &) = delete;
    Serial &operator=(const Serial &) = delete;
    ~Serial() {
        if (fd >= 0)
            close(fd);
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
                    ++errors;
                    throw std::runtime_error("UART refused every write for " + std::to_string(fatal_ns / 1000000ULL) +
                                             " ms; link lost");
                }
                return;
            }
            else {
                ++errors;
                throw std::runtime_error("UART write failure");
            }
        }
    }
};
} // namespace navbridge
