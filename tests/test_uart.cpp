// UART writer: stalls must drop stale frames, never tear a frame, and only a dead link is fatal.
//
// The link is a PTY: unlike a pipe (all-or-nothing for writes <= PIPE_BUF) a tty accepts a PARTIAL write
// when it is nearly full, which is what a real UART does and what makes a half-sent frame possible.
#include "navbridge/uart.hpp"
#include <cassert>
#include <csignal>
#include <iostream>
#include <set>
#include <stdlib.h>
using namespace navbridge;

static void sleep_ms(int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }

struct Link {
    int read_fd = -1;
    Serial *serial = nullptr;
    mavlink_status_t status{};
    std::vector<float> received; // x of every complete ODOMETRY frame, in order
    uint64_t bad_frames = 0;
    int sent = 0; // frames handed to serial->send()

    explicit Link(bool pty = true) {
        if (pty) {
            const int m = posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
            assert(m >= 0 && grantpt(m) == 0 && unlockpt(m) == 0);
            read_fd = open(ptsname(m), O_RDWR | O_NOCTTY | O_NONBLOCK);
            assert(read_fd >= 0);
            termios t{};
            assert(tcgetattr(read_fd, &t) == 0);
            cfmakeraw(&t);
            assert(tcsetattr(read_fd, TCSANOW, &t) == 0);
            serial = new Serial(m);
        } else { // pipe: writes of one frame are all-or-nothing, so the head frame is never half-sent
            int p[2];
            assert(pipe2(p, O_NONBLOCK | O_CLOEXEC) == 0);
            assert(fcntl(p[1], F_SETPIPE_SZ, 4096) >= 4096);
            read_fd = p[0];
            serial = new Serial(p[1]);
        }
        serial->max_backlog_bytes = 1 << 22;
    }
    ~Link() {
        delete serial;
        if (read_fd >= 0)
            close(read_fd);
    }
    static mavlink_message_t frame(float x) {
        mavlink_message_t m;
        const float q[4] = {1, 0, 0, 0};
        float cov[21];
        std::fill(cov, cov + 21, 0.5f); // non-zero so MAVLink2 trailing-zero truncation cannot shrink it
        mavlink_msg_odometry_pack(1, 191, &m, 123456789, MAV_FRAME_LOCAL_FRD, MAV_FRAME_BODY_FRD, x, 2, 3, q, 1, 1, 1, 1,
                                  1, 1, cov, cov, 0, MAV_ESTIMATOR_TYPE_VIO, 90);
        return m;
    }
    void send(float x) {
        serial->send(frame(x));
        ++sent;
    }
    // Send frames until the link is full and has stopped moving (pipe: queue non-empty; PTY: a frame is
    // half-written). The PTY hands bytes between kernel buffers asynchronously, so room can appear a few ms
    // after the first refusal: keep flushing until the backlog is stable, and refill if it all drained away.
    void saturate(bool want_partial) {
        const uint64_t keep_stale = serial->stale_ns;
        serial->stale_ns = 60000000000ULL; // nothing may be dropped while filling
        for (int attempt = 0; attempt < 50; ++attempt) {
            for (int i = 0; i < 100000 && !(want_partial ? serial->partial() : serial->busy()); ++i)
                send(float(sent));
            int stable = 0;
            for (size_t last = serial->backlog_bytes(); stable < 3;) {
                sleep_ms(15);
                serial->flush();
                const size_t now = serial->backlog_bytes();
                stable = now == last ? stable + 1 : 0;
                last = now;
            }
            if (want_partial ? serial->partial() : serial->busy()) {
                serial->stale_ns = keep_stale;
                return;
            }
        }
        assert(!"link never settled in a full state");
    }
    // Index of the frame that is half on the wire: it is the oldest still queued.
    int in_progress_x() const { return sent - int(serial->queued()); }
    // Read everything the far end can see. The PTY moves bytes through a kernel worker, so a read that finds
    // nothing is not proof of an empty link: wait for a quiet window.
    void drain() {
        uint8_t b[4096];
        int quiet = 0;
        while (quiet < 4) {
            const ssize_t n = read(read_fd, b, sizeof(b));
            if (n <= 0) {
                ++quiet;
                sleep_ms(3);
                continue;
            }
            quiet = 0;
            for (ssize_t i = 0; i < n; ++i) {
                mavlink_message_t m;
                if (mavlink_parse_char(MAVLINK_COMM_2, b[i], &m, &status)) {
                    mavlink_odometry_t o;
                    mavlink_msg_odometry_decode(&m, &o);
                    received.push_back(o.x);
                }
            }
        }
        bad_frames = status.packet_rx_drop_count;
    }
    // Let the link recover: alternate far-end reads and writer flushes until nothing is queued.
    void recover() {
        for (int round = 0; round < 200 && (serial->busy() || round < 2); ++round) {
            drain();
            serial->flush();
        }
        drain();
    }
};

int main() {
    signal(SIGPIPE, SIG_IGN);

    // ---- 1. healthy link: everything arrives, whole and in order -----------------
    {
        Link l;
        for (int i = 0; i < 20; ++i)
            l.send(float(i));
        l.drain();
        assert(l.received.size() == 20 && l.bad_frames == 0 && !l.serial->busy());
        for (int i = 0; i < 20; ++i)
            assert(l.received[size_t(i)] == float(i));
        assert(l.serial->dropped_stale == 0 && l.serial->errors == 0);
    }

    // ---- 2. stalled link: stale frames dropped, process lives, no torn frame -----
    {
        Link l;
        l.serial->stale_ns = 200000000ULL; // 200 ms
        l.serial->fatal_ns = 60000000000ULL;
        l.saturate(true); // link full; the last frame is HALF written
        assert(l.serial->partial() && l.serial->busy());
        const int in_progress_x = l.in_progress_x();
        const size_t behind = l.serial->queued() - 1; // whole frames already queued behind the half-written one
        const auto tail = l.serial->backlog_bytes() - behind * 245;
        assert(tail > 0 && tail < 245); // the unwritten remainder of exactly one frame
        for (int i = 0; i < 40; ++i)
            l.send(float(l.sent)); // queue up behind the half-written frame
        const int first_queued = in_progress_x + 1, last_queued = l.sent - 1;
        assert(l.serial->backlog_bytes() > tail);
        sleep_ms(250);
        l.send(1000); // everything queued behind the half-written frame is stale now -> dropped, no exception
        assert(l.serial->dropped_stale == behind + 40);
        assert(l.serial->backlog_bytes() <= tail + 245); // half-written frame + the new one, nothing else
        l.recover();
        assert(!l.serial->busy());
        assert(l.bad_frames == 0); // no torn/CRC-failed frame: the half-written frame was completed
        assert(l.received.back() == 1000.f); // the newest frame got through
        std::set<float> seen(l.received.begin(), l.received.end());
        assert(seen.size() == l.received.size()); // no duplicates
        assert(l.received.size() + l.serial->dropped_stale == size_t(l.sent)); // every frame accounted for
        float prev = -1;
        for (float x : l.received) { // order preserved
            assert(x > prev);
            prev = x;
        }
        for (int x = first_queued; x <= last_queued; ++x) // a delayed measurement is NEVER sent late
            assert(!seen.count(float(x)));
        assert(seen.count(float(in_progress_x))); // ...but the frame already on the wire was finished
        assert(l.serial->errors == 0);
    }

    // ---- 3. a frame already on the wire is finished even when stale --------------
    {
        Link l;
        l.serial->stale_ns = 1000000ULL; // 1 ms
        l.serial->fatal_ns = 60000000000ULL;
        l.saturate(true);
        const int in_progress_x = l.in_progress_x();
        const size_t behind = l.serial->queued() - 1;
        const auto tail = l.serial->backlog_bytes() - behind * 245;
        for (int i = 0; i < 5; ++i)
            l.send(float(l.sent));
        sleep_ms(10);
        l.serial->flush(); // everything that has not started is dropped; the partial one must remain
        assert(l.serial->dropped_stale == behind + 5);
        assert(l.serial->busy() && l.serial->partial());
        assert(l.serial->backlog_bytes() == tail); // exactly the same unwritten tail as before
        l.recover();
        assert(!l.serial->busy() && l.bad_frames == 0); // the FC never sees a torn frame
        assert(l.received.back() == float(in_progress_x));
    }

    // ---- 4. fatal = the link refuses every write for fatal_ns ---------------------
    for (bool pty : {true, false}) {
        Link l(pty);
        l.serial->stale_ns = 20000000ULL;
        l.serial->fatal_ns = 300000000ULL;
        l.saturate(pty);
        sleep_ms(100);
        l.send(1); // refused again, 100 ms into the stall: not fatal yet
        assert(l.serial->errors == 0);
        sleep_ms(250);
        bool fatal = false;
        try {
            l.send(2);
        } catch (const std::runtime_error &e) {
            fatal = std::string(e.what()).find("link lost") != std::string::npos;
        }
        assert(fatal && l.serial->errors == 1);
    }

    // ---- 5. a stall that RECOVERS is not fatal, however long ago it began ----------
    for (bool pty : {true, false}) {
        Link l(pty);
        l.serial->stale_ns = 20000000ULL;
        l.serial->fatal_ns = 300000000ULL;
        l.saturate(pty);
        sleep_ms(150);
        l.send(1); // still refused: clock running (150 ms)
        l.recover(); // far end drains; writes succeed; the clock must reset
        sleep_ms(200);
        l.send(2);
        l.recover();
        sleep_ms(200); // 550 ms after the stall began, but bytes flowed in between
        l.send(3);
        l.recover();
        assert(l.serial->errors == 0 && l.received.back() == 3.f);
    }

    // ---- 5b. progress in the middle of a stall resets the clock -------------------
    // refusals at ~0 and ~200 ms, progress at ~260 ms, refusals again from ~360 ms: only ~100 ms of the NEW
    // stall has elapsed even though >300 ms have passed since the first refusal and the last two refusals
    // are less than fatal_ns apart (so the "long gap" rule cannot be what saves us).
    for (bool pty : {true, false}) {
        Link l(pty);
        l.serial->stale_ns = 20000000ULL;
        l.serial->fatal_ns = 300000000ULL;
        l.saturate(pty);
        sleep_ms(200);
        l.send(1);   // refused
        l.recover(); // progress
        sleep_ms(100);
        l.saturate(pty); // refused again, a new stall
        assert(l.serial->errors == 0);
    }

    // ---- 6. a stall seen once, then silence, is not a continuing stall -------------
    // Refusals are only judged when a write is attempted. If the last refusal was longer ago than fatal_ns
    // we cannot say the link stayed down in between, so the run restarts (and a truly dead link is then
    // caught fatal_ns after sending resumes).
    {
        Link l(false);
        l.serial->stale_ns = 20000000ULL;
        l.serial->fatal_ns = 200000000ULL;
        l.saturate(false); // refusals around t0 ...
        sleep_ms(30);
        l.serial->flush(); // ... stale frames dropped, queue now empty; the far end is NOT drained
        sleep_ms(500);     // longer than fatal_ns, with no write attempts at all
        l.send(1);         // refused again: a new run starts, the old one is forgotten
        assert(l.serial->errors == 0);
        bool fatal = false; // ...but if the link really is dead, sending on finds out within fatal_ns
        try {
            for (int i = 0; i < 20 && !fatal; ++i) {
                sleep_ms(30);
                l.send(2 + i);
            }
        } catch (const std::runtime_error &) {
            fatal = true;
        }
        assert(fatal && l.serial->errors == 1);
    }

    // ---- 7. an overfull backlog drops the NEW frame, counts it, and does not throw ---
    {
        Link l;
        l.serial->max_backlog_bytes = 1000;
        l.serial->stale_ns = 60000000000ULL;
        l.serial->fatal_ns = 60000000000ULL;
        l.saturate(true);
        for (int i = 0; i < 10; ++i)
            l.send(float(l.sent));
        assert(l.serial->dropped_overflow > 0 && l.serial->backlog_bytes() <= 1000);
    }

    // ---- 8. a write error (far end closed -> EPIPE) is fatal at once ------------------
    {
        Link l(false); // a PTY master keeps accepting bytes after its slave closes; a pipe reports EPIPE
        close(l.read_fd);
        l.read_fd = -1;
        bool fatal = false;
        try {
            for (int i = 0; i < 50; ++i)
                l.send(float(i));
        } catch (const std::runtime_error &) {
            fatal = true;
        }
        assert(fatal && l.serial->errors > 0);
    }

    std::cout << "test_uart: all scenarios passed\n";
    return 0;
}
