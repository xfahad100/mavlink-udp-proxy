// Keep-alive ODOMETRY: content, gating, and its effect on ArduPilot's timestamp correction.
#include "navbridge/keepalive.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
using namespace navbridge;

// Faithful port of ArduPilot Copter-4.7.2 libraries/AP_RTC/JitterCorrection.cpp
// (GCS_MAVLINK::lag_correction is default-constructed: max_lag 500 ms, 100 loops).
struct JitterCorrection {
    int64_t link_offset_usec = 0, min_sample_us = 0;
    bool initialised = false;
    int min_sample_counter = 0;
    uint64_t correct(uint64_t offboard_usec, uint64_t local_usec) {
        int64_t diff_us = int64_t(local_usec) - int64_t(offboard_usec);
        if (!initialised || diff_us < link_offset_usec) {
            link_offset_usec = diff_us;
            initialised = true;
        }
        int64_t estimate_us = int64_t(offboard_usec) + link_offset_usec;
        if (estimate_us + int64_t(500 * 1000U) < int64_t(local_usec)) {
            estimate_us = int64_t(local_usec) - int64_t(500 * 1000U);
            link_offset_usec = estimate_us - int64_t(offboard_usec);
        }
        if (min_sample_counter == 0)
            min_sample_us = diff_us;
        min_sample_counter++;
        if (diff_us < min_sample_us)
            min_sample_us = diff_us;
        if (min_sample_counter == 100) {
            link_offset_usec = min_sample_us;
            min_sample_counter = 0;
        }
        return uint64_t(estimate_us);
    }
};
static uint64_t hash(uint64_t x) {
    x ^= x >> 33; x *= 0xff51afd7ed558ccdULL; x ^= x >> 33; x *= 0xc4ceb9fe1a85ec53ULL; x ^= x >> 33;
    return x;
}

// Simulates the proxy->AP link for 20 s. Real poses every 50 ms, captured 60 ms (+-3 ms) before
// sending; VINS is silent from 8 s to 11 s. Returns AP-corrected stamps of every real pose.
// stamp_mode: 0 = no keep-alives (original proxy), 1 = keep-alive stamped lag in the past
// (what the proxy does), 2 = naive keep-alive stamped "now" (control: must be detected as harmful).
static std::vector<int64_t> run(int stamp_mode, double lag_s) {
    JitterCorrection jc;
    std::vector<int64_t> corrected;
    const uint64_t t0 = 100000000ULL, ap_offset = 7777777777ULL; // proxy clock and AP clock differ
    uint64_t last_tx = 0, last_pose_i = 0;
    for (uint64_t t = 0; t < 20000000ULL; t += 10000) { // 10 ms ticks
        const uint64_t now = t0 + t;
        const bool outage = t >= 8000000ULL && t < 11000000ULL;
        if (t % 50000 == 0 && !outage) {
            const uint64_t i = ++last_pose_i;
            const uint64_t age = 60000 + hash(i) % 6001 - 3000, transit = 1500 + hash(i + 7777) % 2000;
            const uint64_t arrival = now + ap_offset + transit;
            corrected.push_back(int64_t(jc.correct(now - age, arrival)) - int64_t(arrival));
            last_tx = now;
        } else if (stamp_mode && now - last_tx >= 100000ULL) {
            const uint64_t transit = 1500 + hash(now) % 2000;
            const uint64_t stamp = stamp_mode == 1 ? now - uint64_t(lag_s * 1e6) : now;
            jc.correct(stamp, now + ap_offset + transit);
            last_tx = now;
        }
    }
    return corrected;
}

int main() {
    // ---- gating --------------------------------------------------------------------
    const uint64_t now = 100ULL * 1000000000ULL;
    Telemetry fc;
    assert(KeepAlive::blocker(fc, now) == "autopilot heartbeat stale");
    fc.heartbeat_ns = now;
    assert(KeepAlive::blocker(fc, now) == "autopilot firmware unverified");
    fc.firmware_ok = true;
    assert(KeepAlive::blocker(fc, now) == "VISO_QUAL_MIN not read yet");
    fc.parameters["VISO_QUAL_MIN"] = -1;
    assert(KeepAlive::blocker(fc, now).find("negative") != std::string::npos); // -1 >= -1 would be consumed
    fc.parameters["VISO_QUAL_MIN"] = -3;
    assert(!KeepAlive::blocker(fc, now).empty());
    for (float qmin : {0.f, 1.f, 50.f, 100.f}) {
        fc.parameters["VISO_QUAL_MIN"] = qmin;
        assert(KeepAlive::blocker(fc, now).empty());
        assert(!(int8_t(-1) >= qmin)); // ArduPilot: consume = (quality >= VISO_QUAL_MIN) -> never for -1
    }
    assert(!KeepAlive::blocker(fc, now + 1600000000ULL).empty()); // heartbeat 1.6 s old
    fc.parameters.erase("VISO_QUAL_MIN"); // never assume a value that has not been read
    assert(KeepAlive::blocker(fc, now) == "VISO_QUAL_MIN not read yet");

    // ---- timing --------------------------------------------------------------------
    KeepAlive k;
    k.interval_ns = 100000000ULL;
    assert(!k.due(now + 99999999ULL, now) && k.due(now + 100000000ULL, now) && k.due(now, 0));
    assert(!k.due(now, now + 5)); // never fire on a backwards clock

    // ---- content: inert, finite, valid frame, survives a wire round trip ------------
    k.stamp_lag_ns = 210000000ULL;
    const auto m = k.pack(1, now, 7);
    uint8_t wire[MAVLINK_MAX_PACKET_LEN];
    const auto n = mavlink_msg_to_send_buffer(wire, &m);
    mavlink_status_t st{};
    mavlink_message_t got{};
    bool parsed = false;
    for (int i = 0; i < n; ++i)
        parsed = mavlink_parse_char(MAVLINK_COMM_1, wire[i], &got, &st) || parsed;
    assert(parsed && got.msgid == MAVLINK_MSG_ID_ODOMETRY && st.packet_rx_drop_count == 0);
    mavlink_odometry_t o;
    mavlink_msg_odometry_decode(&got, &o);
    assert(o.quality == -1 && o.frame_id == MAV_FRAME_LOCAL_FRD && o.child_frame_id == MAV_FRAME_BODY_FRD);
    assert(o.x == 0 && o.y == 0 && o.z == 0 && o.vx == 0 && o.vy == 0 && o.vz == 0);
    assert(o.q[0] == 1 && o.q[1] == 0 && o.q[2] == 0 && o.q[3] == 0);
    assert(std::isnan(o.pose_covariance[0]) && std::isnan(o.velocity_covariance[0])); // AP: posErr stays 0
    assert(o.reset_counter == 7 && o.estimator_type == MAV_ESTIMATOR_TYPE_VIO);
    assert(got.sysid == 1 && got.compid == 191);
    assert(o.time_usec == (now - 210000000ULL) / 1000); // stamped in the past, see keepalive.hpp
    assert(KeepAlive().stamp_lag_ns > 200000000ULL);    // default exceeds the default 0.2 s pose age limit

    // ---- the claim behind the stamp: keep-alives do not move real-pose timing --------
    const auto base = run(0, 0), proper = run(1, 0.21), naive = run(2, 0);
    assert(base.size() == proper.size() && base.size() == naive.size() && base.size() > 300);
    int64_t worst_proper = 0, worst_naive = 0;
    for (size_t i = 0; i < base.size(); ++i) {
        worst_proper = std::max<int64_t>(worst_proper, std::llabs(proper[i] - base[i]));
        worst_naive = std::max<int64_t>(worst_naive, std::llabs(naive[i] - base[i]));
    }
    std::cout << "AP timestamp correction, worst shift of any real pose caused by keep-alives: proper stamp "
              << worst_proper * 1e-3 << " ms, naive 'now' stamp " << worst_naive * 1e-3 << " ms (control)\n";
    assert(worst_proper <= 8000);  // within the 6 ms transport jitter in the model
    assert(worst_naive >= 40000);  // the control: a naive stamp WOULD shift real poses by ~60 ms
    std::cout << "PASS: keep-alive gating, inert content, ArduPilot timestamp-correction safety\n";
}
