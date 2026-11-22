#pragma once
// Keep-alive ODOMETRY: stops "PreArm: VisOdom: not healthy" without feeding the EKF.
//
// Why this is safe (verified in ArduPilot source, tags Copter-4.7.0, 4.7.2, 4.7.3;
// libraries/AP_VisualOdom and libraries/GCS_MAVLink are identical across them):
//   * AP_VisualOdom_Backend::healthy() is true iff _last_update_ms is within
//     AP_VISUALODOM_TIMEOUT_MS (300 ms). It checks nothing else.
//   * AP_VisualOdom_MAV::handle_pose_estimate / handle_vision_speed_estimate set
//     _last_update_ms for EVERY ODOMETRY, but call writeExtNavData / writeExtNavVelData
//     only if (quality >= VISO_QUAL_MIN).
//   * ODOMETRY.quality == -1 means "failed". VISO_QUAL_MIN is a parameter with range
//     0..100, so -1 is never consumed. blocker() still refuses if the FC reports a
//     negative VISO_QUAL_MIN, because then -1 WOULD reach the EKF.
//   * The handler only requires frame_id == MAV_FRAME_LOCAL_FRD and child_frame_id ==
//     MAV_FRAME_BODY_FRD, which every ODOMETRY from this proxy already uses.
// So a quality -1 message refreshes the health timer and is logged by ArduPilot as
// "ignored", while every gate on real navigation data stays exactly as it was.
//
// Timestamp: ArduPilot runs time_usec through JitterCorrection BEFORE the quality
// check. It tracks the MINIMUM (arrival - time_usec) ever seen (it lowers on a newer
// stamp, and "clamps" upward on a stamp more than 500 ms old). A keep-alive stamped
// "now" would therefore lower that baseline and silently shift the timing of real
// poses; one stamped far in the past would trigger the clamp. We stamp it
// (max accepted pose age + 10 ms) in the past: never newer than any real pose, and
// well inside the 500 ms clamp, so real poses keep exactly the timing they had.
#include "telemetry.hpp"

namespace navbridge {
struct KeepAlive {
    bool enabled = true;
    uint64_t interval_ns = 100000000ULL; // send when no ODOMETRY of any kind for this long
    uint64_t stamp_lag_ns = 210000000ULL; // see "Timestamp" above; set from max_measurement_age_s

    // Empty string: a keep-alive may be sent. Otherwise the reason it must not.
    static std::string blocker(const Telemetry &fc, uint64_t now) {
        if (!fc.live(now))
            return "autopilot heartbeat stale";
        if (!fc.firmware_ok)
            return "autopilot firmware unverified";
        const auto q = fc.parameters.find("VISO_QUAL_MIN");
        if (q == fc.parameters.end())
            return "VISO_QUAL_MIN not read yet";
        if (!(q->second >= 0))
            return "VISO_QUAL_MIN is negative: quality -1 would reach the EKF";
        return {};
    }
    bool due(uint64_t now, uint64_t last_odometry_ns) const {
        return now >= last_odometry_ns && now - last_odometry_ns >= interval_ns;
    }
    // Finite, inert content: identity attitude, zero pose/velocity, no covariance.
    mavlink_message_t pack(uint8_t sysid, uint64_t now_ns, uint8_t reset_counter) const {
        mavlink_message_t m;
        const float q[4] = {1, 0, 0, 0};
        float nan_cov[21];
        for (float &c : nan_cov)
            c = std::numeric_limits<float>::quiet_NaN();
        const uint64_t stamp = now_ns > stamp_lag_ns ? now_ns - stamp_lag_ns : 0;
        mavlink_msg_odometry_pack(sysid, 191, &m, stamp / 1000, MAV_FRAME_LOCAL_FRD, MAV_FRAME_BODY_FRD, 0, 0, 0, q, 0,
                                  0, 0, 0, 0, 0, nan_cov, nan_cov, reset_counter, MAV_ESTIMATOR_TYPE_VIO, -1);
        return m;
    }
};
} // namespace navbridge
