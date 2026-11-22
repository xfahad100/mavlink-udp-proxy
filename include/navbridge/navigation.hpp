#pragma once
#include "math.hpp"
#include <deque>

namespace navbridge {
// The audited source-2 profile fuses ExternalNav POSXY, VELXY and yaw, with
// barometer height and no ExternalNav vertical velocity. Compare those inputs
// at handover. Full orientation still protects raw-pose continuity below.
inline double horizontal_norm(const Vec &v) { return std::hypot(v[0], v[1]); }
struct AlignmentLimits {
    double window_s = 3, stationary_speed = 0.15, stationary_rate = 0.08;
    double yaw_outlier = 3 * pi / 180, yaw_std = 1 * pi / 180, position_spread = 0.15;
    double attitude_error = 5 * pi / 180, ready_dwell_s = 2;
    double max_age_s = 0.2, max_gap_s = 0.25, max_speed = 15, max_accel = 25;
    double position_error = 0.5, attitude_step = 0.5;
    bool track_gps = true;
    double tracking_tau_s = 5, tracking_position_rate = 0.05;
    double tracking_yaw_rate = 0.25 * pi / 180;
    double tracking_position_bound = 2, tracking_yaw_bound = 10 * pi / 180;
    // Horizontal VINS-vs-EKF velocity agreement. 0.5 m/s was hard-coded; both are now settings.
    // velocity_error stops publication at handover (source 1); tracking_velocity_bound only
    // freezes the slow GPS alignment tracking.
    double velocity_error = 0.5, tracking_velocity_bound = 0.5;
    // GPS-frame (source 1) calibration may run while armed. Indoor initialization never does.
    bool calibrate_armed = true;
    int min_samples = 40, min_quality = 50;
};
// Why the last handover check failed, in numbers (valid when reason starts with
// "GPS/VINS handover discrepancy"). Used to build the short text for the pilot.
struct HandoverDetail {
    double yaw_deg = 0, position_m = 0, velocity_mps = 0;
    bool yaw_bad = false, position_bad = false, velocity_bad = false;
};
struct Reference {
    Quat q{{1, 0, 0, 0}};
    Vec p{{0, 0, 0}}, v{{0, 0, 0}}, omega{{0, 0, 0}};
    bool valid = false, gps_ready = false, source1 = false, disarmed = false;
    bool source2 = false, origin_ready = false, indoor_allowed = false;
};
enum class AlignmentFrame { None, GPS, Indoor };
class Navigation {
    struct CalibrationSample {
        uint64_t ns;
        double delta;
        Vec raw_p, reference_p;
        Quat raw_q;
    };
    std::vector<CalibrationSample> samples;
    Header previous_header{};
    Pose previous_pose{};
    bool have_previous = false;
    uint64_t session = 0;
    uint32_t generation = 0, resets = 0;
    double ready_since = -1;
    double indoor_heading = 0;

  public:
    AlignmentLimits limits;
    Transform transform;
    AlignmentFrame frame = AlignmentFrame::None;
    bool aligned = false, collecting = false, ready = false, tracking_gps = false;
    uint8_t mav_reset = 0;
    uint64_t alignment_losses = 0;
    std::string last_alignment_loss;
    std::string reason = "not aligned";
    HandoverDetail handover;
    double alignment_yaw = 0, alignment_std = 0;
    void invalidate(const std::string &why) {
        if (aligned || collecting) {
            ++alignment_losses;
            last_alignment_loss = why;
        }
        aligned = ready = collecting = tracking_gps = false;
        frame = AlignmentFrame::None;
        samples.clear();
        ready_since = -1;
        have_previous = false;
        reason = why;
    }
    bool request_calibration(const Reference &r) {
        if (!r.valid || (!r.disarmed && !limits.calibrate_armed) || !r.source1 || !r.gps_ready) {
            reason = limits.calibrate_armed ? "calibration requires GPS source 1 and healthy reference"
                                            : "calibration requires disarmed GPS source 1 and healthy reference";
            return false;
        }
        // A request is not a new output frame. Only the accepted transform
        // below advances MAVLink reset_counter.
        aligned = ready = collecting = tracking_gps = false;
        samples.clear(); ready_since = -1; have_previous = false;
        reason = "calibration collecting";
        frame = AlignmentFrame::GPS;
        collecting = true;
        return true;
    }
    bool request_indoor(const Reference &r, double heading) {
        if (!r.disarmed || !r.source2 || !r.origin_ready || !r.indoor_allowed || !std::isfinite(heading)) return false;
        aligned = ready = collecting = tracking_gps = false;
        samples.clear(); ready_since = -1; have_previous = false;
        reason = "indoor initialization collecting";
        frame = AlignmentFrame::Indoor;
        indoor_heading = wrap(heading);
        collecting = true;
        return true;
    }
    bool calibrate(const Header &h, const Pose &p, const Reference &r) {
        if (!collecting)
            return false;
        const bool indoor = frame == AlignmentFrame::Indoor;
        // Indoor initialization stays disarmed-only. GPS calibration may continue while armed
        // (calibrate_armed) but is cancelled the moment source 1 is no longer selected, so a frame
        // is never created or replaced while ExternalNav (source 2) is the active source.
        if (indoor ? (!r.disarmed || !r.source2 || !r.origin_ready || !r.indoor_allowed)
                   : ((!r.disarmed && !limits.calibrate_armed) || !r.source1)) {
            invalidate("initialization cancelled: source/arming/origin changed");
            return false;
        }
        if (!indoor && !r.valid) {
            if (!samples.empty() && h.capture_ns - samples.back().ns > 150000000)
                samples.clear();
            reason = "waiting for timestamp-bracketed reference";
            return false;
        }
        if ((!indoor && (!r.gps_ready || norm(r.v) > limits.stationary_speed ||
             norm(r.omega) > limits.stationary_rate)) ||
            norm(p.v) > limits.stationary_speed || norm(p.omega) > limits.stationary_rate ||
            !finite(p.p) || !finite(p.q)) {
            samples.clear();
            reason = indoor ? "indoor initialization waiting for stationary VINS" :
                              "calibration waiting for stationary GPS reference";
            return false;
        }
        if (!samples.empty() && (h.capture_ns <= samples.back().ns ||
            h.capture_ns - samples.back().ns > uint64_t(limits.max_gap_s * 1e9)))
            samples.clear();
        Transform base = transform;
        base.nav_from_world = {{0, 1, 0, 0}};
        base.translation = {{0, 0, 0}};
        const auto raw = base.apply(p);
        const Vec target_position = indoor ? Vec{{0, 0, 0}} : r.p;
        const double d = wrap((indoor ? indoor_heading : yaw(r.q)) - yaw(raw.q));
        // This estimates world yaw/translation only. It does not calibrate or
        // verify the camera/IMU mounting. Publication has separate verification
        // gates; a static attitude comparison cannot establish that mounting.
        if (!samples.empty() &&
            (norm(sub(target_position, samples.front().reference_p)) > limits.position_spread ||
             norm(sub(p.p, samples.front().raw_p)) > limits.position_spread ||
             angle(raw.q, samples.front().raw_q) > limits.attitude_error))
            samples.clear();
        samples.push_back({h.capture_ns, d, p.p, target_position, raw.q});
        if (samples.size() > 1000) {
            samples.erase(samples.begin());
        }
        if (samples.size() < size_t(limits.min_samples) ||
            (h.capture_ns - samples.front().ns) * 1e-9 < limits.window_s)
            return false;
        std::vector<double> offsets;
        for (auto &s : samples)
            offsets.push_back(s.delta);
        const double center = circular_mean(offsets);
        offsets.clear();
        for (auto &s : samples)
            if (std::abs(wrap(s.delta - center)) <= limits.yaw_outlier)
                offsets.push_back(s.delta);
        if (offsets.size() < size_t(limits.min_samples) || offsets.size() < samples.size() * 0.8) {
            samples.clear();
            reason = "unstable yaw alignment";
            return false;
        }
        const double delta = circular_mean(offsets);
        double variance = 0;
        for (double d0 : offsets)
            variance += std::pow(wrap(d0 - delta), 2);
        alignment_std = std::sqrt(variance / offsets.size());
        if (alignment_std > limits.yaw_std) {
            samples.clear();
            reason = "yaw alignment variance";
            return false;
        }
        Transform candidate = base;
        candidate.nav_from_world = multiply(yaw_quat(delta), base.nav_from_world);
        std::array<std::vector<double>, 3> translations;
        for (auto &s : samples)
            if (std::abs(wrap(s.delta - delta)) <= limits.yaw_outlier) {
                // raw_q already contains the measured mounting conversion and lever
                // arm.
                const Quat qn = multiply(yaw_quat(delta), s.raw_q);
                const Vec t = add(sub(s.reference_p, rotate(candidate.nav_from_world, s.raw_p)),
                                  rotate(qn, candidate.imu_in_body));
                for (int j = 0; j < 3; ++j)
                    translations[j].push_back(t[j]);
            }
        for (int j = 0; j < 3; ++j)
            candidate.translation[j] = median(translations[j]);
        for (int j = 0; j < 3; ++j)
            for (double t : translations[j])
                if (std::abs(t - candidate.translation[j]) > limits.position_spread) {
                    samples.clear();
                    reason = "unstable position alignment";
                    return false;
                }
        transform = candidate;
        // Invalid/status packets never reset a published coordinate frame.
        // One accepted new transform is one reset, including after a restart.
        ++mav_reset;
        alignment_yaw = delta;
        aligned = true;
        collecting = false;
        samples.clear();
        ready_since = -1;
        reason = "alignment accepted; readiness dwell";
        return true;
    }
    // GPS_ALIGNMENT_TRACKING_V1
    // Follow only the independent, healthy GPS reference. Corrections are
    // bounded and pivot about the current body position, so rotating a VINS
    // world far from its origin cannot create a position jump. Freeze on source
    // 2, missing/bad GPS, a data gap, or a large reference/velocity discrepancy.
    bool track_reference(const Pose &p, const Reference &r, double dt) {
        if (!aligned || frame == AlignmentFrame::Indoor || !limits.track_gps || !r.valid || !r.source1 || !r.gps_ready ||
            !finite(r.q) || !finite(r.p) || !finite(r.v) ||
            !std::isfinite(dt) || dt <= 0 || dt > limits.max_gap_s)
            return false;
        const Pose before = transform.apply(p);
        const double dy = wrap(yaw(r.q) - yaw(before.q));
        const Vec dp = sub(r.p, before.p);
        const double distance = horizontal_norm(dp);
        if (std::abs(dy) > limits.tracking_yaw_bound ||
            distance > limits.tracking_position_bound ||
            horizontal_norm(sub(rotate(before.q, before.v), r.v)) > limits.tracking_velocity_bound)
            return false;
        const double gain = -std::expm1(-dt / limits.tracking_tau_s);
        const double yaw_step = std::max(-limits.tracking_yaw_rate * dt,
            std::min(limits.tracking_yaw_rate * dt, gain * dy));
        const double position_gain = distance > 0
            ? std::min(gain, limits.tracking_position_rate * dt / distance) : 0;
        const Vec step{{position_gain * dp[0], position_gain * dp[1], 0}};
        Transform next = transform;
        next.nav_from_world = normalize(multiply(yaw_quat(yaw_step), transform.nav_from_world));
        const Quat next_body = normalize(multiply(multiply(next.nav_from_world, p.q),
                                                  conjugate(next.body_from_imu)));
        next.translation = sub(add(add(before.p, step), rotate(next_body, next.imu_in_body)),
                               rotate(next.nav_from_world, p.p));
        transform = next;
        alignment_yaw = wrap(alignment_yaw + yaw_step);
        return true;
    }
    bool process(const Header &h, const Pose &p, uint64_t now, const Reference &r, Pose &out) {
        tracking_gps = false;
        if (session && (session != h.session || generation != h.generation || resets != h.resets))
            invalidate("estimator generation changed; reinitialization required");
        session = h.session;
        generation = h.generation;
        resets = h.resets;
        const uint32_t required = CameraOK | ImuOK | ClockOK | PoseValid;
        if ((h.flags & required) != required || p.state != State::Healthy ||
            p.quality < limits.min_quality || now < h.capture_ns ||
            double(now - h.capture_ns) * 1e-9 > limits.max_age_s) {
            ready = false;
            ready_since = -1;
            if (collecting)
                samples.clear();
            reason = "estimator unhealthy/stale";
            return false;
        }
        bool gap = false;
        double alignment_dt = 0;
        if (have_previous) {
            const double dt = double(h.capture_ns - previous_header.capture_ns) * 1e-9;
            alignment_dt = dt;
            gap = dt > limits.max_gap_s;
            if (dt <= 0) {
                ready = false;
                ready_since = -1;
                reason = "non-positive capture interval";
                return false;
            }
            if (!gap &&
                (norm(sub(sub(p.p, previous_pose.p), scale(add(p.v, previous_pose.v), dt / 2))) >
                     limits.position_error ||
                 norm(sub(p.v, previous_pose.v)) / dt > limits.max_accel ||
                 angle(p.q, previous_pose.q) > limits.attitude_step)) {
                invalidate("unreported estimator discontinuity");
                return false;
            }
        }
        if (norm(p.v) > limits.max_speed) {
            invalidate("implausible estimator speed");
            return false;
        }
        previous_pose = p;
        previous_header = h;
        have_previous = true;
        calibrate(h, p, r);
        if (!aligned) {
            ready = false;
            ready_since = -1;
            if (!collecting)
                reason = "calibration required";
            return false;
        }
        tracking_gps = track_reference(p, r, alignment_dt);
        out = transform.apply(p);
        // This comparison is valid only while the independent GPS source is active.
        // Never use ExternalNav-fed EKF attitude to modify the frozen transform.
        if (frame != AlignmentFrame::Indoor && r.valid && r.source1 && r.gps_ready) {
            const double attitude_error = angle(out.q, r.q);
            const double yaw_error = wrap(yaw(out.q) - yaw(r.q));
            const Vec dp = sub(out.p, r.p);
            const Vec dv = sub(rotate(out.q, out.v), r.v);
            const bool yaw_bad = std::abs(yaw_error) > limits.attitude_error,
                       position_bad = horizontal_norm(dp) > limits.position_error,
                       velocity_bad = horizontal_norm(dv) > limits.velocity_error;
            if (yaw_bad || position_bad || velocity_bad) {
                ready = false;
                ready_since = -1;
                handover = {std::abs(yaw_error) * 180 / pi, horizontal_norm(dp), horizontal_norm(dv),
                            yaw_bad, position_bad, velocity_bad};
                reason = "GPS/VINS handover discrepancy: attitude_deg=" +
                         std::to_string(attitude_error * 180 / pi) +
                         " yaw_error_deg=" + std::to_string(yaw_error * 180 / pi) +
                         " yaw_limit_deg=" + std::to_string(limits.attitude_error * 180 / pi) +
                         " horizontal_position_m=" + std::to_string(horizontal_norm(dp)) +
                         " limit=" + std::to_string(limits.position_error) +
                         " dN=" + std::to_string(dp[0]) + " dE=" + std::to_string(dp[1]) +
                         " dD=" + std::to_string(dp[2]) +
                         " horizontal_velocity_mps=" + std::to_string(horizontal_norm(dv)) +
                         " limit=" + std::to_string(limits.velocity_error) +
                         " dVN=" + std::to_string(dv[0]) + " dVE=" + std::to_string(dv[1]) +
                         " dVD=" + std::to_string(dv[2]);
                return false;
            }
        }
        if (gap) {
            ready = false;
            ready_since = -1;
            reason = "measurement gap";
            return false;
        }
        const double t = now * 1e-9;
        if (ready_since < 0)
            ready_since = t;
        ready = t - ready_since >= limits.ready_dwell_s;
        reason = ready ? "ready" : "readiness dwell";
        return ready;
    }
};

// Observation-only policy: RC option 90 retains direct pilot authority. No
// source commands exist in this release. Automatic switching requires a
// separate flight validation milestone, including heading accuracy unavailable
// in GPS_RAW_INT.
enum class TransitionState {
    GPSActive,
    GPSToVinsPending,
    VinsActive,
    VinsToGPSPending,
    SourceDegraded,
    ManualOverride
};
class TransitionMonitor {
    double target_since = -1;
    int previous_rc = -1;

  public:
    TransitionState state = TransitionState::SourceDegraded;
    double dwell_s = 2;
    void update(double now, int rc, bool gps, bool vins) {
        if (rc != previous_rc) {
            previous_rc = rc;
            target_since = now;
            state = TransitionState::ManualOverride;
            return;
        }
        if (rc < 0 || (!gps && !vins) || (rc == 1 && !vins) || (rc != 1 && !gps)) {
            state = TransitionState::SourceDegraded;
            target_since = -1;
            return;
        }
        if (target_since < 0)
            target_since = now;
        if (now - target_since < dwell_s)
            state = rc == 1 ? TransitionState::GPSToVinsPending : TransitionState::VinsToGPSPending;
        else
            state = rc == 1 ? TransitionState::VinsActive : TransitionState::GPSActive;
    }
};
} // namespace navbridge
