#include "navbridge/health.hpp"
#include "navbridge/navigation.hpp"
#include "navbridge/sensors.hpp"
#include "navbridge/telemetry.hpp"
#include <cassert>
#include <iostream>
using namespace navbridge;
static void near(double a, double b, double eps = 1e-8) {
    if (std::abs(a - b) > eps) {
        std::cerr << a << " != " << b << '\n';
        std::abort();
    }
}
static Header header() {
    Header h;
    h.session = 42;
    h.sequence = 1;
    h.sensor_ns = 1000000000;
    h.capture_ns = 10000000000;
    h.sent_ns = h.capture_ns + 10000000;
    h.flags = 15;
    return h;
}
int main() {
    for (double a : {0.0, 90.0, 180.0, 270.0, 360.0}) {
        auto q = yaw_quat(a * pi / 180);
        auto p = rotate(q, {{1, 0, 0}});
        near(p[0], std::cos(a * pi / 180));
        near(p[1], std::sin(a * pi / 180));
        near(wrap(yaw(q) - a * pi / 180), 0);
    }
    near(circular_mean({359 * pi / 180, pi / 180}), 0);
    near(wrap(2 * pi + 0.1), 0.1);
    Transform t;
    t.body_from_imu = {{0, 1, 0, 0}};
    t.nav_from_world = multiply(yaw_quat(pi / 2), {{0, 1, 0, 0}});
    t.translation = {{10, 20, 30}};
    Pose in;
    in.p = {{1, 2, 3}};
    in.v = {{1, 0, 0}};
    auto out = t.apply(in);
    near(out.p[0], 12);
    near(out.p[1], 21);
    near(out.p[2], 27);
    near(yaw(out.q), pi / 2);
    near(out.v[0], 1);
    near(out.v[1], 0);
    // Translation never affects velocity. Quaternion sign equivalence is
    // preserved.
    t.translation = {{100, 200, 300}};
    auto moved = t.apply(in);
    near(moved.v[0], out.v[0]);
    in.q = {{-1, 0, 0, 0}};
    near(angle(t.apply(in).q, out.q), 0);
    t.translation = {{0, 0, 0}};
    t.imu_in_body = {{1, 0, 0}};
    in = Pose{};
    in.omega = {{0, 0, -1}};
    out = t.apply(in);
    near(out.p[0], 0);
    near(out.p[1], -1);
    near(out.v[1], -1);
    near(out.omega[2], 1);
    // Old qz-as-altitude regression: p.z supplies altitude, orientation does not.
    in = Pose{};
    in.q = yaw_quat(0.7);
    in.p[2] = 12;
    t = Transform{};
    out = t.apply(in);
    near(out.p[2], -12);
    Cov c{{1, 0, 0, 0, 4, 0, 0, 0, 9}};
    auto rc = rotate_cov(yaw_quat(pi / 2), c);
    near(rc[0], 4);
    near(rc[4], 1);
    assert(valid_cov(rc));
    assert(!valid_cov({{1, 2, 0, 2, 1, 0, 0, 0, 1}}));
    auto h = header();
    Pose p;
    p.state = State::Healthy;
    p.quality = 90;
    p.stats.tracked = 20;
    p.stats.stereo = 15;
    auto bytes = encode(h, p);
    Packet packet;
    std::string why;
    assert(decode(bytes.data(), bytes.size(), packet, why));
    near(packet.pose.quality, 90);
    assert(std::isnan(packet.pose.position_cov[0]));
    for (size_t n = 0; n < bytes.size(); ++n)
        assert(!decode(bytes.data(), n, packet, why));
    bytes[80] ^= 1;
    assert(!decode(bytes.data(), bytes.size(), packet, why));
    bytes = encode(h, p);
    bytes.push_back(0);
    assert(!decode(bytes.data(), bytes.size(), packet, why));
    p.q[0] = 2;
    bytes = encode(h, p);
    assert(!decode(bytes.data(), bytes.size(), packet, why));
    p.q = {{1, 0, 0, 0}};
    p.v[0] = NAN;
    bytes = encode(h, p);
    assert(!decode(bytes.data(), bytes.size(), packet, why));
    Features f;
    f.stats.tracked = 2;
    f.stats.stereo = 2;
    Feature a;
    a.id = 7;
    a.depth = 2;
    a.left[0] = 0.25;
    a.right[0] = 0.20;
    f.points.push_back(a);
    a.id = 8;
    a.left[0] = 0.5;
    f.points.push_back(a);
    h.kind = Kind::Features;
    bytes = encode(h, f);
    assert(decode(bytes.data(), bytes.size(), packet, why));
    near(packet.features.points[1].left[0], 0.5);
    f.points[1].id = 7;
    bytes = encode(h, f);
    assert(!decode(bytes.data(), bytes.size(), packet, why));
    StreamGuard guard;
    bool changed;
    h = header();
    assert(guard.accept(h, h.sent_ns, 200000000, why, changed));
    assert(!changed);
    assert(!guard.accept(h, h.sent_ns, 200000000, why, changed));
    ++h.sequence;
    h.sensor_ns += 50000000;
    h.capture_ns += 50000000;
    h.sent_ns += 50000000;
    assert(!guard.accept(h, h.sent_ns + 300000000, 200000000, why, changed));
    assert(guard.accept(h, h.sent_ns, 200000000, why, changed));
    ++h.generation;
    ++h.resets;
    ++h.sequence;
    h.sensor_ns = 1;
    assert(guard.accept(h, h.sent_ns, 200000000, why, changed) && changed);
    h.session = 43;
    h.sequence = 1;
    assert(guard.accept(h, h.sent_ns, 200000000, why, changed));
    h.session = 42;
    ++h.sequence;
    assert(!guard.accept(h, h.sent_ns, 200000000, why, changed));
    assert(!valid_interval(0));
    assert(!valid_interval(-1));
    assert(!valid_interval(NAN));
    assert(!valid_interval(1));
    assert(valid_interval(.05));
    StereoSync<int, int, int> sync;
    auto item = std::make_shared<int>(3);
    StereoSync<int, int, int>::Group group;
    sync.left(1, 100, item, 100);
    sync.right(1, 100, item, 101);
    sync.disparity(1, 100, item, 102);
    assert(sync.take(102, group));
    assert(*group.disparity == 3);
    assert(!sync.take(103, group));
    sync.left(1, 100, item, 104);
    assert(sync.size() == 0);
    for (int i = 2; i < 50; ++i)
        sync.left(i, 100, item, 105);
    assert(sync.size() <= sync.capacity);
    sync.expire(200000000);
    assert(sync.size() == 0);
    sync.left(50, 1, item, 200000001);
    sync.right(50, 4000000, item, 200000001);
    sync.disparity(50, 1, item, 200000001);
    assert(!sync.take(200000001, group));
    ImuInterpolator imu;
    imu.angular_velocity({10000000, 10000000, {{0, 0, 1}}});
    imu.angular_velocity({20000000, 20000000, {{0, 0, 3}}});
    imu.acceleration({15000000, 15000000, {{0, 0, 9.8}}});
    ImuInterpolator::Result result;
    assert(imu.take(21000000, result));
    near(result.imu.gyro[2], 2);
    assert(!imu.take(21000000, result));
    assert(!imu.acceleration({15000000, 15000000, {{0, 0, 0}}}));
    HealthMachine health;
    assert(!health.update(0, false, false, false));
    assert(health.state == State::Waiting);
    health.update(1, true, false, true);
    assert(health.state == State::Initializing);
    health.update(2, true, true, true);
    assert(health.state == State::Warming);
    health.update(4.1, true, true, true);
    assert(health.state == State::Healthy);
    assert(!health.update(4.2, true, true, false));
    assert(health.state == State::Degraded);
    health.update(4.3, true, true, true);
    health.update(6.4, true, true, true);
    assert(health.state == State::Healthy);
    health.update(7, true, true, false);
    assert(health.update(9.1, true, true, false));
    health.reset();
    assert(health.generation == 1 && health.resets == 1 && health.state == State::Reinitializing);
    Navigation nav;
    nav.transform.body_from_imu = {{0, 1, 0, 0}};
    nav.limits.window_s = 1;
    nav.limits.min_samples = 10;
    nav.limits.ready_dwell_s = 1;
    Reference ref;
    ref.valid = ref.disarmed = ref.source1 = ref.gps_ready = true;
    ref.q = yaw_quat(359 * pi / 180);
    ref.p = {{5, 6, 7}};
    assert(nav.request_calibration(ref));
    p = Pose{};
    p.state = State::Healthy;
    p.quality = 90;
    h = header();
    for (int i = 0; i < 45; ++i) {
        h.sequence++;
        h.capture_ns += 50000000;
        h.sensor_ns += 50000000;
        h.sent_ns = h.capture_ns + 10000000;
        nav.process(h, p, h.sent_ns, ref, out);
    }
    assert(nav.aligned && nav.ready);
    near(wrap(yaw(out.q) - 359 * pi / 180), 0);
    near(out.p[0], 5);
    near(out.p[2], 7);
    const auto frozen = nav.transform.nav_from_world;
    ref.source1 = false;
    ref.q = yaw_quat(1);
    ++h.sequence;
    h.capture_ns += 50000000;
    h.sensor_ns += 50000000;
    h.sent_ns += 50000000;
    assert(nav.process(h, p, h.sent_ns, ref, out));
    near(angle(frozen, nav.transform.nav_from_world), 0);
    ++h.generation;
    nav.process(h, p, h.sent_ns, ref, out);
    assert(!nav.aligned && !nav.ready);
    assert(!nav.request_calibration(ref));
    FCClock clock;
    assert(clock.response(1000000000, 600000000, 1010000000));
    assert(clock.response(2000000000, 1600000000, 2010000000));
    assert(clock.response(3000000000, 2600000000, 3010000000));
    assert(clock.ready(3010000000));
    near(clock.host(1000), 1405000000);
    assert(!clock.response(4000000000, 100000000, 4010000000) && clock.jumped);
    TransitionMonitor monitor;
    monitor.update(0, 0, true, true);
    monitor.update(3, 0, true, true);
    assert(monitor.state == TransitionState::GPSActive);
    monitor.update(4, 1, true, false);
    monitor.update(5, 1, true, false);
    assert(monitor.state == TransitionState::SourceDegraded);
    Telemetry telemetry;
    for (auto version : {0x040700ffU, 0x040702ffU, 0x040703ffU}) {
        mavlink_autopilot_version_t ap{};
        ap.flight_sw_version = version;
        mavlink_message_t msg{};
        mavlink_msg_autopilot_version_encode(1, 1, &msg, &ap);
        telemetry.consume(msg, 1000000000);
        assert(telemetry.firmware_ok == (version == 0x040700ffU || version == 0x040702ffU));
    }
    telemetry.parameters = telemetry.required_params;
    telemetry.parameters["VISO_QUAL_MIN"] = 50;
    telemetry.parameters["VISO_POS_M_NSE"] = .2f;
    telemetry.parameters["VISO_VEL_M_NSE"] = .1f;
    telemetry.parameters["VISO_YAW_M_NSE"] = .2f;
    std::string report;
    assert(telemetry.params_ok(&report) && report.empty());
    telemetry.parameters["EK3_SRC3_POSXY"] = 0;
    telemetry.parameters["VISO_QUAL_MIN"] = 0;
    telemetry.required_params["VISO_DELAY_MS"] = 0;
    telemetry.parameters["VISO_DELAY_MS"] = 50;
    assert(!telemetry.params_ok(&report));
    assert(report.find("EK3_SRC3_POSXY") != std::string::npos);
    assert(report.find("VISO_QUAL_MIN") != std::string::npos);
    assert(report.find("VISO_DELAY_MS") != std::string::npos);
    // Reject disagreement in the ExternalNav quantities actually fused by the
    // required source-2 profile: yaw, horizontal position and horizontal speed.
    for (int kind = 0; kind < 3; ++kind) {
        Navigation mismatch;
        mismatch.aligned = true;
        mismatch.transform.body_from_imu = {{0, 1, 0, 0}};
        Reference gps;
        gps.valid = gps.source1 = gps.gps_ready = true;
        Pose measurement;
        measurement.state = State::Healthy;
        measurement.quality = 90;
        if (kind == 0)
            measurement.q = yaw_quat(10 * pi / 180);
        if (kind == 1)
            measurement.p[0] = 0.6;
        if (kind == 2)
            measurement.v[0] = 0.6;
        auto stamp = header();
        Pose transformed;
        assert(!mismatch.process(stamp, measurement, stamp.sent_ns, gps, transformed));
        assert(!mismatch.ready && mismatch.aligned);
        const std::string expected = kind == 0   ? "attitude_deg=10.000000"
                                     : kind == 1 ? "dN=0.600000"
                                                 : "horizontal_velocity_mps=0.600000";
        assert(mismatch.reason.find(expected) != std::string::npos);
    }
    // A constant tilt does not estimate mounting from this one pose. World-yaw
    // calibration may proceed provisionally; main still gates publication on
    // extrinsic/baseline/latency verification. No roll/pitch correction is fitted.
    Navigation provisional;
    provisional.transform.body_from_imu = {{0, 1, 0, 0}};
    provisional.limits.window_s = 1;
    provisional.limits.min_samples = 10;
    provisional.limits.ready_dwell_s = 1;
    Reference stationary;
    stationary.valid = stationary.source1 = stationary.gps_ready = stationary.disarmed = true;
    Pose tilted;
    tilted.state = State::Healthy;
    tilted.quality = 90;
    tilted.q = {{std::cos(4 * pi / 180), 0, std::sin(4 * pi / 180), 0}};
    assert(provisional.request_calibration(stationary));
    auto bench_stamp = header();
    for (int i = 0; i < 45; ++i) {
        bench_stamp.capture_ns += 50000000;
        bench_stamp.sensor_ns += 50000000;
        bench_stamp.sent_ns = bench_stamp.capture_ns + 10000000;
        ++bench_stamp.sequence;
        provisional.process(bench_stamp, tilted, bench_stamp.sent_ns, stationary, out);
    }
    assert(provisional.aligned && provisional.ready);
    near(angle(out.q, stationary.q), 8 * pi / 180);
    near(yaw(out.q), 0);
    near(angle(provisional.transform.body_from_imu, {{0, 1, 0, 0}}), 0);

    // Height/vertical velocity are not selected from ExternalNav in this profile.
    // They must not veto an otherwise matching horizontal/yaw handover.
    Navigation planar;
    planar.aligned = true;
    planar.transform.body_from_imu = {{0, 1, 0, 0}};
    auto planar_stamp = header();
    tilted.p[2] = 6;
    tilted.v[2] = 0.6;
    for (int i = 0; i < 45; ++i) {
        planar_stamp.capture_ns += 50000000;
        planar_stamp.sensor_ns += 50000000;
        planar_stamp.sent_ns = planar_stamp.capture_ns + 10000000;
        ++planar_stamp.sequence;
        planar.process(planar_stamp, tilted, planar_stamp.sent_ns, stationary, out);
    }
    assert(planar.ready);
    near(horizontal_norm(sub(out.p, stationary.p)), 0);
    near(horizontal_norm(sub(rotate(out.q, out.v), stationary.v)), 0);
    // Raw orientation discontinuity remains a hard failure on every axis.
    tilted.q = {{std::cos(25 * pi / 180), 0, std::sin(25 * pi / 180), 0}};
    planar_stamp.capture_ns += 50000000;
    planar_stamp.sensor_ns += 50000000;
    planar_stamp.sent_ns += 50000000;
    ++planar_stamp.sequence;
    assert(!planar.process(planar_stamp, tilted, planar_stamp.sent_ns, stationary, out));
    assert(!planar.aligned && !planar.ready);
    assert(planar.reason == "unreported estimator discontinuity");

    // GPS position/heading can wander slowly after a disarmed calibration.
    // Track only on the independent GPS source, including after arming, then
    // freeze before ExternalNav can feed its own EKF reference back into itself.
    Navigation tracking;
    tracking.aligned = true;
    tracking.transform.body_from_imu = {{0, 1, 0, 0}};
    tracking.transform.imu_in_body = {{0.3, -0.2, 0.1}};
    tracking.transform.nav_from_world = multiply(yaw_quat(359 * pi / 180), {{0, 1, 0, 0}});
    tracking.alignment_yaw = 359 * pi / 180;
    Pose fixed;
    fixed.state = State::Healthy;
    fixed.quality = 90;
    // A distant VINS origin plus a lever arm exposes incorrect yaw pivots.
    fixed.p = {{100, -200, 5}};
    const Pose initial = tracking.transform.apply(fixed);
    Reference wandering;
    wandering.valid = wandering.source1 = wandering.gps_ready = true;
    wandering.disarmed = false;
    wandering.p = initial.p;
    wandering.q = initial.q;
    auto follow_stamp = header();
    Pose previous = initial;
    for (int i = 0; i < 1200; ++i) {
        const double t = i * 0.05;
        wandering.p = add(initial.p, {{0.03 * t, -0.01 * t, 0.2 * t}});
        wandering.q = multiply(yaw_quat(0.06 * t * pi / 180), initial.q);
        follow_stamp.capture_ns += 50000000;
        follow_stamp.sensor_ns += 50000000;
        follow_stamp.sent_ns = follow_stamp.capture_ns + 10000000;
        ++follow_stamp.sequence;
        tracking.process(follow_stamp, fixed, follow_stamp.sent_ns, wandering, out);
        assert(horizontal_norm(sub(out.p, previous.p)) <=
               tracking.limits.tracking_position_rate * 0.05 + 1e-9);
        assert(angle(out.q, previous.q) <= tracking.limits.tracking_yaw_rate * 0.05 + 1e-7);
        near(out.p[2], initial.p[2], 1e-8);
        previous = out;
    }
    assert(tracking.ready && tracking.tracking_gps);
    assert(horizontal_norm(sub(out.p, wandering.p)) < 0.25);
    assert(std::abs(wrap(yaw(out.q) - yaw(wandering.q))) < 0.5 * pi / 180);
    // A discrepancy like the supplied log converges at the correction caps;
    // readiness must stay false while the residual still exceeds 0.5 m.
    Navigation capped = tracking;
    const Pose cap_before = capped.transform.apply(fixed);
    auto cap_reference = wandering;
    cap_reference.p = add(cap_before.p, {{1.2, 0, 0}});
    cap_reference.q = multiply(yaw_quat(4.9 * pi / 180), cap_before.q);
    auto cap_stamp = follow_stamp;
    cap_stamp.capture_ns += 50000000;
    cap_stamp.sensor_ns += 50000000;
    cap_stamp.sent_ns = cap_stamp.capture_ns + 10000000;
    ++cap_stamp.sequence;
    Pose cap_out;
    assert(!capped.process(cap_stamp, fixed, cap_stamp.sent_ns, cap_reference, cap_out));
    assert(capped.tracking_gps && !capped.ready);
    near(horizontal_norm(sub(cap_out.p, cap_before.p)), 0.05 * 0.05, 1e-9);
    near(wrap(yaw(cap_out.q) - yaw(cap_before.q)), 0.25 * pi / 180 * 0.05, 1e-9);
    const auto frozen_world = tracking.transform.nav_from_world;
    const auto frozen_translation = tracking.transform.translation;
    const auto advance = [&]() {
        follow_stamp.capture_ns += 50000000;
        follow_stamp.sensor_ns += 50000000;
        follow_stamp.sent_ns = follow_stamp.capture_ns + 10000000;
        ++follow_stamp.sequence;
    };
    // A large reference jump is rejected, not silently absorbed into alignment.
    auto jumped = wandering;
    jumped.p[0] += 3;
    advance();
    assert(!tracking.process(follow_stamp, fixed, follow_stamp.sent_ns, jumped, out));
    assert(!tracking.tracking_gps);
    near(angle(frozen_world, tracking.transform.nav_from_world), 0);
    near(norm(sub(frozen_translation, tracking.transform.translation)), 0);
    jumped = wandering;
    jumped.q = multiply(yaw_quat(20 * pi / 180), wandering.q);
    advance();
    assert(!tracking.process(follow_stamp, fixed, follow_stamp.sent_ns, jumped, out));
    assert(!tracking.tracking_gps);
    near(angle(frozen_world, tracking.transform.nav_from_world), 0);
    near(norm(sub(frozen_translation, tracking.transform.translation)), 0);
    jumped = wandering;
    jumped.v[0] = 1;
    advance();
    assert(!tracking.process(follow_stamp, fixed, follow_stamp.sent_ns, jumped, out));
    assert(!tracking.tracking_gps);
    near(norm(sub(frozen_translation, tracking.transform.translation)), 0);
    // Loss of GPS or selection of source 2 freezes both yaw and translation.
    for (int mode = 0; mode < 3; ++mode) {
        jumped = wandering;
        jumped.p = {{1000, 1000, 1000}};
        jumped.q = yaw_quat(2);
        if (mode == 0) jumped.gps_ready = false;
        if (mode == 1) jumped.source1 = false;
        if (mode == 2) jumped.valid = false;
        for (int i = 0; i < 20; ++i) {
            advance();
            tracking.process(follow_stamp, fixed, follow_stamp.sent_ns, jumped, out);
            assert(!tracking.tracking_gps);
            near(angle(frozen_world, tracking.transform.nav_from_world), 0);
            near(norm(sub(frozen_translation, tracking.transform.translation)), 0);
        }
    }
    // Published-data gaps cannot produce catch-up corrections.
    jumped = wandering;
    follow_stamp.capture_ns += 500000000;
    follow_stamp.sensor_ns += 500000000;
    follow_stamp.sent_ns = follow_stamp.capture_ns + 10000000;
    ++follow_stamp.sequence;
    assert(!tracking.process(follow_stamp, fixed, follow_stamp.sent_ns, jumped, out));
    assert(!tracking.tracking_gps);
    near(norm(sub(frozen_translation, tracking.transform.translation)), 0);
    // An estimator reset still revokes the complete alignment.
    advance();
    ++follow_stamp.generation;
    assert(!tracking.process(follow_stamp, fixed, follow_stamp.sent_ns, wandering, out));
    assert(!tracking.aligned && !tracking.ready && !tracking.tracking_gps);

    // Consistent translational/rotational vehicle motion is not GPS drift. A
    // correct initial transform must stay fixed along an armed trajectory.
    Navigation moving;
    moving.aligned = true;
    moving.transform.body_from_imu = {{0, 1, 0, 0}};
    moving.transform.imu_in_body = {{0.3, -0.2, 0.1}};
    moving.transform.nav_from_world = multiply(yaw_quat(0.8), {{0, 1, 0, 0}});
    moving.transform.translation = {{10, 20, -3}};
    const Transform truth = moving.transform;
    auto moving_stamp = header();
    Reference moving_reference;
    moving_reference.valid = moving_reference.source1 = moving_reference.gps_ready = true;
    moving_reference.disarmed = false;
    Pose trajectory;
    trajectory.state = State::Healthy;
    trajectory.quality = 90;
    trajectory.v = {{1, 0.2, 0}};
    trajectory.omega = {{0, 0, 0.1}};
    for (int i = 0; i < 400; ++i) {
        const double t = i * 0.05;
        trajectory.p = {{100 + t, -200 + 0.2 * t, 5}};
        trajectory.q = yaw_quat(0.1 * t);
        const auto expected = truth.apply(trajectory);
        moving_reference.p = expected.p;
        moving_reference.q = expected.q;
        moving_reference.v = rotate(expected.q, expected.v);
        moving_stamp.capture_ns += 50000000;
        moving_stamp.sensor_ns += 50000000;
        moving_stamp.sent_ns = moving_stamp.capture_ns + 10000000;
        ++moving_stamp.sequence;
        moving.process(moving_stamp, trajectory, moving_stamp.sent_ns, moving_reference, out);
        near(norm(sub(out.p, expected.p)), 0, 1e-8);
        near(norm(sub(out.v, expected.v)), 0, 1e-8);
    }
    assert(moving.ready);
    near(norm(sub(moving.transform.translation, truth.translation)), 0, 1e-8);
    near(angle(moving.transform.nav_from_world, truth.nav_from_world), 0, 1e-7);
    std::cout << "PASS: frames, yaw wrapping, body velocity, lever arm, altitude, "
                 "covariance, wire corruption, multi-feature layout, clocks, resets, "
                 "sync, interpolation, health, calibration, manual policy\n";
}
