// Velocity gate limit, calibration while armed, and the pilot STATUSTEXT announcer.
#include "navbridge/navigation.hpp"
#include "navbridge/statustext.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
using namespace navbridge;

static void advance(Header &h) {
    ++h.sequence; h.capture_ns += 50000000; h.sensor_ns += 50000000;
    h.sent_ns = h.capture_ns + 10000000;
}
struct Rig {
    Navigation nav;
    Reference ref;
    Pose p, out;
    Header h;
    Rig() {
        nav.transform.body_from_imu = {{0, 1, 0, 0}};
        nav.limits.window_s = 1; nav.limits.min_samples = 10; nav.limits.ready_dwell_s = 1;
        ref.valid = ref.disarmed = ref.source1 = ref.gps_ready = true;
        p.state = State::Healthy; p.quality = 60;
        h.session = 123; h.flags = 15; h.sensor_ns = h.capture_ns = 10000000000;
    }
    bool step(int n = 1) {
        bool ok = false;
        for (int i = 0; i < n; ++i) { advance(h); ok = nav.process(h, p, h.sent_ns, ref, out); }
        return ok;
    }
    void align() {
        assert(nav.request_calibration(ref));
        step(50);
        assert(nav.aligned && nav.ready);
    }
};
static bool is_handover(const Navigation &nav) { return nav.reason.rfind("GPS/VINS handover discrepancy", 0) == 0; }

static void velocity_gate() {
    {   // Default 0.5 m/s: exactly what was hard-coded before.
        Rig r; r.align();
        r.ref.v = {{0.49, 0, 0}}; assert(r.step(10));
        r.ref.v = {{0.7, 0, 0}};
        assert(!r.step() && !r.nav.ready && is_handover(r.nav));
        assert(r.nav.handover.velocity_bad && !r.nav.handover.yaw_bad && !r.nav.handover.position_bad);
        assert(std::abs(r.nav.handover.velocity_mps - 0.7) < 1e-6);
        assert(r.nav.reason.find("limit=0.500000 dVN") != std::string::npos);
        assert(ReadinessAnnouncer::text(false, r.nav) == "VINS not ready: vel 0.70>0.50 m/s");
    }
    {   // Raised limit is honoured at the boundary, in both directions.
        Rig r; r.nav.limits.velocity_error = 0.8; r.align();
        r.ref.v = {{0.79, 0, 0}}; assert(r.step(30) && r.nav.ready);
        r.ref.v = {{0.81, 0, 0}}; assert(!r.step() && is_handover(r.nav) && r.nav.handover.velocity_bad);
        assert(r.nav.reason.find("limit=0.800000 dVN") != std::string::npos);
        assert(ReadinessAnnouncer::text(false, r.nav) == "VINS not ready: vel 0.81>0.80 m/s");
        r.ref.v = {{0.79, 0, 0}};   // soft gate: recovers after the readiness dwell
        assert(!r.step() && !r.nav.ready);
        assert(r.step(40) && r.nav.ready);
    }
    {   // A lowered limit is honoured too (the old fixed 0.5 would have passed 0.3).
        Rig r; r.nav.limits.velocity_error = 0.2; r.align();
        r.ref.v = {{0.3, 0, 0}}; assert(!r.step() && r.nav.handover.velocity_bad);
    }
    {   // The tracking freeze has its own bound and does not move the publication limit.
        Rig r; r.nav.limits.velocity_error = 1.0; r.align();
        r.ref.v = {{0.4, 0, 0}}; r.step(); assert(r.nav.ready && r.nav.tracking_gps);   // inside both
        r.ref.v = {{0.6, 0, 0}}; r.step(); assert(r.nav.ready && !r.nav.tracking_gps);   // tracking froze at 0.5, still publishing
        r.nav.limits.tracking_velocity_bound = 1.0;
        r.step(); assert(r.nav.ready && r.nav.tracking_gps);
        r.ref.v = {{1.2, 0, 0}}; r.step(); assert(!r.nav.ready && !r.nav.tracking_gps);
    }
    {   // Only source 1 with a healthy GPS reference is compared; source 2 never reads the velocity gate.
        Rig r; r.align();
        r.ref.v = {{5, 0, 0}}; r.ref.source1 = false; r.ref.source2 = true;
        assert(r.step(20) && r.nav.ready && !is_handover(r.nav));
    }
    {   // Yaw and position still trip independently and are reported with their own numbers.
        Rig r; r.align();
        r.ref.q = {{std::cos(4 * pi / 180), 0, 0, std::sin(4 * pi / 180)}};   // 8 degrees of yaw difference
        assert(!r.step() && r.nav.handover.yaw_bad && !r.nav.handover.velocity_bad);
        assert(ReadinessAnnouncer::text(false, r.nav).rfind("VINS not ready: yaw 8.0>5.0 deg", 0) == 0);
    }
}

static void armed_calibration() {
    {   // Default: armed GPS calibration works and advances the frame epoch exactly once.
        Rig r; r.ref.disarmed = false;
        const uint8_t before = r.nav.mav_reset;
        r.align();
        assert(r.nav.mav_reset == uint8_t(before + 1) && r.nav.frame == AlignmentFrame::GPS);
    }
    {   // Strict mode keeps the old disarmed-only behaviour, with the old message.
        Rig r; r.nav.limits.calibrate_armed = false; r.ref.disarmed = false;
        assert(!r.nav.request_calibration(r.ref));
        assert(r.nav.reason == "calibration requires disarmed GPS source 1 and healthy reference");
        r.ref.disarmed = true; assert(r.nav.request_calibration(r.ref));
        r.ref.disarmed = false; r.step();   // arming mid-collection cancels in strict mode
        assert(!r.nav.collecting && r.nav.last_alignment_loss == "initialization cancelled: source/arming/origin changed");
    }
    {   // Armed is still refused without source 1, a valid reference, or healthy GPS.
        Rig r; r.ref.disarmed = false;
        r.ref.source1 = false; r.ref.source2 = true;
        assert(!r.nav.request_calibration(r.ref));
        assert(r.nav.reason == "calibration requires GPS source 1 and healthy reference");
        r.ref.source1 = true; r.ref.gps_ready = false; assert(!r.nav.request_calibration(r.ref));
        r.ref.gps_ready = true; r.ref.valid = false; assert(!r.nav.request_calibration(r.ref));
        r.ref.valid = true; assert(r.nav.request_calibration(r.ref));
    }
    {   // Selecting source 2 while collecting armed cancels it: no frame, no new epoch, loss recorded.
        Rig r; r.ref.disarmed = false;
        const uint8_t before = r.nav.mav_reset;
        assert(r.nav.request_calibration(r.ref));
        r.step(8); assert(r.nav.collecting);
        r.ref.source1 = false; r.ref.source2 = true;
        r.step(60);
        assert(!r.nav.collecting && !r.nav.aligned && r.nav.mav_reset == before && r.nav.alignment_losses == 1);
        assert(r.nav.last_alignment_loss == "initialization cancelled: source/arming/origin changed");
    }
    {   // Arming while collecting does not interrupt it by default.
        Rig r; assert(r.nav.request_calibration(r.ref));
        r.step(8); r.ref.disarmed = false;
        r.step(50); assert(r.nav.aligned && r.nav.ready);
    }
    {   // The vehicle must still be stationary: a moving armed vehicle never aligns.
        Rig r; r.ref.disarmed = false; r.ref.v = {{1.0, 0, 0}};
        assert(r.nav.request_calibration(r.ref));
        r.step(200);
        assert(!r.nav.aligned && r.nav.collecting && r.nav.reason == "calibration waiting for stationary GPS reference");
        r.ref.v = {{0, 0, 0}}; r.step(50); assert(r.nav.aligned);
    }
    {   // In-flight reset on source 1: re-calibrates while armed; on source 2 it cannot.
        Rig r; r.ref.disarmed = false; r.align();
        const uint8_t epoch = r.nav.mav_reset;
        ++r.h.generation; ++r.h.resets; r.step();
        assert(!r.nav.aligned && r.nav.alignment_losses == 1);
        assert(r.nav.request_calibration(r.ref)); r.step(50);
        assert(r.nav.aligned && r.nav.ready && r.nav.mav_reset == uint8_t(epoch + 1));
        ++r.h.generation; ++r.h.resets; r.step();
        r.ref.source1 = false; r.ref.source2 = true;   // now on ExternalNav
        assert(!r.nav.request_calibration(r.ref));
        r.step(100); assert(!r.nav.aligned && r.nav.mav_reset == uint8_t(epoch + 1));
    }
    {   // Indoor initialization stays disarmed-only even with calibrate_armed.
        Rig r; Reference in; in.disarmed = false; in.source2 = in.origin_ready = in.indoor_allowed = true; in.valid = true;
        assert(r.nav.limits.calibrate_armed && !r.nav.request_indoor(in, 0));
        in.disarmed = true; assert(r.nav.request_indoor(in, 0));
        r.ref = in; r.step(5); assert(r.nav.collecting && r.nav.frame == AlignmentFrame::Indoor);   // still disarmed: keeps collecting
        in.disarmed = false; r.ref = in; r.step();                                                  // armed: cancelled
        assert(!r.nav.collecting && r.nav.last_alignment_loss == "initialization cancelled: source/arming/origin changed");
    }
}

static void decode(const mavlink_message_t &m, uint8_t &severity, std::string &text) {
    assert(m.msgid == MAVLINK_MSG_ID_STATUSTEXT);
    mavlink_statustext_t s;
    mavlink_msg_statustext_decode(&m, &s);
    severity = s.severity;
    text.assign(s.text, strnlen(s.text, sizeof(s.text)));
    assert(s.id == 0 && s.chunk_seq == 0);
}
static void announcer() {
    Navigation nav;
    ReadinessAnnouncer a;
    const uint64_t s = 1000000000ULL;
    // Silent at start: the initial state is "not ready" and is not announced.
    assert(!a.due(false, 10 * s));
    // First change: ready.
    assert(a.due(true, 10 * s));
    uint8_t sev; std::string text;
    mavlink_message_t m = ReadinessAnnouncer::pack(1, true, ReadinessAnnouncer::text(true, nav));
    decode(m, sev, text);
    assert(sev == MAV_SEVERITY_INFO && text == "VINS ready" && m.sysid == 1 && m.compid == 191);
    a.mark_sent(true, 10 * s);
    assert(!a.due(true, 11 * s));
    // Rate limit: a change inside 2 s waits; when it is due the CURRENT state is what counts.
    assert(!a.due(false, 11 * s) && !a.due(false, 11 * s + 999999999));
    assert(a.due(false, 12 * s));
    assert(!a.due(true, 11 * s));            // flapped back to what the pilot already knows: nothing to say
    // Not ready: WARNING with the reason, never more than 49 printable characters.
    nav.reason = "estimator unhealthy/stale";
    m = ReadinessAnnouncer::pack(1, false, ReadinessAnnouncer::text(false, nav));
    decode(m, sev, text);
    assert(sev == MAV_SEVERITY_WARNING && text == "VINS not ready: estimator unhealthy/stale");
    a.mark_sent(false, 12 * s);
    assert(a.due(true, 14 * s) && !a.due(true, 13 * s));
    assert(a.sent == 2);
    // Disabled: never.
    ReadinessAnnouncer off; off.enabled = false;
    assert(!off.due(true, 100 * s));
    // Every reason this proxy can produce fits, is printable, and says something useful.
    const char *reasons[] = {
        "estimator generation changed; reinitialization required", "unreported estimator discontinuity",
        "implausible estimator speed", "estimator unhealthy/stale", "measurement gap", "non-positive capture interval",
        "calibration required", "calibration collecting", "calibration waiting for stationary GPS reference",
        "calibration requires GPS source 1 and healthy reference",
        "calibration requires disarmed GPS source 1 and healthy reference",
        "initialization cancelled: source/arming/origin changed", "initialization waiting for disarmed vehicle",
        "waiting for timestamp-bracketed reference", "unstable yaw alignment", "yaw alignment variance",
        "unstable position alignment", "alignment accepted; readiness dwell", "readiness dwell",
        "extrinsics verification required", "GPS baseline verification required", "latency verification required",
        "indoor origin unavailable", "autopilot heartbeat stale", "autopilot firmware unverified",
        "autopilot parameter verification failed", "autopilot TIMESYNC unavailable/stale",
        "RC7 telemetry unavailable/stale", "quality below VISO_QUAL_MIN", "no VINS data for 250 ms",
        "VINS stream rejected: capture time not newer than the previous packet",
        "EKF origin changed; reinitialization required", "autopilot clock reset; reinitialization required"};
    for (const char *r : reasons) {
        nav.reason = r;
        const std::string t = ReadinessAnnouncer::text(false, nav);
        assert(t.size() > 16 && t.size() <= 49 && t.rfind("VINS not ready: ", 0) == 0);
        for (char c : t) assert(c >= 32 && c < 127);
        m = ReadinessAnnouncer::pack(1, false, t);
        decode(m, sev, text);
        assert(text == t);
    }
    nav.reason = "unreported estimator discontinuity";
    assert(ReadinessAnnouncer::text(false, nav) == "VINS not ready: pose jump, needs recalibration");
    nav.reason = "estimator generation changed; reinitialization required";
    assert(ReadinessAnnouncer::text(false, nav) == "VINS not ready: VINS reset, needs recalibration");
    nav.reason = "ready";   // a stale "ready" must never be reported as the cause
    assert(ReadinessAnnouncer::text(false, nav) == "VINS not ready: reason unknown");
    nav.reason = std::string("bad\x01text\xff") + std::string(80, 'x');
    const std::string clean = ReadinessAnnouncer::text(false, nav);
    assert(clean.size() == 49 && clean.find('\x01') == std::string::npos && clean.find('?') != std::string::npos);
    // Several failing handover checks: the first that fits are shown and a trailing '+' marks the rest.
    nav.reason = "GPS/VINS handover discrepancy: attitude_deg=1";
    nav.handover = {6.2, 0.61, 0.70, true, true, true};
    assert(ReadinessAnnouncer::text(false, nav) == "VINS not ready: vel 0.70>0.50 m/s +");
    nav.handover = {6.2, 0.61, 0.70, true, true, false};
    assert(ReadinessAnnouncer::text(false, nav) == "VINS not ready: yaw 6.2>5.0 deg, pos 0.61>0.50 m");
    nav.handover = {0, 0.61, 0, false, true, false};
    assert(ReadinessAnnouncer::text(false, nav) == "VINS not ready: pos 0.61>0.50 m");
    nav.handover = {0, 0, 0, false, false, false};
    assert(ReadinessAnnouncer::text(false, nav) == "VINS not ready: handover check failed");
    // The text carries the configured limits, not constants.
    nav.limits.velocity_error = 1.25;
    nav.handover = {0, 0, 1.40, false, false, true};
    assert(ReadinessAnnouncer::text(false, nav) == "VINS not ready: vel 1.40>1.25 m/s");
}

int main() {
    velocity_gate();
    armed_calibration();
    announcer();
    std::cout << "PASS: configurable velocity gate (+ separate tracking bound), GPS calibration while armed (source-1 only, stationary, cancel on source 2, strict mode), pilot STATUSTEXT text/rate/severity\n";
    return 0;
}
