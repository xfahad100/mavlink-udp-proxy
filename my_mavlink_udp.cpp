#include "navbridge/config.hpp"
#include "navbridge/posix.hpp"
#include "navbridge/telemetry.hpp"
#include "navbridge/startup.hpp"
#include "navbridge/publication.hpp"
#include "navbridge/diagnostics.hpp"
#include "navbridge/session_log.hpp"
#include "navbridge/uart.hpp"
#include "navbridge/keepalive.hpp"
#include "navbridge/statustext.hpp"
#include "navbridge/runfiles.hpp"
#include <csignal>
#include <cstdio>
#include <fstream>
#include <cstring>
#include <iostream>
#include <poll.h>
using namespace navbridge;
static volatile sig_atomic_t running = 1, calibration_requested = 0;
static void signal_handler(int s) {
    if (s == SIGUSR1)
        calibration_requested = 1;
    else
        running = 0;
}
static void covariance(const Pose &p, float out[21]) {
    std::fill(out, out + 21, std::numeric_limits<float>::quiet_NaN());
    if (std::isnan(p.position_cov[0]) || std::isnan(p.attitude_cov[0]))
        return;
    std::fill(out, out + 21, 0);
    size_t k = 0;
    for (int i = 0; i < 6; ++i)
        for (int j = i; j < 6; ++j, ++k) {
            if (i < 3 && j < 3)
                out[k] = float(p.position_cov[i * 3 + j]);
            else if (i >= 3)
                out[k] = float(p.attitude_cov[(i - 3) * 3 + j - 3]);
        }
}
int main(int argc, char **argv) {
    int ipc = -1;
    std::string ipc_path;
    Diagnostics diagnostics;
    try {
        const bool check = argc > 1 && std::string(argv[1]) == "--check-config";
        const std::string config_path = argc > 2 ? argv[2] : "config/navigation.conf";
        Config c(config_path);
        Navigation nav;
        Telemetry fc;
        Startup startup;
        startup.mode = startup_mode(c.text("startup_mode", "auto"));
        startup.no_gps_wait_ns = uint64_t(c.number("indoor_no_gps_wait_s", 5, 1, 60) * 1e9);
        startup.indoor_heading = c.number("indoor_initial_yaw_deg", 0, -180, 180) * pi / 180;
        startup.cache_path = c.text("origin_cache_file", default_origin_cache_path());
        const auto diagnostics_path = c.text("diagnostics_log",
            startup.cache_path.substr(0, startup.cache_path.find_last_of('/') + 1) + "proxy-events.jsonl");
        const bool verified = c.boolean("extrinsics_verified"),
                   baseline_verified = c.boolean("gps_baseline_reference_verified");
        const bool latency_verified = c.boolean("latency_verified");
        const bool auto_calibration = c.boolean("auto_calibration", true);
        fc.required_params["VISO_DELAY_MS"] = float(c.number("expected_viso_delay_ms", 0, 0, 250));
        nav.transform.body_from_imu = c.array<4>("body_from_imu", {{1, 0, 0, 0}});
        double qn = 0;
        for (double x : nav.transform.body_from_imu)
            qn += x * x;
        if (std::abs(qn - 1) > 1e-6)
            throw std::runtime_error("mount quaternion must be unit");
        nav.transform.imu_in_body = c.array<3>("imu_in_body_m", {{0, 0, 0}});
        nav.limits.window_s = c.number("alignment_window_s", 3, 1, 30);
        nav.limits.min_samples = int(c.number("alignment_min_samples", 40, 10, 500));
        nav.limits.stationary_speed = c.number("stationary_speed_mps", 0.15, 0.01, 0.5);
        nav.limits.stationary_rate = c.number("stationary_rate_radps", 0.08, 0.01, 0.3);
        nav.limits.yaw_std = c.number("alignment_yaw_std_deg", 1, 0.1, 5) * pi / 180;
        nav.limits.yaw_outlier = c.number("alignment_yaw_outlier_deg", 3, 0.5, 10) * pi / 180;
        // Accept the old key for deployed configurations; it now bounds heading
        // disagreement, matching EK3_SRC2_YAW=6, rather than unfused roll/pitch.
        const double legacy_heading_limit = c.number("handover_attitude_error_deg", 5, 0.5, 15);
        nav.limits.attitude_error =
            c.number("handover_yaw_error_deg", legacy_heading_limit, 0.5, 15) * pi / 180;
        nav.limits.position_error = c.number("handover_position_error_m", 0.5, 0.05, 2);
        nav.limits.velocity_error = c.number("handover_velocity_error_mps", 0.5, 0.1, 3);
        nav.limits.calibrate_armed = c.boolean("calibrate_while_armed", true);
        nav.limits.track_gps = c.boolean("gps_alignment_tracking", true);
        nav.limits.tracking_tau_s = c.number("gps_alignment_tau_s", 5, 1, 30);
        nav.limits.tracking_position_rate = c.number("gps_alignment_position_rate_mps", 0.05, 0.01, 0.2);
        nav.limits.tracking_yaw_rate = c.number("gps_alignment_yaw_rate_degps", 0.25, 0.05, 1) * pi / 180;
        nav.limits.tracking_position_bound = c.number("gps_alignment_position_bound_m", 2, 0.5, 3);
        nav.limits.tracking_yaw_bound = c.number("gps_alignment_yaw_bound_deg", 10, 5, 15) * pi / 180;
        nav.limits.tracking_velocity_bound = c.number("gps_alignment_velocity_bound_mps", 0.5, 0.1, 3);
        nav.limits.position_spread = c.number("alignment_position_spread_m", 0.15, 0.01, 0.5);
        nav.limits.max_age_s = c.number("max_measurement_age_s", 0.2, 0.05, 0.25);
        ReadinessAnnouncer announcer;
        announcer.enabled = c.boolean("statustext_enabled", true);
        announcer.min_interval_ns = uint64_t(c.number("statustext_min_interval_s", 2, 0.5, 30) * 1e9);
        KeepAlive keepalive;
        keepalive.enabled = c.boolean("keepalive_odometry", true);
        keepalive.interval_ns = uint64_t(c.number("keepalive_interval_s", 0.1, 0.02, 0.2) * 1e9);
        keepalive.stamp_lag_ns = uint64_t((nav.limits.max_age_s + 0.01) * 1e9);
        nav.limits.ready_dwell_s = c.number("readiness_dwell_s", 2, 1, 30);
        nav.limits.max_speed = c.number("max_speed_mps", 15, 0.5, 50);
        nav.limits.max_accel = c.number("max_accel_mps2", 25, 1, 100);
        nav.limits.min_quality = int(c.number("min_quality", 50, 1, 100));
        fc.sysid = uint8_t(c.number("autopilot_sysid", 1, 1, 254));
        fc.gps_instance = int(c.number("gps_heading_instance", 0, 0, 1));
        fc.gps_min_fix = int(c.number("gps_min_fix", 3, 3, 6));
        fc.gps_max_hacc = c.number("gps_max_hacc_m", 1.5, 0.05, 5);
        fc.gps_max_sacc = c.number("gps_max_sacc_mps", 0.3, 0.01, 1);
        fc.gps_yaw_offset = c.number("gps_reported_yaw_offset_deg", 0, -180, 180) * pi / 180;
        fc.max_heading_difference = c.number("gps_ahrs_yaw_error_deg", 5, 1, 15) * pi / 180;
        const int baud = int(c.number("baud", 1500000, 57600, 1500000));
        if (baud != 57600 && baud != 115200 && baud != 921600 && baud != 1500000)
            throw std::runtime_error("unsupported baud");
        ipc_path = c.text("pose_socket", "/tmp/chobits_server");
        const auto reset_path = c.text("reset_counter_file", "/tmp/vnav-proxy-reset");
        const auto csv_path = c.text("csv_log", "/tmp/vnav-proxy.csv");
        const uint64_t csv_max_bytes = uint64_t(c.number("csv_max_mb", 64, 1, 4096) * 1024 * 1024);
        const auto alignment_path = c.text("alignment_report", "/tmp/vnav-alignment.json");
        const auto log_options = read_log_options(c);
        if (c.boolean("automatic_switching"))
            throw std::runtime_error(
                "automatic switching requires a separate validation milestone");
        c.finish();
        if (check) {
            std::cout << "valid configuration; extrinsics=" << verified
                      << " baseline=" << baseline_verified << " latency=" << latency_verified
                      << '\n';
            return 0;
        }
        diagnostics.start(diagnostics_path);
        std::cout << "diagnostics_log=" << diagnostics_path << " enabled=" << diagnostics.enabled() << '\n';
        // One timestamped file per process start (see session_log.hpp). Never fatal.
        if (start_session_log("mavlink_udp", log_options))
            std::cout << "session_log=" << session_log().path() << '\n';
        else
            std::cerr << "session log disabled: " << (log_options.enabled ? session_log().last_error() : "log_enabled=false") << '\n';
        logf(LogLevel::Info, "config",
             "config=%s uart=%s baud=%d extrinsics_verified=%d baseline_verified=%d latency_verified=%d "
             "auto_calibration=%d startup_mode=%d expected_viso_delay_ms=%.0f max_measurement_age_s=%.3f "
             "readiness_dwell_s=%.2f pose_socket=%s keepalive_odometry=%d keepalive_interval_s=%.3f "
             "handover_yaw_error_deg=%.2f handover_position_error_m=%.3f handover_velocity_error_mps=%.3f "
             "gps_alignment_velocity_bound_mps=%.3f calibrate_while_armed=%d statustext_enabled=%d "
             "statustext_min_interval_s=%.2f",
             config_path.c_str(), argc > 1 ? argv[1] : "/dev/ttyAMA0", baud, int(verified),
             int(baseline_verified), int(latency_verified), int(auto_calibration), int(startup.mode),
             double(fc.required_params["VISO_DELAY_MS"]), nav.limits.max_age_s, nav.limits.ready_dwell_s,
             ipc_path.c_str(), int(keepalive.enabled), keepalive.interval_ns * 1e-9,
             nav.limits.attitude_error * 180 / pi, nav.limits.position_error, nav.limits.velocity_error,
             nav.limits.tracking_velocity_bound, int(nav.limits.calibrate_armed), int(announcer.enabled),
             announcer.min_interval_ns * 1e-9);
        Serial serial(argc > 1 ? argv[1] : "/dev/ttyAMA0", baud);
        startup.load_cache();
        ipc = bind_unix(ipc_path);
        // Files written while running never stop the bridge (see runfiles.hpp). An unusable reset
        // counter holds publication (keep-alives continue) and is retried once a second; an
        // unusable CSV or alignment report is reported and navigation carries on.
        ResetCounter reset_store;
        reset_store.path = reset_path;
        if (!reset_store.load(monotonic_ns())) {
            std::cerr << "reset counter unusable (" << reset_store.error << "); publication held until it can be read\n";
            logf(LogLevel::Error, "reset-counter", "cannot read %s (%s); publication is held, retrying every second",
                 reset_path.c_str(), reset_store.error.c_str());
        }
        nav.mav_reset = reset_store.persisted;
        ChangeLog reset_store_log(1.0), csv_log(1.0);
        CsvLog csv;
        if (!csv.open(csv_path,
                      "host_ns,sensor_ns,capture_ns,session,generation,sequence,quality,"
                      "state,raw_px,raw_py,raw_pz,raw_yaw,raw_vx,raw_vy,raw_vz,nav_px,nav_"
                      "py,nav_pz,nav_yaw,body_vx,body_vy,body_vz,published,reason\n",
                      csv_max_bytes, monotonic_ns()))
            std::cerr << "measurement CSV disabled (" << csv.last_error << " " << csv_path << "); navigation continues\n";
        signal(SIGINT, signal_handler);
        signal(SIGTERM, signal_handler);
        signal(SIGUSR1, signal_handler);
        StreamGuard guard;
        TransitionMonitor transition;
        mavlink_status_t parser{};
        mavlink_message_t message{};
        uint64_t received = 0, rejected = 0, transmitted = 0, last_status = 0, last_tick = 0,
                 last_params = 0, last_hb = 0, last_pose = 0;
        uint64_t sync_request = 0, calibration_deadline = 0, prev_rx = 0, prev_tx = 0;
        // Session-log state: transitions are logged once (throttled) instead of every loop.
        ChangeLog link_log(0.25), nav_log(0.25), publish_log(0.25), reject_log(0.5);
        std::string publish_state = "no packet yet";
        bool gap_open = false;
        uint64_t logged_alignment_losses = 0;
        // ArduPilot's VisOdom health timer sees ANY ODOMETRY, so gaps are tracked over valid
        // poses and keep-alives together (last_odom_tx); last_pose stays "last valid pose".
        uint64_t last_odom_tx = 0, keepalives = 0;
        ChangeLog keepalive_log(0.5);
        std::string keepalive_state = keepalive.enabled ? "pending" : "disabled";
        auto note_odometry_tx = [&](uint64_t at) {
            const double gap_ms = last_odom_tx ? (at - last_odom_tx) * 1e-6 : 0;
            if (gap_open || gap_ms >= 150)
                logf(gap_ms >= 300 ? LogLevel::Error : LogLevel::Warn, "odometry",
                     "ODOMETRY resumed after %.0f ms without any message%s", gap_ms,
                     gap_ms >= 300 ? " (>= 300 ms: ArduPilot reports VisOdom not healthy)" : "");
            gap_open = false;
            last_odom_tx = at;
        };
        size_t param_index = 0;
        double last_age = 0;
        std::string rejection = "waiting";
        // VISO_QUAL_MIN first: the keep-alive needs it, and reading the list in order puts it ~3 s into
        // startup, which is ~3 s of "PreArm: VisOdom: not healthy" after every proxy restart.
        std::vector<std::string> keys{"VISO_QUAL_MIN"};
        for (auto &kv : fc.required_params)
            if (kv.first != "VISO_QUAL_MIN")
                keys.push_back(kv.first);
        keys.push_back("VISO_POS_M_NSE");
        keys.push_back("VISO_VEL_M_NSE");
        keys.push_back("VISO_YAW_M_NSE");
        auto command = [&](uint16_t id, float a, float b) {
            mavlink_message_t m;
            mavlink_msg_command_long_pack(fc.sysid, 191, &m, fc.sysid, 1, id, 0, a, b, 0, 0, 0, 0,
                                          0);
            serial.send(m);
        };
        while (running) {
          // A lost port (LinkLost) is not fatal: it is closed and reopened here while everything
          // else, above all the alignment and the VINS input, carries on. See uart.hpp.
          try {
            if (!serial.connected() && serial.reopen(monotonic_ns()))
                mavlink_reset_channel_status(MAVLINK_COMM_0); // no half frame from before the loss
            // poll() ignores a negative descriptor, so the pose input is served without a port too.
            pollfd fds[2] = {{serial.fd, short(POLLIN | (serial.busy() ? POLLOUT : 0)), 0},
                             {ipc, POLLIN, 0}};
            if (poll(fds, 2, 20) < 0 && errno != EINTR)
                throw std::runtime_error("poll");
            const uint64_t now = monotonic_ns();
            if (fds[0].revents & (POLLERR | POLLHUP | POLLNVAL))
                throw LinkLost("UART disconnected");
            if (fds[0].revents & POLLOUT)
                serial.flush();
            if (fds[0].revents & POLLIN) {
                uint8_t bytes[4096];
                ssize_t n = read(serial.fd, bytes, sizeof(bytes));
                if (n < 0 && errno != EAGAIN && errno != EINTR)
                    throw LinkLost(std::string("UART read failure (") + std::strerror(errno) + ")");
                for (ssize_t i = 0; i < n; ++i)
                    if (mavlink_parse_char(MAVLINK_COMM_0, bytes[i], &message, &parser)) {
                        if (message.sysid == fc.sysid && message.compid == 1 &&
                            message.msgid == MAVLINK_MSG_ID_TIMESYNC) {
                            mavlink_timesync_t t;
                            mavlink_msg_timesync_decode(&message, &t);
                            if (t.tc1 > 0 && uint64_t(t.ts1) == sync_request)
                                fc.clock.response(t.ts1, t.tc1, now);
                        }
                        fc.consume(message, now);
                    }
            }
            if (fc.clock.jumped) {
                nav.invalidate("autopilot clock reset; reinitialization required");
                fc.firmware_ok = false;
                fc.clock.jumped = false;
                fc.clear_epoch();
            }
            startup.tick(fc, nav, now, [&](const mavlink_message_t &m) { serial.send(m); });
            if (calibration_requested) {
                calibration_requested = 0;
                calibration_deadline = now + 30000000000ULL;
                std::cout << "calibration requested\n";
                logf(LogLevel::Info, "calibration", "requested by SIGUSR1; waiting up to 30 s for a stationary healthy VINS");
            }
            if (fds[1].revents & POLLIN)
                for (int batch = 0; batch < 16; ++batch) {
                    uint8_t bytes[max_datagram];
                    ssize_t n = receive_packet(ipc, bytes, sizeof(bytes));
                    if (n < 0)
                        break;
                    ++received;
                    Packet packet;
                    bool changed = false;
                    std::string why;
                    bool accepted = false;
                    Pose out;
                    if (n > ssize_t(sizeof(bytes)) || !decode(bytes, size_t(n), packet, why) ||
                        packet.h.kind != Kind::Pose) {
                        ++rejected;
                        rejection = why.empty() ? "kind/size" : why;
                        diagnostics.reject("decode", rejection);
                        if (reject_log.changed("decode: " + rejection, now))
                            logf(LogLevel::Warn, "ipc", "VINS packet rejected (decode): %s", rejection.c_str());
                        continue;
                    }
                    diagnostics.input(packet.h, packet.pose);
                    if (!guard.accept(packet.h, now, uint64_t(nav.limits.max_age_s * 1e9), why,
                                      changed, !(packet.h.flags & PoseValid))) {
                        ++rejected;
                        rejection = why;
                        diagnostics.reject("stream_guard", rejection);
                        if (reject_log.changed("guard: " + rejection, now))
                            logf(LogLevel::Warn, "ipc", "VINS packet rejected (stream guard): %s", rejection.c_str());
                        if (nav.ready)
                            nav.reason = "VINS stream rejected: " + rejection;
                        nav.ready = false;
                        continue;
                    }
                    last_age = (now - std::min(now, packet.h.capture_ns)) * 1e-9;
                    auto ref = fc.reference(packet.h.capture_ns, now);
                    ref.indoor_allowed = startup.indoor_requested;
                    if (calibration_deadline && now > calibration_deadline) {
                        calibration_deadline = 0;
                        std::cout << "calibration request expired\n";
                        logf(LogLevel::Warn, "calibration", "request expired after 30 s without a stationary healthy VINS");
                    }
                    // Collect a provisional transform on the bench or, with calibrate_while_armed,
                    // while armed on GPS source 1 (never on source 2). The vehicle must be
                    // stationary either way. Publication below still requires every verification flag.
                    const uint32_t calibration_flags = CameraOK | ImuOK | ClockOK | PoseValid;
                    const bool healthy_stationary_vins =
                        (packet.h.flags & calibration_flags) == calibration_flags &&
                        packet.pose.state == State::Healthy && packet.pose.quality >= nav.limits.min_quality &&
                        now >= packet.h.capture_ns &&
                        now - packet.h.capture_ns <= uint64_t(nav.limits.max_age_s * 1e9) &&
                        norm(packet.pose.v) <= nav.limits.stationary_speed &&
                        norm(packet.pose.omega) <= nav.limits.stationary_rate;
                    const bool automatic_start = auto_calibration && !nav.aligned && !nav.collecting;
                    if ((calibration_deadline || automatic_start) && healthy_stationary_vins) {
                        bool started = false;
                        if (startup.indoor_requested && ref.origin_ready && fc.base_ready(now))
                            started = nav.request_indoor(ref, startup.indoor_heading);
                        else if (startup.mode != StartupMode::Indoor && ref.valid &&
                            (ref.disarmed || nav.limits.calibrate_armed) &&
                            ref.source1 && ref.gps_ready && norm(ref.v) <= nav.limits.stationary_speed &&
                            norm(ref.omega) <= nav.limits.stationary_rate)
                            started = nav.request_calibration(ref);
                        if (started) {
                            calibration_deadline = 0;
                            if (automatic_start)
                                std::cout << "automatic calibration started: " << frame_name(nav.frame) << '\n';
                            logf(LogLevel::Info, "calibration", "%s calibration started frame=%s",
                                 automatic_start ? "automatic" : "requested", frame_name(nav.frame));
                        }
                    }
                    const bool was_aligned = nav.aligned;
                    const bool candidate = nav.process(packet.h, packet.pose, now, ref, out);
                    if (!nav.aligned && !nav.collecting && nav.reason == "calibration required") {
                        if (!ref.disarmed && !(nav.limits.calibrate_armed && !startup.indoor_requested))
                            nav.reason = "initialization waiting for disarmed vehicle";
                        else if (fc.rc < 0 || !fc.rc_ns || now - fc.rc_ns >= 700000000ULL)
                            nav.reason = "initialization waiting for valid RC7 input";
                        else if (startup.indoor_requested && !ref.origin_ready)
                            nav.reason = startup.origin_status;
                        else if (startup.mode == StartupMode::Indoor && !ref.source2)
                            nav.reason = "indoor startup waiting for RC7 middle";
                        else if (startup.mode == StartupMode::Auto && ref.source2 && fc.any_3d_fix(now))
                            nav.reason = "auto startup sees a 3D fix; select GPS source or explicit indoor mode";
                        else if (startup.mode != StartupMode::GPS && ref.source2 && !startup.indoor_requested)
                            nav.reason = "indoor startup waiting for GPS-absence dwell";
                        else if (ref.source1 && !fc.gps_healthy(now))
                            nav.reason = "GPS initialization waiting for valid heading/fix/accuracy";
                    }
                    if (nav.aligned && !was_aligned)
                        logf(LogLevel::Info, "align", "aligned frame=%s yaw_offset_deg=%.2f yaw_std_deg=%.3f session=%llu generation=%u",
                             frame_name(nav.frame), nav.alignment_yaw * 180 / pi, nav.alignment_std * 180 / pi,
                             (unsigned long long)packet.h.session, (unsigned)packet.h.generation);
                    if (nav.alignment_losses != logged_alignment_losses) {
                        logged_alignment_losses = nav.alignment_losses;
                        logf(LogLevel::Warn, "align", "alignment lost (total %llu): %s",
                             (unsigned long long)nav.alignment_losses, nav.last_alignment_loss.c_str());
                    }
                    if (nav.aligned && !was_aligned) {
                        // Evidence only: a report that cannot be written must not stop navigation.
                        std::ofstream report(alignment_path);
                        if (!report) {
                            const int open_errno = errno;
                            std::cerr << "cannot write alignment report " << alignment_path << "; continuing\n";
                            logf(LogLevel::Error, "align", "cannot write alignment report %s (%s); navigation continues",
                                 alignment_path.c_str(), std::strerror(open_errno));
                        }
                        report << "{\n  \"session\": " << packet.h.session
                               << ",\n  \"generation\": " << packet.h.generation
                               << ",\n  \"frame\": \"" << frame_name(nav.frame) << "\""
                               << ",\n  \"yaw_offset_rad\": " << nav.alignment_yaw
                               << ",\n  \"yaw_std_rad\": " << nav.alignment_std
                               << ",\n  \"nav_from_world_wxyz\": [";
                        for (int i = 0; i < 4; ++i)
                            report << (i ? ", " : "") << nav.transform.nav_from_world[i];
                        report << "],\n  \"translation_ned_m\": [";
                        for (int i = 0; i < 3; ++i)
                            report << (i ? ", " : "") << nav.transform.translation[i];
                        report << "]\n}\n";
                    }
                    const bool indoor = nav.frame == AlignmentFrame::Indoor;
                    auto blocker = candidate ? publication_blocker(fc, now, indoor, packet.pose.quality,
                        verified, baseline_verified, latency_verified) : nav.reason;
                    // A new frame epoch is saved before its first packet can reach the FC. If it
                    // cannot be saved, hold publication (do not exit); keep-alives continue.
                    if (candidate && blocker.empty() && !reset_store.ensure(nav.mav_reset, now))
                        blocker = "reset counter not saved: " + reset_store.error;
                    // No port: say so (log, CSV, counters) instead of "publishing" into nothing.
                    // The alignment is untouched; publication resumes with the port.
                    if (candidate && blocker.empty() && !serial.connected())
                        blocker = "serial port to the autopilot lost";
                    if (candidate && blocker.empty()) {
                        float q[4], pcov[21], vcov[21];
                        for (int i = 0; i < 4; ++i)
                            q[i] = float(out.q[i]);
                        covariance(out, pcov);
                        std::fill(vcov, vcov + 21, std::numeric_limits<float>::quiet_NaN());
                        mavlink_message_t m;
                        mavlink_msg_odometry_pack(
                            fc.sysid, 191, &m, packet.h.capture_ns / 1000, MAV_FRAME_LOCAL_FRD,
                            MAV_FRAME_BODY_FRD, out.p[0], out.p[1], out.p[2], q, out.v[0], out.v[1],
                            out.v[2], out.omega[0], out.omega[1], out.omega[2], pcov, vcov,
                            nav.mav_reset, MAV_ESTIMATOR_TYPE_VIO, packet.pose.quality);
                        serial.send(m);
                        ++transmitted;
                        last_pose = now;
                        diagnostics.published(now);
                        accepted = true;
                        note_odometry_tx(now);
                    } else {
                        if (candidate) {
                            nav.ready = false;
                            nav.reason = blocker;
                        }
                        ++rejected;
                        rejection = nav.reason;
                        diagnostics.reject(candidate ? "publication" : "navigation", rejection);
                    }
                    // Why is (or is not) ODOMETRY flowing? Logged on every change, with time.
                    publish_state = accepted ? std::string("publishing")
                                             : (candidate ? "blocked: " + blocker : "not ready: " + nav.reason);
                    if (publish_log.changed(publish_state, now)) {
                        const auto held = publish_log.take_suppressed();
                        logf(accepted ? LogLevel::Info : LogLevel::Warn, "publish", "%s quality=%d vins_state=%d%s",
                             publish_state.c_str(), int(packet.pose.quality), int(packet.pose.state),
                             held ? (" (" + std::to_string(held) + " rapid changes held back)").c_str() : "");
                    }
                    const auto &raw = packet.pose;
                    std::ostringstream row;
                    row << now << ',' << packet.h.sensor_ns << ',' << packet.h.capture_ns << ','
                        << packet.h.session << ',' << packet.h.generation << ','
                        << packet.h.sequence << ',' << int(raw.quality) << ',' << int(raw.state)
                        << ',' << raw.p[0] << ',' << raw.p[1] << ',' << raw.p[2] << ','
                        << yaw(raw.q) << ',' << raw.v[0] << ',' << raw.v[1] << ',' << raw.v[2]
                        << ',' << out.p[0] << ',' << out.p[1] << ',' << out.p[2] << ','
                        << yaw(out.q) << ',' << out.v[0] << ',' << out.v[1] << ',' << out.v[2]
                        << ',' << accepted << ',' << nav.reason;
                    csv.line(row.str());
                }
            if (keepalive.enabled) {
                // Quality -1 ODOMETRY refreshes ArduPilot's 300 ms VisOdom health timer but is
                // never given to the EKF (see keepalive.hpp). Sent only when nothing else is flowing.
                const auto why_not = serial.connected() ? KeepAlive::blocker(fc, now)
                                                        : std::string("serial port to the autopilot lost");
                keepalive_state = why_not.empty() ? "active" : "suspended: " + why_not;
                if (keepalive_log.changed(keepalive_state, now))
                    logf(why_not.empty() ? LogLevel::Info : LogLevel::Warn, "keepalive", "%s", keepalive_state.c_str());
                if (why_not.empty() && keepalive.due(now, last_odom_tx)) {
                    note_odometry_tx(now);
                    // The counter the FC already knows: an epoch that is not saved yet is never announced.
                    serial.send(keepalive.pack(fc.sysid, now, reset_store.persisted));
                    ++keepalives;
                }
            }
            if (last_odom_tx && !gap_open && now - last_odom_tx >= 150000000ULL) {
                gap_open = true;
                logf(LogLevel::Warn, "odometry", "no ODOMETRY of any kind for %.0f ms so far; publish state: %s; keepalive: %s",
                     (now - last_odom_tx) * 1e-6, publish_state.c_str(), keepalive_state.c_str());
            }
            {
                char link[256];
                std::snprintf(link, sizeof(link),
                              "heartbeat=%d timesync=%d firmware_ok=%d firmware=0x%x params_ok=%d gps_ok=%d armed=%d rc=%d origin=%d",
                              int(fc.live(now)), int(fc.clock.ready(now)), int(fc.firmware_ok), fc.firmware_version,
                              int(fc.params_ok()), int(fc.gps_healthy(now)), int(fc.armed), fc.rc, int(fc.origin.valid()));
                if (link_log.changed(link, now)) {
                    std::string detail;
                    if (!fc.params_ok(&detail))
                        detail = " params_detail=\"" + detail + "\"";
                    else
                        detail.clear();
                    logf(LogLevel::Info, "fc", "%s%s", link, detail.c_str());
                }
                char navstate[400];
                std::snprintf(navstate, sizeof(navstate),
                              "aligned=%d collecting=%d ready=%d frame=%s tracking_gps=%d origin_status=\"%s\" reason=\"%s\"",
                              int(nav.aligned), int(nav.collecting), int(nav.ready), frame_name(nav.frame),
                              int(nav.tracking_gps), startup.origin_status.c_str(), nav.reason.c_str());
                if (nav_log.changed(navstate, now))
                    logf(LogLevel::Info, "nav", "%s", navstate);
            }
            if (!last_pose || now - last_pose > 250000000ULL) {
                if (nav.ready)
                    nav.reason = "no VINS data for 250 ms";
                nav.ready = false;
            }
            // Tell the pilot about every ready/not-ready change (rate limited; see statustext.hpp).
            if (announcer.due(nav.ready, now) && fc.live(now)) {
                const bool state = nav.ready;
                const std::string text = ReadinessAnnouncer::text(state, nav);
                serial.send(ReadinessAnnouncer::pack(fc.sysid, state, text));
                announcer.mark_sent(state, now);
                logf(state ? LogLevel::Info : LogLevel::Warn, "statustext", "sent to GCS: %s | reason=%s",
                     text.c_str(), nav.reason.c_str());
            }
            reset_store.ensure(nav.mav_reset, now);
            if (reset_store_log.changed(reset_store.error.empty() ? "ok" : reset_store.error, now)) {
                if (reset_store.error.empty())
                    logf(LogLevel::Info, "reset-counter", "saved: %d in %s", int(reset_store.persisted), reset_path.c_str());
                else
                    logf(LogLevel::Error, "reset-counter", "%s cannot be %s (%s); publication is held, retrying every second (failures %llu)",
                         reset_path.c_str(), reset_store.loaded ? "written" : "read", reset_store.error.c_str(),
                         (unsigned long long)reset_store.failures);
            }
            if (now - last_hb > 1000000000ULL) {
                last_hb = now;
                mavlink_message_t m;
                mavlink_msg_heartbeat_pack(fc.sysid, 191, &m, MAV_TYPE_ONBOARD_CONTROLLER,
                                           MAV_AUTOPILOT_INVALID, 0, 0, MAV_STATE_ACTIVE);
                serial.send(m);
            }
            if (fc.live(now) && now - last_tick > 1000000000ULL) {
                last_tick = now;
                sync_request = now;
                mavlink_message_t m;
                mavlink_msg_timesync_pack(fc.sysid, 191, &m, 0, int64_t(now), fc.sysid, 1);
                serial.send(m);
                command(MAV_CMD_REQUEST_MESSAGE, MAVLINK_MSG_ID_AUTOPILOT_VERSION, 0);
                command(MAV_CMD_REQUEST_MESSAGE, MAVLINK_MSG_ID_GPS_GLOBAL_ORIGIN, 0);
                const int ids[] = {
                    MAVLINK_MSG_ID_ATTITUDE_QUATERNION, MAVLINK_MSG_ID_LOCAL_POSITION_NED,
                    MAVLINK_MSG_ID_RC_CHANNELS,         MAVLINK_MSG_ID_EKF_STATUS_REPORT,
                    MAVLINK_MSG_ID_GPS_RAW_INT,         MAVLINK_MSG_ID_GPS2_RAW};
                for (int id : ids)
                    command(MAV_CMD_SET_MESSAGE_INTERVAL, float(id),
                            id == MAVLINK_MSG_ID_ATTITUDE_QUATERNION ? 20000 : 50000);
            }
            if (fc.live(now) && now - last_params > 100000000ULL) {
                last_params = now;
                const auto key = keys[param_index++ % keys.size()];
                mavlink_message_t m;
                mavlink_msg_param_request_read_pack(fc.sysid, 191, &m, fc.sysid, 1, key.c_str(),
                                                    -1);
                serial.send(m);
            }
            transition.update(now * 1e-9, fc.rc, fc.gps_healthy(now), nav.ready);
            if (now - last_status >= 1000000000ULL) {
                const double dt = last_status ? (now - last_status) * 1e-9 : 1;
                last_status = now;
                csv.flush(now);
                if (csv_log.changed(csv.last_error.empty() ? "ok" : csv.last_error, now) && !csv.last_error.empty())
                    logf(LogLevel::Warn, "csv", "measurement CSV %s: %s; navigation continues (errors %llu)", csv_path.c_str(),
                         csv.last_error.c_str(), (unsigned long long)csv.errors);
                std::string parameter_report;
                fc.params_ok(&parameter_report);
                diagnostics.status(now, received, transmitted, fc, nav, startup, serial.errors);
                std::ostringstream status_line;
                status_line << "VNAV rx_hz=" << (received - prev_rx) / dt
                          << " tx_hz=" << (transmitted - prev_tx) / dt << " rejected=" << rejected
                          << " ipc_lost=" << guard.lost << " age_s=" << last_age
                          << " fc_offset_ms=" << fc.clock.offset_ns / 1e6
                          << " firmware=" << std::hex << fc.firmware_version << std::dec
                          << " firmware_ok=" << fc.firmware_ok << " params=" << fc.params_ok()
                          << " mounting=" << verified << " baseline=" << baseline_verified
                          << " latency_verified=" << latency_verified
                          << " gps_ok=" << fc.gps_healthy(now) << " gps_fix=" << int(fc.gps.fix)
                          << " gps_3d_present=" << fc.any_3d_fix(now)
                          << " gps_yaw_cd=" << fc.gps.yaw_cd << " gps_hacc=" << fc.gps.hacc
                          << " gps_sacc=" << fc.gps.sacc << " aligned=" << nav.aligned
                          << " frame=" << frame_name(nav.frame) << " origin=" << fc.origin.valid()
                          << " cached_origin=" << startup.cached_valid
                          << " origin_cache_error=\"" << startup.cache_error << "\""
                          << " collecting=" << nav.collecting << " tracking_gps=" << nav.tracking_gps
                          << " ready=" << nav.ready
                          << " mav_reset=" << int(nav.mav_reset)
                          << " alignment_losses=" << nav.alignment_losses
                          << " alignment_loss=\"" << nav.last_alignment_loss << "\""
                          << " diagnostic_errors=" << diagnostics.errors
                          << " rc=" << fc.rc << " state=" << int(transition.state)
                          << " yaw_offset_deg=" << nav.alignment_yaw * 180 / pi
                          << " uart_errors=" << serial.errors
                          << " uart_dropped_stale=" << serial.dropped_stale
                          << " uart_dropped_overflow=" << serial.dropped_overflow
                          << " uart_connected=" << int(serial.connected())
                          << " uart_disconnects=" << serial.disconnects
                          << " uart_reconnects=" << serial.reconnects
                          << " uart_dropped_disconnected=" << serial.dropped_disconnected
                          << " keepalive_tx=" << keepalives << " keepalive=\"" << keepalive_state << "\""
                          << " statustext_tx=" << announcer.sent
                          << " reset_counter_saved=" << reset_store.saved(nav.mav_reset)
                          << " csv_errors=" << csv.errors
                          << " reason=" << nav.reason
                          << " reject=" << rejection << " params_detail=\"" << parameter_report
                          << "\"";
                std::cout << status_line.str() << std::endl;
                log_line(LogLevel::Info, "status", status_line.str());
                prev_rx = received;
                prev_tx = transmitted;
            }
          } catch (const LinkLost &e) {
            serial.lost(monotonic_ns(), e.what());
          }
        }
        close(ipc);
        unlink(ipc_path.c_str());
        diagnostics.finish("normal shutdown");
        session_log().stop("normal shutdown (signal or loop exit)");
        return 0;
    } catch (const std::exception &e) {
        diagnostics.finish(e.what());
        std::cerr << "bridge stopped: " << e.what() << '\n';
        logf(LogLevel::Error, "fatal", "bridge stopped: %s", e.what());
        session_log().stop(std::string("exception: ") + e.what()); // joins writer: the line is on disk
        if (ipc >= 0) {
            close(ipc);
            unlink(ipc_path.c_str());
        }
        return 1;
    }
}
