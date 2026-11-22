from pathlib import Path
import re, shutil, tempfile
p = Path('my_mavlink_udp.cpp')
s = p.read_text()
if 'const bool auto_calibration =' in s:
    raise SystemExit('Already patched; rebuild and restart the proxy.')
anchor = 'const bool latency_verified = c.boolean("latency_verified");'
if s.count(anchor) != 1:
    raise SystemExit('Unexpected configuration code; no files changed.')
s = s.replace(anchor, anchor + '\n        const bool auto_calibration = c.boolean("auto_calibration", true);')
block = r'''const uint32_t calibration_flags = CameraOK | ImuOK | ClockOK | PoseValid;
                    const bool automatic_start = auto_calibration && !nav.aligned && !nav.collecting &&
                        (packet.h.flags & calibration_flags) == calibration_flags &&
                        packet.pose.state == State::Healthy && packet.pose.quality >= nav.limits.min_quality &&
                        now >= packet.h.capture_ns &&
                        now - packet.h.capture_ns <= uint64_t(nav.limits.max_age_s * 1e9) &&
                        norm(packet.pose.v) <= nav.limits.stationary_speed &&
                        norm(ref.v) <= nav.limits.stationary_speed &&
                        norm(packet.pose.omega) <= nav.limits.stationary_rate &&
                        norm(ref.omega) <= nav.limits.stationary_rate;
                    if ((calibration_deadline || automatic_start) && ref.valid && ref.disarmed && ref.source1 &&
                        ref.gps_ready)
                        if (nav.request_calibration(ref)) {
                            calibration_deadline = 0;
                            if (automatic_start)
                                std::cout << "automatic calibration started\n";
                        }'''
pattern = (r'if\s*\(calibration_deadline\s*&&\s*ref\.valid\s*&&\s*ref\.disarmed'
           r'\s*&&\s*ref\.source1\s*&&\s*ref\.gps_ready\)\s*'
           r'if\s*\(nav\.request_calibration\(ref\)\)\s*calibration_deadline\s*=\s*0;')
s, count = re.subn(pattern, lambda _: block, s)
if count != 1:
    raise SystemExit('Unexpected calibration code; no files changed.')
reason = '''nav.reason = !verified ? "extrinsics verification required" :
                                !baseline_verified ? "GPS baseline verification required" :
                                !latency_verified ? "latency verification required" :
                                "publication telemetry/quality gate";'''
s = s.replace('nav.reason = "publication verification/telemetry gate";', reason)
backup = Path(tempfile.mkdtemp(prefix='proxy-auto-cal-backup-', dir='.'))
shutil.copy2(p, backup / p.name)
p.write_text(s)
print('Automatic calibration enabled by default. Backup:', backup)
print('Verification flags and active configuration are unchanged.')
