from pathlib import Path
import re, shutil, tempfile

p = Path('include/navbridge/navigation.hpp')
cpp = Path('my_mavlink_udp.cpp')
s, main = p.read_text(), cpp.read_text()
marker = '// GPS_ALIGNMENT_TRACKING_V1'
if marker in s:
    raise SystemExit('Already patched; continue with the rebuild.')
if 'horizontal_norm' not in s or 'mounting/tilt mismatch' in s:
    raise SystemExit('Apply the preceding XY/yaw fix first; no files changed.')

def replace_once(old, new):
    global s
    if s.count(old) != 1:
        raise SystemExit('Unexpected navigation code; no files changed.')
    s = s.replace(old, new, 1)

fields = '''    bool track_gps = true;
    double tracking_tau_s = 5, tracking_position_rate = 0.05;
    double tracking_yaw_rate = 0.25 * pi / 180;
    double tracking_position_bound = 2, tracking_yaw_bound = 10 * pi / 180;
''' 
method = '''    // Follow only the independent, healthy GPS reference. Corrections are
    // bounded and pivot about the current body position, so rotating a VINS
    // world far from its origin cannot create a position jump. Freeze on source
    // 2, missing/bad GPS, a data gap, or a large reference/velocity discrepancy.
    bool track_reference(const Pose &p, const Reference &r, double dt) {
        if (!aligned || !limits.track_gps || !r.valid || !r.source1 || !r.gps_ready ||
            !finite(r.q) || !finite(r.p) || !finite(r.v) ||
            !std::isfinite(dt) || dt <= 0 || dt > limits.max_gap_s)
            return false;
        const Pose before = transform.apply(p);
        const double dy = wrap(yaw(r.q) - yaw(before.q));
        const Vec dp = sub(r.p, before.p);
        const double distance = horizontal_norm(dp);
        if (std::abs(dy) > limits.tracking_yaw_bound ||
            distance > limits.tracking_position_bound ||
            horizontal_norm(sub(rotate(before.q, before.v), r.v)) > 0.5)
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
''' 
replace_once('    int min_samples = 40, min_quality = 50;',
             fields + '    int min_samples = 40, min_quality = 50;')
replace_once('bool aligned = false, collecting = false, ready = false;',
             'bool aligned = false, collecting = false, ready = false, tracking_gps = false;')
replace_once('aligned = ready = collecting = false;',
             'aligned = ready = collecting = tracking_gps = false;')
signature = '    bool process(const Header &h, const Pose &p, uint64_t now, const Reference &r, Pose &out) {'
replace_once(signature, marker + '\n' + method + signature + '\n        tracking_gps = false;')
replace_once('        bool gap = false;',
             '        bool gap = false;\n        double alignment_dt = 0;')
replace_once('            gap = dt > limits.max_gap_s;',
             '            alignment_dt = dt;\n            gap = dt > limits.max_gap_s;')
replace_once('        out = transform.apply(p);',
             '        tracking_gps = track_reference(p, r, alignment_dt);\n        out = transform.apply(p);')
main, count = re.subn(r'<<\s*" collecting="\s*<<\s*nav\.collecting',
    lambda m: m[0] + ' << " tracking_gps=" << nav.tracking_gps', main)
if count != 1:
    raise SystemExit('Unexpected status output; no files changed.')
backup = Path(tempfile.mkdtemp(prefix='proxy-gps-track-backup-', dir='.'))
shutil.copy2(p, backup / p.name)
shutil.copy2(cpp, backup / cpp.name)
p.write_text(s)
cpp.write_text(main)
print('GPS-only bounded alignment installed. Backup:', backup)
print('Configuration and publication verification flags are unchanged.')
