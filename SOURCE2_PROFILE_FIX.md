# Source-2 handover check correction

`INDOOR_STARTUP.md` describes the additional local-frame startup and persistent
origin cache. The GPS-aligned path and its source-2 handover checks remain.

The audited parameter profile selects ExternalNav horizontal position,
horizontal velocity and yaw. Height comes from the barometer; ExternalNav
vertical velocity is disabled. The previous gate compared full quaternion,
3D position and 3D velocity differences, rejecting measurements on quantities
that this profile does not fuse.

The gate now compares wrapped yaw and horizontal position/velocity differences
at the existing limits. Full attitude remains diagnostic. Raw pose continuity,
all-axis discontinuity checks, estimator health, timestamps, reset/session
handling, manual switching and publication verification gates remain active.

Stationary world-yaw/translation calibration no longer rejects a constant
roll/pitch mismatch. This is a provisional world-frame alignment, **not a
camera/IMU mounting calibration**. No roll/pitch correction or replacement
body_from_imu quaternion is estimated. All three publication verification flags
remain required for the GPS-aligned path. Indoor mode requires mounting and
latency verification and does not use a GPS-baseline heading.

The new configuration name is handover_yaw_error_deg. Existing installations
can retain handover_attitude_error_deg; it is accepted as the heading-limit
fallback. Do not overwrite the deployed configuration, YAML calibration,
expected VISO delay, GPS limits or measured mounting settings.

## Apply on the Raspberry Pi

Only the proxy changes. Rebuild the proxy and restart it with the existing
launcher. Automatic calibration is enabled by default (`auto_calibration=true`).
When alignment is missing, it waits for fresh healthy stationary VINS/reference
data and telemetry reporting disarmed GPS operation, then collects one window.
It does not continually restart that window. `SIGUSR1` remains available to
force a new calibration under the same disarmed GPS requirements:

```sh
sudo kill -USR1 "$(pgrep -x mavlink_udp)"
```

Run only one proxy instance. Do not start a second process on the Pixhawk UART.

The previous position/yaw alignment is stale; installing the check correction
alone does not realign it. Expect aligned=1 after the calibration window. If
mounting=0, baseline=0 or latency_verified=0, publication still stops and tx_hz
remains zero. Do not mark these flags true solely because this provisional
alignment succeeds.

After the initial calibration, the transform follows the independent
healthy GPS reference while the GPS source is reported active. This also applies
after arming. The default low-pass time constant is 5 seconds. Translation is
limited to 0.05 m/s horizontally, and yaw to 0.25 degrees/s. A yaw correction
pivots around the current body position, including the lever arm, so a distant
VINS origin cannot create a position jump. Height and mounting are not fitted.

Corrections stop on source 2, missing/unhealthy GPS, an invalid reference, a
measurement gap, a reference position error above 2 m, a reference yaw error
above 10 degrees or a horizontal velocity disagreement above 0.5 m/s. Larger
errors still fail readiness; the 0.5 m/5 degree handover limits are unchanged.
Reset/session changes still revoke alignment. Automatic calibration waits until
the vehicle is reported disarmed on GPS with healthy stationary measurements;
it never re-aligns an armed vehicle or uses a source-2-fed reference. An existing
alignment blocked by a publication verification flag does not trigger a new fit.
The limits above are bench defaults, not flight-validated tuning.

Source selection is inferred from the RC option-90 telemetry, as in the existing
release; use the supported RC source selector. Independent source changes made
through other commands are not tracked. The initial alignment JSON is a seed
snapshot; the CSV and runtime yaw offset reflect later GPS-follow corrections.

## Validation and limits

Native proxy compilation and ASan/UBSan unit checks passed. Coverage includes
60 seconds of slow GPS-reference wander, yaw wrap, a distant VINS origin, lever
arm, per-update correction bounds, freeze on invalid/GPS-denied references,
rejection of large reference/velocity jumps, gaps and estimator resets.
The real proxy also passed the UART/datagram software tests, including an 8-degree tilt case that
allows provisional alignment but sends no ODOMETRY with unverified mounting,
baseline or latency. A moving GPS-reference case checks continuing publication
on GPS, then verifies that both position and yaw freeze on source 2. Bad yaw,
horizontal position and horizontal velocity still reject; all-axis raw
orientation jumps still invalidate alignment.

Automatic-calibration UART tests cover startup, generation/session changes,
waiting while armed, on source 2, without GPS, moving, unhealthy or stale,
and no repeated fitting or publication with false verification flags. Existing
manual-calibration tests exercise `auto_calibration=false`. The publication
reason now identifies the first missing extrinsics, baseline or latency
verification instead of calling all such failures a telemetry gate.

These are software checks. Hardware calibration and flight behavior remain
unverified. Earlier stationary tilt drift is not repaired by selecting the
correct handover metrics. Proper camera/IMU calibration and physical frame,
baseline and timing validation are still required before GPS-denied flight.
