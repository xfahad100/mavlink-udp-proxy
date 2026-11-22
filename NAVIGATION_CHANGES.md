# GPS/VINS transition changes

Use with the matching protocol-v2 VINS and OAK tracker changes. `config/navigation.conf`
contains mounting, alignment and health limits. Build natively with `./build_it`.
Run `./mavlink_udp /dev/ttyAMA0 /absolute/path/navigation.conf`.

The default `startup_mode=auto` supports the outdoor GPS-aligned takeoff/handover
and no-GPS indoor startup with RC7 middle. A controller-confirmed EKF origin is
cached persistently on the Pi for later indoor starts. See `INDOOR_STARTUP.md`
for the two initialization paths, cache location, frame lifetime and limits.

The proxy now validates capture timestamps, health/session/reset metadata, aligns
yaw and local position on a stationary GPS bench calibration,
and sends one ODOMETRY message with the correct body-FRD velocity. It removes the
fixed global origin, legacy quaternion sign manipulation and altitude array-index bug.
It detects expired inputs, frame changes and UART failures.

`auto_calibration=true` is the default: a missing alignment starts calibration
when fresh telemetry reports disarmed GPS operation and healthy stationary
VINS/reference data. Estimator resets can therefore recover automatically after
returning to those conditions. `SIGUSR1` remains a manual override. No automatic
calibration runs while the vehicle is reported armed or on ExternalNav. The
publication verification flags remain manual and are never set by this fit.
GPS-baseline verification applies to the GPS-aligned path; mounting and latency
verification apply to both paths.

Mounting, GPS baseline reference and latency verification default to false. Read
the supplied top-level README_RPI4.md and OPERATIONS.md before enabling output.
RC7 remains direct source option 90; readiness is not an RC interlock. Source 3
must be the documented complete GPS fallback. Automatic selection is disabled.
Propeller-free hardware validation is still required. Tests are optional development
tools and are not invoked during normal operation.
