# GPS handover and indoor startup

This proxy supports both requested startup paths without changing the VNAV v2
wire protocol, VINS configuration, tracker or ArduPilot firmware.

| `startup_mode` | Startup behavior |
|---|---|
| `auto` (default) | On a GPS source, align against valid moving-baseline GPS/EKF data. With RC7 middle, no recent 3D fix from either GPS for 5 seconds, and a confirmed origin, initialize a local VINS frame. |
| `gps` | Use the outdoor GPS-aligned path only. |
| `indoor` | Deliberately initialize a local frame with RC7 middle, even if weak indoor reception intermittently reports a 3D fix. |

Initialization is allowed only while fresh telemetry reports disarmed operation
and VINS is healthy and stationary. Existing health, quality, timestamp,
session/reset, raw-continuity and readiness checks remain active.

## Outdoor GPS takeoff and handover

1. Start disarmed with RC7 low (GPS source 1), valid GPS heading and acceptable
   position/velocity accuracy. A 3D position fix alone does not establish heading.
2. Automatic calibration aligns VINS yaw and position to the independent GPS/EKF
   reference. Require `frame=gps aligned=1 ready=1` and fresh ODOMETRY output.
3. Take off on GPS. Healthy GPS-source operation slowly maintains alignment.
4. RC7 middle selects source 2. The established transform freezes and VINS can
   continue when GPS disappears. The proxy does not select sources automatically.

## Save the origin once, then start indoors

The proxy requests `GPS_GLOBAL_ORIGIN` and, while disarmed, saves the last valid origin confirmed
by the flight controller. This is the EKF geographic reference, not a stream of
vehicle GPS positions. It is recorded automatically, even before yaw alignment
has completed, when the controller identity and origin are available.

The default persistent file is `state/ekf_origin.bin` beside the executable. Its
path does not depend on the launcher's working directory. Override it with an
absolute `origin_cache_file` path if the executable directory is read-only.
The cache is CRC checked, written atomically, synced, private to its owner, and
bound to the autopilot system ID and hardware identity (`AUTOPILOT_VERSION.uid2`,
or UID when available). It is not included in source update ZIPs.

1. Run the updated proxy once where the controller can establish a real EKF
   origin, normally outside with GPS. No takeoff is needed. Wait for
   `origin=1 cached_origin=1`. An origin set in Mission Planner can also be used.
2. Leave `startup_mode=auto` for the requested no-3D-fix/no-GPS condition. Start
   indoors disarmed with RC7 middle and the radio receiver working. If weak GPS
   continues to report a 3D fix, choose `startup_mode=indoor` explicitly instead.
3. If the controller has no origin, the proxy sends the cached origin and waits
   for `GPS_GLOBAL_ORIGIN` confirmation. Sending a request alone is not success.
   Existing controller origins are preferred; they are not overwritten.
4. Stable VINS measurements establish the initial body position as local
   `(0,0,0)` and the launch heading as local yaw zero. An optional
   `indoor_initial_yaw_deg` changes that initial local heading. This bootstrap
   does not depend on AHRS yaw or local-position messages already produced by
   ExternalNav, avoiding a circular startup dependency.
5. Require `frame=indoor origin=1 aligned=1 ready=1` and fresh output before
   treating the ExternalNav estimate as available. `SIGUSR1` is optional.

`gps_ok=0` and a "No GPS" receiver status remain normal indoors. The relevant
checks are the ExternalNav/EKF state and the indoor-frame readiness/output.

Inspect the saved reference without changing it:

```sh
python3 tools/show_origin_cache.py /path/to/state/ekf_origin.bin
```

Read it as the account running the proxy, or use sudo if that service owns it.

On first-ever indoor startup with no saved/current origin, the proxy waits. It
does not invent coordinates, send fake GPS fixes, or mark an unconfirmed origin
as valid. A damaged cache, another controller's cache or an unavailable hardware
identity cannot be used for automatic restoration. The origin can still be set
through Mission Planner and confirmed by the controller.

Reuse a cached origin at the same site. After moving to a different site, obtain
a new real origin there. The timestamp is informational; the proxy cannot infer
the current location without positioning data and does not pretend to validate
the current site or geographic position from an old cache.

## Frame lifetime and verification

GPS appearing later does not rotate or translate an indoor frame. Indoor mode
stays latched for the initialized session and source 2 remains pilot selected.
Keep RC7 middle during an indoor-started flight. A handover from this arbitrary
local frame to GPS in flight is not implemented; land and initialize a GPS
frame first. Indoor local coordinates are not a surveyed geographic map and
must not be used as proof that global missions or GPS navigation are valid.

A VINS reset in flight revokes alignment and stops valid output. Automatic
reinitialization waits for reported disarmed, stationary operation. It never
silently sets a new zero position or heading in flight. Native estimator/RC
failsafes still need appropriate indoor configuration and hardware testing.
Normal ArduPilot corrections to the origin altitude do not reset the horizontal
frame. A change of origin latitude/longitude revokes alignment.

Both modes require verified mounting/extrinsics and latency. GPS-baseline
verification is required for the GPS-aligned path, not for indoor mode, which
does not use GPS heading. None of these verification flags is auto-certified by
the local initialization fit. The previously observed tilt drift still needs
physical sensor/calibration investigation.

## Software validation

The native proxy and ASan/UBSan unit checks cover local-frame initialization,
body velocity/lever arm, GPS return without rebasing, reset suppression while
armed, both-GPS fix detection, cache corruption/truncation, atomic replacement,
identity binding and origin-confirmation requirements. UART/datagram tests
cover recording an origin, process restart with no GPS or pre-existing AHRS/
local-position data, delayed origin confirmation, indoor initialization, GPS
return, ground-only reset recovery, missing origin, and deliberate indoor mode
with a poor 3D fix. Existing outdoor/manual/automatic handover tests remain.

These are software checks. No GPS-denied flight or hardware calibration is
claimed as validated by this update.

For an outage after GPS takeoff and Source 2 selection, see
[FLIGHT_CONTINUITY_REVIEW.md](FLIGHT_CONTINUITY_REVIEW.md). Alignment readiness
does not guarantee a future stream remains available. The proxy records
bounded persistent publication/failure evidence in `state/proxy-events.jsonl`.
