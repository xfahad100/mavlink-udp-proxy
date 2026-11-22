# ExternalNav outage after GPS takeoff and Source 2 selection

This review distinguishes the supplied flight-analysis summary from findings
reproduced against the latest indoor-startup source. The original
`2026-11-15 14-12-51.bin` and the Pi's corresponding runtime logs were not
available in this workspace. The flight's first publication blocker therefore
remains unconfirmed. This update is not a verified cure for that flight failure.

## What the reported timing implies

The summary reports VISP/VISV only at 91.478–97.213 s and 605.952–608.802 s.
The first Source 2 selection is at 130.984 s, 33.771 s after the first data
window ended. If those records are complete, Source 2 was selected with no
fresh visual-odometry input already present. The roughly seven-second delay
until position/velocity timeouts is consistent with the EKF losing its previous
GPS aiding. It does not demonstrate seven seconds of successful VINS fusion.

ArduPilot 4.7.2's ODOMETRY handler passes both position and transformed
body-frame velocity to the MAV visual-odometry backend. That backend logs
VISP/VISV even when quality causes it to ignore a measurement. A complete gap
in both messages supports an input/backend-handling gap rather than quality
rejection inside that backend. A DataFlash logging loss must also be excluded
when checking the original file. Pi-side gates can still reject measurements
before sending anything, including on low health/quality.

The reported switch to AltHold is the EKF failsafe response. Changing yaw
offsets, weakening EKF checks, or disabling the failsafe does not restore
missing ExternalNav position/velocity aiding.

## Code findings and scope of this update

The existing source has no publication condition requiring disarmed operation
after alignment, nor a rule requiring GPS to stay healthy while Source 2 is
selected. RC7 middle freezes the established GPS-frame transform. New
alignment remains ground-only; this is separate from using an existing frame.

There are legitimate ways for output to stop after takeoff:

- VINS loses healthy/valid status, sufficient quality, freshness or clock mapping.
- A VINS session/generation/reset changes, an unreported pose discontinuity
  occurs, or a speed bound is exceeded. Alignment is then revoked and cannot
  be recreated in flight.
- Autopilot clock reset or geographic-origin latitude/longitude change revokes
  alignment. Normal origin-altitude corrections do not.
- Heartbeat, RC telemetry, TIMESYNC, verified parameters or UART transmission
  becomes unavailable. Verification/quality conditions remain in force.

The code alone does not identify which occurred in this flight. In particular,
the healthy stationary VISP windows before takeoff and after disarming do not
prove a healthy stream while flying.

A confirmed defect is reset-counter accounting. The previous code increments
the MAVLink counter on every bridge invalidation and calibration request. A
standalone reproduction starting at 5 and calling invalidation 157 times gives
162, without any newly published coordinate frame. This demonstrates that the
observed counter difference cannot be interpreted as 157 actual VINS resets.
The counter is eight bits and also wraps.

The counter now advances once when a new transform is accepted. Ordinary
measurements, failed requests, repeated invalid inputs and restarts that never
initialize a new frame leave it unchanged. The new value is persisted before
publishing the new frame. Actual VINS generation/reset fields are recorded
separately. The first alignment-loss cause remains available after later
packets produce generic initialization-wait messages.

The publication checks have the same meaning, with explicit individual
failure reasons. No health gate, EKF parameter or flight-source behavior was
relaxed. Failed measurements are not replayed, replaced with frozen/zero
poses, or marked healthy merely to avoid a timeout.

RC7 option 90 is handled directly by ArduPilot. The proxy observes this switch;
`ready=0` does not veto a pilot's Source 2 selection. No automatic source
override or in-flight recovery is introduced by this update.

## Persistent evidence for a ground reproduction

The proxy now records one status snapshot per second in `state/proxy-events.jsonl`
beside its executable, or beside an explicitly configured origin-cache file.
Override with `diagnostics_log` if needed. This survives a normal reboot when
the executable/state directory is on persistent Pi storage. The active file
rotates at 8 MiB, retaining one previous file `.1`. Logging adds no fsync to the
flight loop. A power loss can lose recently buffered filesystem writes.
Logging errors are counted and do not stop navigation.

The record includes process starts/exits, approximate FC uptime, RX/TX rates,
RC and armed state, input state/flags/faults/quality, VINS session/generation/
reset, output reset counter, first stream-rejection cause, last alignment-loss
cause, parameter mismatches and rejection-stage counters. Caught UART errors
are logged as process exits. SIGKILL/power loss cannot produce a graceful exit.

Analyze files offline; this tool opens no UART, IPC or network connection:

```sh
python3 tools/analyze_proxy_log.py /path/to/state/proxy-events.jsonl
# If rotation has occurred, supply the oldest file first:
python3 tools/analyze_proxy_log.py /path/to/state/proxy-events.jsonl.1 /path/to/state/proxy-events.jsonl
```

`rx_hz` counts received datagrams, including invalid/status packets. It does
not prove usable poses. `tx_hz` counts messages queued by the proxy; it is not
an acknowledgement from Pixhawk. Confirm reception/fusion separately in
DataFlash. No tool here fabricates a continuous stream through a real failure.

For the flight already flown, preserve `/tmp/vnav-proxy.csv` and the launcher's
service/process logs when accessible, before restarting or rebooting. The new
evidence cannot reconstruct previously unrecorded causes retroactively.

## Software regression checks

- Ten minutes of virtual-time, 20 Hz moving/turning VINS input after arming and
  selecting Source 2, with no GPS/EKF reference: continuous accepted output and
  a constant transform/reset counter.
- Real compiled proxy over PTY/Unix datagrams: armed Source 2 without GPS,
  attitude or local-position telemetry, continuing beyond the reported
  seven-second timeout; an injected VINS reset then stops output and preserves
  the cause. Disarmed reinitialization creates exactly one new output frame.
- Process restart while armed cannot create a new frame or inflate its counter.
- Existing outdoor/manual/automatic and cached-origin indoor tests remain.

These are software checks, not a hardware-flight validation. The missing-input
cause, sensor calibration and response to real flight vibration remain open.
