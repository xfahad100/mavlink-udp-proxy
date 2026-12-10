An utility acting as a bridge between Ardupilot and a modified version of VINS-Fusion

Build
```
    git submodule update --init --recursive
    ./build_it
```

Run
```
    ./mavlink_udp /dev/ttyUSB0 config/navigation.conf
```

## Status of this branch (`apm_wiki_vnav`, 11 Dec 2026)

Used with the matching branches of [oak_d_vins_cpp](https://github.com/xfahad100/oak_d_vins_cpp/tree/apm_wiki_vnav) and [VINS-Fusion](https://github.com/xfahad100/VINS-Fusion/tree/apm_wiki_vnav). Hardware used: Raspberry Pi 4 on a USB serial adapter to a Pixhawk 6C with ArduCopter 4.7.2. EKF source set 2 takes horizontal position, velocity and yaw from ExternalNav and height from the barometer; RC7 (option 90) selects it.

Tests: `sh tests/run.sh` (unit tests) and `python3 -m pytest tests/test_proxy_integration.py` (the real program against a simulated autopilot; needs pymavlink).

More detail: `NAVIGATION_CHANGES.md`, `INDOOR_STARTUP.md`, `SOURCE2_PROFILE_FIX.md`, `CALIBRATION_FIX.md`, `FLIGHT_CONTINUITY_REVIEW.md`.

### What was improved

| Area | Change | Setting |
|---|---|---|
| Output | One ODOMETRY message with body-frame velocity; the fixed global origin, the old quaternion sign handling and an altitude index bug are gone | |
| Input | Poses from VINS are checked for capture time, health, session and reset generation; old or unhealthy data is not sent | `max_measurement_age_s` |
| Alignment | The VINS frame is aligned to the autopilot's: outdoors against GPS/EKF data, indoors on a cached EKF origin with RC7 in the middle | `startup_mode`, `auto_calibration` |
| Link health | Keep-alive ODOMETRY (quality -1, not used by the EKF) while no real pose can be sent, so ArduPilot does not report "VisOdom: not healthy" for a short gap | |
| Serial writer | Frames are never torn, stale frames are dropped instead of sent late, the backlog is bounded | |
| **Serial dropout** | **A lost serial port is reopened by the running proxy** (every 50 ms, also under the adapter's `/dev/serial/by-id` name). Alignment is kept. Before, the proxy exited and the whole stack restarted in the air | |
| Launcher | `tools/start-vins-stack.py` restarts only the proxy when only the proxy exits | |
| Pilot | STATUSTEXT such as "VINS ready" and "VINS not ready: <reason>" when readiness changes | |
| Files | A failure to write a run-time file (log, CSV, origin cache, reset counter) no longer stops the bridge | |
| Logs | One log file per run with a status line each second; per-frame CSV | `log_*` |

### Current limitations

- **A VINS reset in flight ends position for that flight.** After a reset the proxy needs a new alignment, and it aligns only when the vehicle is disarmed and standing still (about 15-25 s). The EKF gives up about 8 s after the last position. This is the largest weakness of the system.
- **A serial dropout longer than about 5 s still ends in an EKF failsafe.** In simulation the EKF rode through 5 s without position and failed at 8 s. The reopen was tested with the real program against a simulated autopilot (0.4 s and 3 s dropouts while armed); pulling a real USB adapter on the Pi has not been tested yet.
- **A restarted proxy has lost its alignment.** The launcher brings the proxy back within about a second, but while armed it cannot align again. If the tracker or VINS exits, the launcher still stops everything and the service restarts it about 12 s later.
- **Recovery after any unhealthy frame takes about 4.5-5 s** (VINS `recovery_s` 2 s plus the proxy's readiness wait), which is close to what the EKF tolerates.
- **Height does not come from VINS** in the parameter profile used (barometer, `EK3_SRC2_POSZ = 1`).
- **Hardware link.** The USB serial adapter dropped out in flight on 8 Dec 2026 (cause not found: plug, cable or power) and failed in a hard landing on 5 Dec 2026. A direct UART to the Pi's serial pins would remove the adapter.
- `tools/start-vins-stack.py` has the paths of one installation (`/home/my`, `/dev/ttyUSB0`) and does not start without `/dev/ttyUSB0`.
- Only ArduCopter 4.7.0 and 4.7.2 are accepted; any other firmware version is refused.

Tested so far: bench tests by hand and one outdoor flight of 32 s (8 Dec 2026; 7 s of hover with position hold, ended by a serial-link dropout, not by the estimator). That is not flight qualification.
