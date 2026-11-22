# Pi bench calibration correction

This follow-up changes only the proxy. VINS and the tracker keep their current
protocol. The original proxy incorrectly required operator verification flags
before it would collect a provisional alignment. The corrected proxy permits
explicitly requested calibration while disarmed on a healthy GPS reference;
all three verification flags still gate ODOMETRY publication. Unverified data
cannot be sent as ExternalNav. Unsupported firmware remains blocked.

The generic MAV backend, ODOMETRY handler, inactive-source alignment and offboard
timestamp mapper were compared between Copter-4.7.0 and Copter-4.7.2. The relevant
implementations match. Both exact versions are now accepted; other versions are
not implicitly accepted. This is a source-compatibility audit, not hardware validation.

`params_detail` now lists every missing/mismatched required parameter, and
`firmware_ok` distinguishes the reported version from an accepted version.

## Parameters shown in the user's screenshots

Source 1 and Source 2 match the intended profile. Source 3 is empty and must be a
complete GPS fallback for the high position of direct RC7 source selection:

```
EK3_SRC3_POSXY 3
EK3_SRC3_POSZ  1
EK3_SRC3_VELXY 3
EK3_SRC3_VELZ  3
EK3_SRC3_YAW   2
VISO_QUAL_MIN  50
```

Keep VISO_DELAY_MS=50 as configured on the aircraft. Match it in the active proxy
configuration using `expected_viso_delay_ms = 50`. Matching the settings does not
by itself verify the physical delay.

The reported GPS hacc=1.82..1.92 m fails the shipped 1.5 m gate. For a disarmed,
propeller-free bench calibration, `gps_max_hacc_m = 2.5` accommodates those reported
measurements. This is a bench configuration, not a verified flight acceptance limit.
GPS heading validity, EKF checks and calibration consistency checks still apply.

Keep the VINS process running and RC7 low. Restart the proxy with the corrected
binary and the actual configuration file used by the launcher. Request SIGUSR1
again after parameters and GPS pass. A successful provisional calibration gives
collecting=1 followed by aligned=1. With the verification flags false, ready/tx_hz
stay zero: inspect alignment_report and raw/transformed CSV on the bench before
acknowledging mounting, baseline reference and latency verification.

Validation: native proxy build; sanitizer unit suite including firmware whitelist
and all screenshot parameter mismatches; actual proxy/PTY/IPC test accepting 4.7.2,
collecting a provisional transform with all three flags false, and emitting zero
ODOMETRY messages while those flags remain false. No new Docker or SITL run.
