#!/usr/bin/env python3
"""
Start the MAVLink proxy, OAK-D feature tracker, and VINS-Fusion estimator.

Run:
    python3 start_vins_stack.py

All applications are launched with /home/my as their working directory.
Their stdout/stderr are saved under /home/my/logs/.
Press Ctrl+C to stop all three applications.

Changed 9 Dec 2026: if only the MAVLink proxy exits, only the proxy is started
again; the feature tracker and VINS keep running. (On the flight of 8 Dec the
proxy lost its serial port and exited, this script then stopped the tracker and
VINS as well, and everything came back 12 s later in the air, where VINS cannot
start.) If the tracker or VINS exits, the whole stack is stopped as before.
"""

from pathlib import Path
import os
import subprocess
import sys
import time


BASE_DIR = Path("/home/my")
LOG_DIR = BASE_DIR / "logs"
START_DELAY_SECONDS = 1.0
# The proxy alone is restarted when it exits; the others are left running.
RESTART_ALONE = {"mavlink_udp"}
RESTART_DELAY_SECONDS = 1.0

APPLICATIONS = [
    {
        "name": "mavlink_udp",
        "command": [
            "./mavlink-udp-proxy/mavlink_udp",
            "/dev/ttyUSB0",
            "./mavlink-udp-proxy/config/navigation.conf",
        ],
    },
    {
        "name": "feature_tracker",
        "command": [
            "./oak_d_vins_cpp/feature_tracker",
            "./oak_d_vins_cpp/config/tracker.conf",
        ],
    },
    {
        "name": "vins_fusion",
        "command": [
            "./VINS-Fusion/vins_estimator/vins_fusion",
            "./VINS-Fusion/vins_estimator/oak_d.yaml",
            "./VINS-Fusion/vins_estimator/config/navigation.conf",
        ],
    },
]


def validate_setup():
    """Check the working directory, executables, config files, and serial port."""
    if not BASE_DIR.is_dir():
        raise FileNotFoundError(f"Working directory does not exist: {BASE_DIR}")

    for app in APPLICATIONS:
        executable = BASE_DIR / app["command"][0]
        if not executable.is_file():
            raise FileNotFoundError(
                f'{app["name"]} executable not found: {executable}'
            )
        if not os.access(executable, os.X_OK):
            raise PermissionError(
                f'{app["name"]} is not executable: {executable}\n'
                f'Run: chmod +x "{executable}"'
            )

        # Check each relative argument that looks like a configuration file.
        for argument in app["command"][1:]:
            if argument.startswith("./") and (
                argument.endswith(".conf") or argument.endswith(".yaml")
            ):
                config_path = BASE_DIR / argument
                if not config_path.is_file():
                    raise FileNotFoundError(
                        f'Configuration file for {app["name"]} not found: '
                        f"{config_path}"
                    )

    serial_device = Path("/dev/ttyUSB0")
    if not serial_device.exists():
        raise FileNotFoundError(f"Serial device not found: {serial_device}")

    if not os.access(serial_device, os.R_OK | os.W_OK):
        print(
            "WARNING: The current user may not have read/write permission "
            "for /dev/ttyUSB0.\n"
            "On Ubuntu/Raspberry Pi OS, check the user's dialout group.",
            file=sys.stderr,
        )


def stop_processes(processes):
    """Stop launched applications in reverse startup order."""
    running = [item for item in processes if item["process"].poll() is None]

    # Send terminate to all running applications first.
    for item in reversed(running):
        process = item["process"]
        print(f'Stopping {item["name"]} (PID {process.pid})...')
        process.terminate()

    # Give them time to shut down cleanly; kill any that remain.
    for item in reversed(running):
        process = item["process"]
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            print(f'{item["name"]} did not stop; killing it...')
            process.kill()
            process.wait()


def launch(app, log_handle):
    """Start one application with its output appended to its log."""
    return subprocess.Popen(
        app["command"],
        cwd=str(BASE_DIR),
        stdin=subprocess.DEVNULL,
        stdout=log_handle,
        stderr=subprocess.STDOUT,
        start_new_session=True,
    )


def main():
    processes = []
    log_handles = []
    exit_code = 0

    try:
        validate_setup()
        LOG_DIR.mkdir(parents=True, exist_ok=True)

        print(f"Working directory: {BASE_DIR}")
        print(f"Log directory:     {LOG_DIR}")
        print("Starting applications in the requested order...\n")

        for app in APPLICATIONS:
            log_path = LOG_DIR / f'{app["name"]}.log'
            log_handle = log_path.open("a", buffering=1)
            log_handles.append(log_handle)

            print(f'Starting {app["name"]}...')
            print(f'  Command: {" ".join(app["command"])}')
            print(f"  Log:     {log_path}")

            process = launch(app, log_handle)

            processes.append(
                {
                    "name": app["name"],
                    "process": process,
                    "app": app,
                    "log": log_handle,
                    "restarts": 0,
                }
            )

            time.sleep(START_DELAY_SECONDS)

            return_code = process.poll()
            if return_code is not None:
                raise RuntimeError(
                    f'{app["name"]} exited during startup '
                    f"with code {return_code}. Check {log_path}"
                )

            print(f"  Started successfully (PID {process.pid}).\n")

        print("All three applications are running.")
        print("Press Ctrl+C to stop them.\n")

        # Monitor all three processes. If the proxy exits, start the proxy again
        # and leave the others alone. If the tracker or VINS exits, stop the stack.
        while True:
            for item in processes:
                return_code = item["process"].poll()
                if return_code is not None and item["name"] in RESTART_ALONE:
                    item["restarts"] += 1
                    print(
                        f'ERROR: {item["name"]} exited with code {return_code}. '
                        f'Starting it again (restart {item["restarts"]}); '
                        "the other applications keep running.",
                        file=sys.stderr,
                        flush=True,
                    )
                    time.sleep(RESTART_DELAY_SECONDS)
                    item["process"] = launch(item["app"], item["log"])
                    continue
                if return_code is not None:
                    print(
                        f'ERROR: {item["name"]} exited with code '
                        f"{return_code}. Stopping the remaining applications.",
                        file=sys.stderr,
                    )
                    exit_code = 1
                    return exit_code
            time.sleep(1)

    except KeyboardInterrupt:
        print("\nCtrl+C received. Shutting down the applications...")
    except Exception as error:
        print(f"\nERROR: {error}", file=sys.stderr)
        exit_code = 1
    finally:
        stop_processes(processes)
        for handle in log_handles:
            handle.close()
        print("Shutdown complete.")

    return exit_code


if __name__ == "__main__":
    sys.exit(main())
