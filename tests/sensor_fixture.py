"""Deterministic stereo/IMU truth sent only to isolated Unix test sockets.

The camera extrinsics match the supplied forward OAK YAML. No GPS or UART is
opened. Rotation includes the stereo lever arm and matching IMU angular rate.
"""
import math
import socket
import time
import nav_protocol as wire


class SensorFixture:
    def __init__(self, paths, point_count=24):
        self.paths = paths
        self.point_count = point_count
        self.socket = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        self.start = time.monotonic()
        self.start_ns = time.monotonic_ns()
        self.next_imu = self.next_image = self.next_status = self.start
        self.sequence = dict(imu=0, features=0, tracking=0)
        self.motion_start = None
        self.frozen_angle = 0.0
        self.frozen_position = 0.0
        self.jitter_windows = []
        self.last_jitter = -10.0
        self.last_image = None
        self.previous = {}
        self.loss = False
        # Far scene: every corner is still tracked in the left image but has no stereo depth, so the
        # tracker sends it left-only (no right observation, depth 0).
        self.left_only = False
        self.generated_images = []

    @property
    def elapsed(self):
        return time.monotonic() - self.start

    def truth(self, t):
        if self.motion_start is None or t < self.motion_start:
            return self.frozen_angle, 0.0
        phase = .5 * (t - self.motion_start)
        return self.frozen_angle + .22 * math.sin(phase), .11 * math.cos(phase)

    def freeze(self):
        self.frozen_angle = self.truth(self.elapsed)[0]
        self.frozen_position = self.translation(self.elapsed)[0]
        self.motion_start = None

    def translation(self, t):
        if self.motion_start is None or t < self.motion_start:
            return self.frozen_position, 0.0
        phase = .5 * (t - self.motion_start)
        return self.frozen_position + .2 * (1 - math.cos(phase)), .05 * math.cos(phase)

    def send(self, kind, data):
        try:
            self.socket.sendto(data, self.paths[kind])
        except (FileNotFoundError, ConnectionRefusedError):
            pass  # startup ordering; never a substitute for output assertions

    def tick(self):
        now = time.monotonic()
        # Device sampling proceeds independently of host scheduling. A late
        # host loop delivers a batch; it must not fabricate missing IMU times.
        while now >= self.next_imu:
            t = self.next_imu - self.start
            self.next_imu += .005
            angle, rate = self.truth(t)
            position, acceleration = self.translation(t)
            capture = self.start_ns + int(t * 1e9) - 5_000_000
            sensor = 100_000_000_000 + int(t * 1e9)
            self.sequence['imu'] += 1
            self.send('imu', wire.imu(accel=(math.cos(angle)*acceleration,-math.sin(angle)*acceleration,9.805),
                gyro=(0, 0, rate), session=876,
                sequence=self.sequence['imu'], sensor_ns=sensor, capture_ns=capture, flags=6))
        while now >= self.next_image:
            t = self.next_image - self.start
            angle, rate = self.truth(t)
            position, acceleration = self.translation(t)
            capture = self.start_ns + int(t * 1e9) - 5_000_000
            sensor = 100_000_000_000 + int(t * 1e9)
            jitter = any(begin <= t < end for begin, end in self.jitter_windows)
            interval = .125 if jitter and t - self.last_jitter >= .7 else .05
            if interval > .05:
                self.last_jitter = t
            self.next_image += interval
            dt = t - self.last_image if self.last_image is not None else .05
            self.last_image = t
            points, current = [], {}
            c, s = math.cos(angle), math.sin(angle)
            for ident in range(self.point_count):
                u, v, z = (ident % 10 - 4.5) * .05, (ident // 10 - 2.5) * .05, 3 + ident % 3
                # R_WI^T * P_W, then R_IC^T * (P_I - t_IC).
                depth = c * (z - position) - s * u * z
                x = s * (z - position) + c * u * z
                left, right = ((x + .0375) / depth, v * z / depth), ((x - .0375) / depth, v * z / depth)
                before = self.previous.get(ident, (left, right))
                lv = tuple((left[k] - before[0][k]) / dt for k in (0, 1))
                rv = tuple((right[k] - before[1][k]) / dt for k in (0, 1))
                if self.left_only:
                    points.append((ident, (*left, 320 + 420 * left[0], 200 + 420 * left[1], *lv), (0.,) * 6, 0.))
                else:
                    points.append((ident, (*left, 320 + 420 * left[0], 200 + 420 * left[1], *lv),
                                   (*right, 320 + 420 * right[0], 200 + 420 * right[1], *rv), depth))
                current[ident] = (left, right)
            self.previous = current
            self.sequence['features'] += 1
            self.send('features', wire.features([] if self.loss else points,
                stats_kwargs=dict(image_hz=1 / dt), session=876,
                sequence=self.sequence['features'], sensor_ns=sensor, capture_ns=capture, flags=7))
            self.generated_images.append((t, dt, self.loss))
        if now >= self.next_status:
            self.next_status = now + .1
            self.sequence['tracking'] += 1
            self.send('tracking', wire.status(session=876, sequence=self.sequence['tracking'], flags=3))

    def close(self):
        self.socket.close()
