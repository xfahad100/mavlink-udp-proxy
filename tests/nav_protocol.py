"""Independent Python VNAV v2 encoder/decoder for integration and replay.

Wire integers are LE; doubles IEEE754. It intentionally uses struct rather than
the C++ implementation. Never use these synthetic inputs on an aircraft.
"""
import math
import struct
import time
import zlib

HEADER = struct.Struct('<4sHHIIQQQQQII')
STATS = struct.Struct('<4I5d')

def stats(tracked=60, stereo=60, survival=1., image_hz=20., imu_hz=200., latency=.01):
    return STATS.pack(tracked, stereo, tracked, 0, survival, latency, image_hz, imu_hz, .005)

def envelope(kind, payload, *, session, sequence, generation=0, resets=0,
             sensor_ns=None, capture_ns=None, flags=15):
    now = time.monotonic_ns()
    capture_ns = now - 10_000_000 if capture_ns is None else capture_ns
    sensor_ns = capture_ns if sensor_ns is None else sensor_ns
    body = HEADER.pack(b'VNAV', 2, kind, len(payload), generation, session,
                       sequence, sensor_ns, capture_ns, now, flags, resets) + payload
    return body + struct.pack('<I', zlib.crc32(body))

def pose(*, q=(1,0,0,0), p=(0,0,0), v=(0,0,0), omega=(0,0,0),
         state=3, quality=90, **header):
    payload = struct.pack('<BbHI', state, quality, 0, 0)
    payload += struct.pack('<13d', *q, *p, *v, *omega)
    payload += struct.pack('<27d', *([math.nan]*27)) + stats()
    return envelope(1, payload, **header)

def imu(accel=(0,0,9.805), gyro=(0,0,0), **header):
    sensor = header.get('sensor_ns', time.monotonic_ns())
    header['sensor_ns'] = sensor
    return envelope(2, struct.pack('<6dQQ', *accel, *gyro, sensor, sensor), **header)

def features(points, stats_kwargs=None, **header):
    # A point with depth 0 is a left-only corner (no right observation, right must be all zero).
    # stats.stereo counts only the points that carry a right observation.
    with_right = sum(1 for point in points if point[3] > 0)
    payload = stats(tracked=len(points), stereo=with_right, **(stats_kwargs or {})) + struct.pack('<I', len(points))
    for ident, left, right, depth in points:
        payload += struct.pack('<I13d', ident, *left, *right, depth)
    return envelope(3, payload, **header)

def status(**header):
    now = time.monotonic_ns()
    header.setdefault('capture_ns', now)
    header.setdefault('sensor_ns', 0)
    header.setdefault('flags', 3)
    return envelope(4, stats(), **header)

def decode_pose(data):
    fields = HEADER.unpack_from(data)
    assert fields[:3] == (b'VNAV', 2, 1)
    assert len(data) == HEADER.size + fields[3] + 4
    assert zlib.crc32(data[:-4]) == struct.unpack_from('<I', data, len(data)-4)[0]
    state, quality, _, faults = struct.unpack_from('<BbHI', data, HEADER.size)
    values = struct.unpack_from('<13d', data, HEADER.size+8)
    return dict(generation=fields[4], session=fields[5], sequence=fields[6],
                sensor_ns=fields[7], capture_ns=fields[8], sent_ns=fields[9],
                flags=fields[10], resets=fields[11], state=state, quality=quality,
                faults=faults, q=values[:4], p=values[4:7], v=values[7:10])
