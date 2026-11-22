#!/usr/bin/env python3
"""Inspect the local, CRC-protected origin cache; never send GPS measurements."""
from pathlib import Path
import json
import struct
import sys
import zlib

path = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parents[1] / 'state/ekf_origin.bin'
data = path.read_bytes()
layout = struct.Struct('<IBBHQ18siiiQI')
if len(data) != layout.size or zlib.crc32(data[:-4]) != struct.unpack_from('<I', data, len(data)-4)[0]:
    raise SystemExit('Invalid/corrupt origin cache')
magic, version, system, reserved, uid, uid2, lat, lon, alt, saved, checksum = layout.unpack(data)
if magic != 0x314f4e56 or version != 1 or reserved or not system:
    raise SystemExit('Unsupported origin cache')
print(json.dumps(dict(file=str(path), autopilot_sysid=system,
    autopilot_uid=uid, autopilot_uid2=uid2.hex(), latitude=lat/1e7,
    longitude=lon/1e7, altitude_amsl_m=alt/1000,
    saved_unix_s=saved,
    purpose='Saved EKF origin; not a current GPS position or heading'), indent=2))
