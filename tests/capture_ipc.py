"""Lossless Unix datagram tee for raw VNAV evidence; does not alter timestamps.

Configure the producer to --listen and consumer at --forward before starting.
Records <host_receive_ns:u64, length:u32, packet bytes>. Ctrl-C closes cleanly.
"""
import argparse
import os
import socket
import struct
import time

p=argparse.ArgumentParser();p.add_argument('--listen',required=True);p.add_argument('--forward',required=True);p.add_argument('--output',required=True);a=p.parse_args()
s=socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM)
if os.path.exists(a.listen):raise SystemExit('listen path exists; stop its owner first')
s.bind(a.listen);s.settimeout(.5)
try:
    with open(a.output,'xb') as f:
        while True:
            try:data=s.recv(16385)
            except socket.timeout:continue
            f.write(struct.pack('<QI',time.monotonic_ns(),len(data))+data);f.flush()
            s.sendto(data,a.forward)
except KeyboardInterrupt:pass
finally:s.close();os.unlink(a.listen)
