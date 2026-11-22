#!/bin/bash
set -euo pipefail
if [[ $# -lt 1 || $# -gt 3 ]]; then
    echo 'Usage: bash APPLY.sh /path/to/mavlink-udp-proxy [active-navigation.conf] [auto|gps|indoor]' >&2
    exit 2
fi
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
payload="$here/payload"
if [[ ! -d "$payload" ]]; then payload="$(cd -- "$here/.." && pwd)"; fi
repo="$(cd -- "$1" && pwd)"
config="${2:-$repo/config/navigation.conf}"
mode="${3:-auto}"
case "$mode" in auto|gps|indoor) ;; *) echo 'Mode must be auto, gps or indoor' >&2; exit 2;; esac
python3 - "$repo" "$config" <<'PY'
from pathlib import Path
import sys
root, config = Path(sys.argv[1]), Path(sys.argv[2])
if 'wire_version = 2' not in (root/'include/navbridge/wire.hpp').read_text():
    raise SystemExit('Requires the existing VNAV v2 installation in all three repositories')
if not config.is_file():
    raise SystemExit('Specify the active proxy configuration file')
PY
backup="$(mktemp -d "$repo/proxy-indoor-backup-XXXXXX")"
files=(my_mavlink_udp.cpp include/navbridge/navigation.hpp include/navbridge/telemetry.hpp
       include/navbridge/origin.hpp include/navbridge/startup.hpp include/navbridge/publication.hpp
       include/navbridge/diagnostics.hpp tools/show_origin_cache.py tools/analyze_proxy_log.py
       INDOOR_STARTUP.md FLIGHT_CONTINUITY_REVIEW.md tests/test_navigation.cpp tests/test_indoor.cpp
       tests/test_continuity.cpp tests/test_proxy_integration.py tests/nav_protocol.py tests/run.sh)
for relative in "${files[@]}"; do
    mkdir -p -- "$repo/$(dirname -- "$relative")"
    if [[ -f "$repo/$relative" ]]; then
        mkdir -p -- "$backup/$(dirname -- "$relative")"
        cp -p -- "$repo/$relative" "$backup/$relative"
    fi
    if ! cmp -s -- "$payload/$relative" "$repo/$relative"; then
        cp -- "$payload/$relative" "$repo/$relative"
    fi
    chmod 0644 -- "$repo/$relative"
done
cp -p -- "$config" "$backup/navigation.conf.before"
if [[ -f "$repo/mavlink_udp" ]]; then cp -p -- "$repo/mavlink_udp" "$backup/mavlink_udp.before"; fi
if [[ -f "$repo/.gitignore" ]]; then cp -p -- "$repo/.gitignore" "$backup/gitignore.before"; fi
python3 - "$config" "$backup/navigation.conf.updated" "$mode" <<'PY'
from pathlib import Path
import sys
source, target, mode = Path(sys.argv[1]), Path(sys.argv[2]), sys.argv[3]
updates = {'startup_mode': mode, 'auto_calibration': 'true'}
seen = set()
lines = []
for line in source.read_text().splitlines():
    content = line.split('#',1)[0].strip()
    key = content.split('=',1)[0].strip() if '=' in content else ''
    if key in updates:
        if key in seen: raise SystemExit('Duplicate configuration key: '+key)
        seen.add(key)
        line = key+' = '+updates[key]
    lines.append(line)
lines += [key+' = '+value for key,value in updates.items() if key not in seen]
target.write_text('\n'.join(lines)+'\n')
PY
next_binary="$repo/mavlink_udp.next"
trap 'rm -f -- "$next_binary"' EXIT
"${CXX:-g++}" -std=c++14 -O2 -Wall -Wextra -Wno-address-of-packed-member \
    -I"$repo/include" -I"$repo" "$repo/my_mavlink_udp.cpp" -o "$next_binary" -lm
"$next_binary" --check-config "$backup/navigation.conf.updated"
mv -f -- "$next_binary" "$repo/mavlink_udp"
python3 - "$backup/navigation.conf.updated" "$config" <<'PY'
from pathlib import Path
import os, stat, sys, tempfile
source, target = Path(sys.argv[1]), Path(sys.argv[2]).resolve()
info = target.stat()
fd, temporary = tempfile.mkstemp(prefix='.nav-config-',dir=str(target.parent))
try:
    with os.fdopen(fd,'wb') as f:
        f.write(source.read_bytes()); f.flush(); os.fsync(f.fileno())
    os.chmod(temporary,stat.S_IMODE(info.st_mode))
    if os.geteuid() == 0: os.chown(temporary,info.st_uid,info.st_gid)
    os.replace(temporary,target)
finally:
    if os.path.exists(temporary): os.unlink(temporary)
PY
python3 - "$repo/.gitignore" <<'PY'
from pathlib import Path
import sys
p = Path(sys.argv[1])
text = p.read_text() if p.exists() else ''
for entry in ['state/','proxy-indoor-backup-*/']:
    if entry not in text.splitlines(): text = text.rstrip('\n')+'\n'+entry+'\n'
p.write_text(text)
PY
printf 'Installed proxy update. Configuration: %s\nBackup: %s\n' "$config" "$backup"
echo 'Restart the existing launcher while disarmed. Do not start a second UART reader.'
echo 'GPS origin cache: state/ekf_origin.bin beside the executable, unless overridden in your configuration.'
