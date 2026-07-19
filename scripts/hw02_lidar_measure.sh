#!/usr/bin/env bash
# HW-02: Measure live /scan. No motor commands.
set -eo pipefail

# ROS setup scripts reference optional unbound vars; keep -u off while sourcing.
set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
# shellcheck disable=SC1091
source /home/rpi4/rpi4_ws/install/setup.bash
set -u

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-30}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
if [[ -f /home/rpi4/rpi4_ws/src/simple_robot/config/fastdds_udp_only.xml ]]; then
  export FASTRTPS_DEFAULT_PROFILES_FILE=/home/rpi4/rpi4_ws/src/simple_robot/config/fastdds_udp_only.xml
fi
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp

echo "=== HW-02 YDLidar /scan measurement ==="
echo "host=$(hostname) date=$(date -Is) domain=$ROS_DOMAIN_ID"
echo

echo "--- nodes ---"
timeout 15 ros2 node list || true
echo

echo "--- /scan info ---"
timeout 15 ros2 topic info /scan -v || {
  echo "FAIL: /scan not visible"
  exit 1
}
echo

echo "--- /scan rate (8 seconds) ---"
timeout 8 ros2 topic hz /scan || true
echo

echo "--- one sample ---"
timeout 12 ros2 topic echo /scan --once >/tmp/hw02_scan.txt
python3 - <<'PY'
from pathlib import Path
import math
import re

text = Path('/tmp/hw02_scan.txt').read_text(encoding='utf-8', errors='replace')
print(text[:1800])
print('...')

def grab(pattern: str):
    m = re.search(pattern, text)
    return m.group(1) if m else None

frame = grab(r'frame_id:\s*"?([^"\n]+)"?')
amin = grab(r'angle_min:\s*([-\d.eE+]+)')
amax = grab(r'angle_max:\s*([-\d.eE+]+)')
rmin = grab(r'range_min:\s*([-\d.eE+]+)')
rmax = grab(r'range_max:\s*([-\d.eE+]+)')

count = 0
valid = 0
in_ranges = False
for line in text.splitlines():
    if line.strip().startswith('ranges:'):
        in_ranges = True
        continue
    if not in_ranges:
        continue
    if line.startswith('intensities:'):
        break
    if line and not line[0].isspace() and not line.strip().startswith('-'):
        break
    s = line.strip().lstrip('-').strip()
    if not s:
        continue
    try:
        v = float(s)
    except ValueError:
        continue
    count += 1
    if math.isfinite(v) and float(rmin or 0) <= v <= float(rmax or 1e9):
        valid += 1

print('--- summary ---')
print(f'frame_id={frame}')
print(f'angle_min_rad={amin}')
print(f'angle_max_rad={amax}')
print(f'range_min_m={rmin}')
print(f'range_max_m={rmax}')
print(f'beam_count={count}')
print(f'valid_in_range={valid}')

ok = (
    frame == 'laser_frame'
    and count > 0
    and rmin is not None
    and rmax is not None
    and float(rmin) < float(rmax)
)
print(f'PASS={ok}')
raise SystemExit(0 if ok else 1)
PY

echo
echo "--- params in use ---"
PID=$(pgrep -f ydlidar_ros2_driver_node | head -1 || true)
if [[ -n "${PID}" ]]; then
  tr '\0' '\n' < "/proc/${PID}/cmdline" | tr '\n' ' '
  echo
fi

echo
echo "=== HW-02 complete (no motors) ==="
