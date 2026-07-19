# AGV boot stack — single source of truth

## Canonical boot path (Pi)

On power-up these services must be **enabled**:

| Service | Role | Port / topics |
|---------|------|----------------|
| `pi-sensor-dashboard` | ODrive HTTP API (motors, encoders, battery, compass) | `:8081` |
| `agv-camera` | USB camera MJPEG | `:8080` |
| `agv-lidar` | YDLidar → `/scan` | `/scan` |
| `agv-mapping-stack` | ROS base + description + SLAM + web UI | `:8090` |

Optional: `agv-wifi-fallback`, `agv-lidar-watchdog`.

**Do not enable** (legacy — removed/masked):
- `agv-odom` — old simple_robot odometry (conflicts with `agv_odrive_base`)
- `agv-slam` — old simple_robot SLAM (conflicts with mapping-stack)
- `agv-odrive-bridge` — superseded by mapping-stack

## Launch file hierarchy (not duplicates)

```
agv_autostart.launch.py          ← used by agv-mapping-stack.service ONLY
├── agv_bringup.launch.py
│   ├── agv_base.launch.py       ← odrive_base_node (/odom, /tf, /cmd_vel)
│   └── agv_description          ← robot_state_publisher (/tf_static, /robot_description)
└── agv_mapping.launch.py        ← slam_toolbox (/map) + mapping_web_server (:8090)

agv_navigation.launch.py         ← ON DEMAND from web UI (stops SLAM first)
```

Manual/debug only: `agv_base`, `agv_bringup`, `agv_mapping` alone.

## Required topics after boot (mapping mode)

| Topic | Publisher |
|-------|-----------|
| `/odom` | `agv_odrive_base` |
| `/tf` | `agv_odrive_base` (odom→base_footprint) |
| `/tf_static` | `robot_state_publisher` |
| `/scan` | `ydlidar_ros2_driver_node` |
| `/map` | `slam_toolbox` |
| `/cmd_vel` | web UI / Nav2 → subscribed by `agv_odrive_base` |
| `/robot_description` | `robot_state_publisher` |

Web: **http://\<pi-ip\>:8090/** (Drive / Waypoints / Navigate).

## Navigation mode (not at boot)

Navigate tab → `POST /api/nav/start` launches `agv_navigation.launch.py`.
That stops SLAM (both own `map→odom`) and starts AMCL + Nav2 + collision_monitor.
Command flow: `cmd_vel_nav` → collision_monitor → `/cmd_vel`.

Stopping navigation does **not** restart SLAM. To map again:
`sudo systemctl restart agv-mapping-stack`.

Manual commands from the Drive tab are rejected while navigation is running.
AMCL waits for the operator to set the initial pose in the Navigate tab.

## Pi sync and build

Sync the package, top-level `scripts/`, and `docs/` directories to the same
workspace layout under `/home/rpi4/rpi4_ws`. Before mapping boot, the systemd
unit runs the installed `pi_kill_nav_orphans.sh`, with the top-level script as
a fallback. Rebuild after every package sync so the web UI, launch files,
configuration, helper script, and behavior trees are refreshed:

```bash
cd /home/rpi4/rpi4_ws
chmod +x scripts/pi_kill_nav_orphans.sh src/agv_odrive_bridge/scripts/pi_kill_nav_orphans.sh
source /opt/ros/jazzy/setup.bash
colcon build --packages-select agv_odrive_bridge
source install/setup.bash
test -f install/agv_odrive_bridge/share/agv_odrive_bridge/behavior_trees/navigate_through_poses_simple.xml
test -f install/agv_odrive_bridge/share/agv_odrive_bridge/behavior_trees/navigate_to_pose_simple.xml
test -x install/agv_odrive_bridge/share/agv_odrive_bridge/scripts/pi_kill_nav_orphans.sh
sudo cp src/agv_odrive_bridge/systemd/agv-mapping-stack.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl restart agv-mapping-stack
```
