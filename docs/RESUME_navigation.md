# Resume note — AGV autonomous navigation (updated 2026-07-19)

## Where we are
Autonomy software is in the laptop workspace with P0/P1 readiness fixes applied.
Next step: **deploy to the Pi + guarded on-robot verification** (wheels raised first).

## Deploy path (Pi)

Workspace on Pi: `/home/rpi4/rpi4_ws`

```bash
# From laptop (adjust host/IP):
rsync -az --delete \
  /home/asif/ros_ws/src/agv_odrive_bridge/ \
  rpi4@<pi-ip>:/home/rpi4/rpi4_ws/src/agv_odrive_bridge/
rsync -az \
  /home/asif/ros_ws/scripts/pi_kill_nav_orphans.sh \
  rpi4@<pi-ip>:/home/rpi4/rpi4_ws/scripts/pi_kill_nav_orphans.sh

ssh rpi4@<pi-ip> '
  chmod +x /home/rpi4/rpi4_ws/scripts/pi_kill_nav_orphans.sh &&
  source /opt/ros/jazzy/setup.bash &&
  cd /home/rpi4/rpi4_ws &&
  colcon build --packages-select agv_odrive_bridge &&
  # Confirm BTs + orphan-kill helper landed in install share:
  ls install/agv_odrive_bridge/share/agv_odrive_bridge/behavior_trees/*.xml &&
  ls install/agv_odrive_bridge/share/agv_odrive_bridge/scripts/pi_kill_nav_orphans.sh &&
  sudo cp src/agv_odrive_bridge/systemd/agv-mapping-stack.service \
    /etc/systemd/system/agv-mapping-stack.service &&
  sudo systemctl daemon-reload &&
  sudo systemctl restart agv-mapping-stack
'
```

Do **not** run nav missions or floor driving as part of deploy.

## P0/P1 fixes landed (laptop workspace)
- `behavior_trees/*.xml` installed via `setup.py`; orphan-kill script also installed under share/scripts.
- Orphan kill patterns match real binaries (`nav2_controller/controller_server`, etc.).
- Mission/pose APIs reject map ≠ active nav map; Drive `/cmd_vel` blocked while nav runs.
- AMCL `set_initial_pose: false` (wait for UI `/initialpose`).
- Nav2 speed caps aligned with ODrive (≤0.15 m/s, ≤0.40 rad/s).
- `RemovePassedGoals` radius 0.30 m.
- Keep-out UI warns that Nav2 restart is required; waypoint/keepout writes are atomic.
- Stop navigation does **not** auto-restart SLAM — restart `agv-mapping-stack` to map again.

## Guarded verification (wheels raised)
See checklist in `docs/hw11_navigation_plan.md`. Short version:
1. Save a map → place ≥2 waypoints + Home → save waypoints.
2. Navigate tab: Start → set pose → Run selected (or Go home).
3. Confirm Drive joystick is locked while nav runs.
4. Wave-hand collision stop on `/cmd_vel` before any wheels-down mission.
