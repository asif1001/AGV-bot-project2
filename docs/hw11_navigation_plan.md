# HW-11 — AMCL + Nav2 autonomous navigation, keep-out zones, 25 cm obstacle stop

Status: IMPLEMENTED (software), PENDING on-robot verification.

## Robot envelope (measured 2026-07-18)

- Overall length: 23.5 in = **0.597 m**
- Outer width (wheel-to-wheel): 16 in = **0.406 m**
- Nav2 footprint (base_footprint frame, axle assumed near center):
  `[[0.30, 0.205], [0.30, -0.205], [-0.30, -0.205], [-0.30, 0.205]]` + 0.02 m padding.
  Refine the fore/aft split if the axle is measurably off-center.

## Stack layout

- `config/nav2_params.yaml` — AMCL, planner (NavFn), controller (DWB, diff-drive,
  0.15 m/s / 0.40 rad/s caps aligned with ODrive), global/local costmaps,
  keep-out filter, and the collision monitor. AMCL waits for `/initialpose`
  (`set_initial_pose: false`).
- `launch/agv_navigation.launch.py` — map_server + AMCL + controller/planner/
  behavior/bt_navigator/waypoint_follower + costmap filter mask servers +
  collision monitor, all under two lifecycle managers.

### Command flow (safety)

`planner/controller/behaviors -> cmd_vel_nav -> collision_monitor -> /cmd_vel -> odrive_base_node`

- `collision_monitor` **StopZone** stops the robot for any LiDAR return within
  ~0.25 m of the body (front-biased polygon). **SlowZone** halves speed a bit
  further out. This is the independent 25 cm obstacle guard for autonomous runs.
- Costmap inflation radius 0.30 m keeps planned paths clear of mapped/detected
  obstacles too.

### Keep-out zones

- Drawn as red boxes in the web UI (Waypoints tab -> "Keep-out zones").
- Saved server-side as `<map>.keepout.pgm/.yaml` (a Nav2 filter mask) plus
  `<map>.keepout.json` (editable boxes). Black cells = keep-out.
- `KeepoutFilter` in the global costmap reads `/costmap_filter_info`; the launch
  auto-generates an all-free mask if none exists so the stack never blocks.

### Web UI (single app, three tabs)

- **Drive / Map**: manual joystick + live SLAM map + Save Map.
- **Waypoints**: place/reorder waypoints; draw + save keep-out boxes.
- **Navigate**: start/stop the Nav2 stack (stops SLAM), click-drag to set the
  AMCL start pose, pick waypoints, Run mission, Cancel, and STOP. Shows stack
  state, action-server readiness, progress, distance remaining, and live robot pose.

Note: SLAM (mapping) and AMCL (navigation) both own the map->odom transform, so
they are mutually exclusive. "Start navigation" kills the SLAM node. Stopping
navigation does **not** auto-restart SLAM (unsafe map→odom overlap). To map
again, restart the mapping stack (`sudo systemctl restart agv-mapping-stack`).
Keep-out mask edits also require Stop → Start navigation to reload into Nav2.
Drive-tab teleop is blocked while the nav stack is running so `/cmd_vel` cannot
bypass `collision_monitor`.

## On-robot verification (guarded — WHEELS RAISED FIRST)

1. Deploy + build on the Pi; restart `agv-mapping-stack`.
2. Ensure a saved map with waypoints exists (Waypoints tab).
3. Wheels raised. Navigate tab -> Start navigation. Confirm:
   - `navStackPill` = running, `navActionPill` = ready within ~30 s.
   - `ros2 topic echo /amcl_pose` publishes after setting the start pose.
4. Set start pose to match the real robot location + heading.
5. Localization check (still raised): `ros2 run tf2_ros tf2_echo map base_footprint`
   should be stable and match reality.
6. Collision-monitor check (raised): wave a hand ~0.2 m in front of the LiDAR
   during a mission; `/cmd_vel` should drop to zero (echo it).
7. Wheels down, clear area, low speed already capped. Run a 1–2 waypoint mission.
   Keep the Navigate STOP button ready.
8. Verify keep-out: draw a box over a corridor, save, restart nav, confirm the
   planner routes around it.
