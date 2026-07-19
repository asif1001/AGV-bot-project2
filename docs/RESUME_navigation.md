# Resume note — AGV autonomous navigation (saved 2026-07-18)

## Where we are
Autonomy software is **written, builds clean, and passes lint** on the laptop.
Only remaining step is **deploy to the Pi + guarded on-robot verification**.
Blocked today because the **Pi was unreachable** on Wi-Fi.

## What was completed this session
- Recorded measured envelope in `hardware_rebuild_reference.json`:
  length 0.597 m (23.5 in), outer width 0.406 m (16 in).
- `config/nav2_params.yaml` — AMCL + NavFn planner + DWB controller
  (caps 0.22 m/s, 0.8 rad/s), global/local costmaps, footprint
  `[[0.30,0.205],[0.30,-0.205],[-0.30,-0.205],[-0.30,0.205]]` + 0.02 pad,
  inflation 0.30 m, KeepoutFilter, and nav2_collision_monitor
  (StopZone ~0.25 m front-biased, SlowZone).
- `launch/agv_navigation.launch.py` — map_server + AMCL + Nav2 servers +
  filter-mask servers + collision monitor + lifecycle managers.
  Command flow: `nav servers -> cmd_vel_nav -> collision_monitor -> /cmd_vel`.
  Auto-generates an all-free keepout mask if none exists.
- `mapping_web_server.py` — added:
  - Keep-out save/load + mask rasterization (`/api/maps/<name>/keepout`).
  - Nav control: `/api/nav/start|stop|status|initial_pose|mission|cancel`
    (subprocess-manages the nav launch, kills SLAM first, NavigateThroughPoses
    action client, `/initialpose` publisher, robot pose via TF).
- `web/mapping_control.html` — 3rd tab **Navigate** (start/stop stack, click-drag
  set start pose, pick waypoints, run mission, cancel, STOP, live status/robot),
  plus **Keep-out zones** mode in the Waypoints tab.
- Deps added in `package.xml`; `docs/hw11_navigation_plan.md` has full design +
  guarded verification checklist.

## First thing to do tomorrow
1. Get the Pi on the LAN. It was answering ARP at `192.168.100.35`
   (MAC `2c:cf:67:d9:4a:62`) but not ping/SSH/HTTP. Options discussed:
   Ethernet to router, Ethernet direct to laptop (169.254.x.x), Pi fallback
   hotspot, or monitor+keyboard (`nmcli device wifi connect ... ; hostname -I`).
   SSH: `rpi4@<ip>` password `Asif@1234` (via pexpect; no keys installed).
2. Deploy: rsync `src/agv_odrive_bridge` to `/home/rpi4/rpi4_ws/src/`,
   `colcon build --packages-select agv_odrive_bridge`, then
   `sudo systemctl restart agv-mapping-stack`.
3. Guarded verify **wheels raised first** per `docs/hw11_navigation_plan.md`
   (localization, then wave-hand collision stop on `/cmd_vel`), then a
   1-2 waypoint mission wheels-down with the Navigate STOP ready.

## Open design notes
- SLAM and AMCL are mutually exclusive (both own map->odom). "Start navigation"
  kills SLAM; restart `agv-mapping-stack` to map again.
- Nav map arg defaults to `/home/rpi4/rpi4_ws/maps/agv_map_checkpoint.yaml`
  (override `map:=` if a different saved map is used).
- Consider a static reserved IP / working fallback AP for the Pi to avoid the
  recurring reachability problem.
