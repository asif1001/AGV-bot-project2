#!/bin/bash
# Kill leftover Nav2 processes from a previous session.
# Safe to call from systemd ExecStartPre (does not pkill itself).
#
# Match real installed binaries, e.g.:
#   /opt/ros/jazzy/lib/nav2_controller/controller_server
#   /opt/ros/jazzy/lib/nav2_planner/planner_server
set -u

kill_pat() {
  local pat="$1"
  local pids
  pids=$(pgrep -f "$pat" || true)
  # Exclude this script and its parent shell
  local self=$$
  local filtered=""
  for pid in $pids; do
    if [[ "$pid" -eq "$self" || "$pid" -eq "$PPID" ]]; then
      continue
    fi
    # Skip if cmdline is this helper
    if tr '\0' ' ' < "/proc/$pid/cmdline" 2>/dev/null | grep -q 'pi_kill_nav_orphans'; then
      continue
    fi
    filtered="$filtered $pid"
  done
  if [[ -n "${filtered// }" ]]; then
    echo "pi_kill_nav_orphans: killing $pat ->$filtered"
    # shellcheck disable=SC2086
    kill $filtered 2>/dev/null || true
  fi
}

kill_pat 'agv_navigation.launch.py'
kill_pat 'nav2_map_server/map_server'
kill_pat 'nav2_amcl/amcl'
kill_pat 'nav2_controller/controller_server'
kill_pat 'nav2_planner/planner_server'
kill_pat 'nav2_bt_navigator/bt_navigator'
kill_pat 'nav2_collision_monitor/collision_monitor'
kill_pat 'nav2_behaviors/behavior_server'
kill_pat 'nav2_waypoint_follower/waypoint_follower'
kill_pat 'lifecycle_manager_navigation'
kill_pat 'lifecycle_manager_safety'
kill_pat 'costmap_filter_info_server'
kill_pat 'filter_mask_server'

exit 0
