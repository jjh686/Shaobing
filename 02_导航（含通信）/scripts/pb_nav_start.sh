#!/usr/bin/env bash
set -e
export DISPLAY=:0
export XAUTHORITY=/run/user/1000/gdm/Xauthority
export XDG_RUNTIME_DIR=/run/user/1000
export DBUS_SESSION_BUS_ADDRESS=unix:path=/run/user/1000/bus

source "$(dirname -- "${BASH_SOURCE[0]}")/local_env.sh"

(
  sleep 5
  exec rviz2 -d "$RM_NAV_ROOT/local/pb_real_nav.rviz"
) &

(
  sleep 15
  bash "$RM_NAV_ROOT/scripts/pb_relocalize.sh" > /tmp/auto_relocalize.log 2>&1
) &

exec ros2 launch "$RM_NAV_ROOT/scripts/pb_real_nav.launch.py"
