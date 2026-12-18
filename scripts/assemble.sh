#!/usr/bin/env bash
# Thin wrapper around `ros2 run langrobot_formation assemble`: sources ROS and the workspace first.
#   scripts/assemble.sh --formation diamond --offline-only        WS=<workspace> (default ~/ackermann_ws)
WS=${WS:-$HOME/ackermann_ws}
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash" || exit 1
if [ -n "${OVERLAY:-}" ]; then source "$OVERLAY" || exit 1; fi
exec ros2 run langrobot_formation assemble "$@"
