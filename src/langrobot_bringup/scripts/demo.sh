#!/usr/bin/env bash
# The leader with its followers (formation control, followers without LiDAR), Gazebo + RViz.
#   demo.sh [rooms|warehouse|factory|factory_dense] [seed] [nav|explore]
# nav     : Nav2 may plan through unmapped space (2D Goal Pose anywhere)   - default
# explore : Nav2 plans only through mapped free space (exploration settings) - default for rooms
# HEADLESS=1: no windows. Every other terminal used with it needs:  source <repository>/langrobot.bash
set -u
ENV=${1:-rooms}; SEED=${2:-1}
MODE=${3:-$([ "$ENV" = rooms ] && echo explore || echo nav)}
EXPLORE=$([ "$MODE" = explore ] && echo true || echo false)
WIN=$([ "${HEADLESS:-0}" = 1 ] && echo false || echo true)
source "$(dirname "$0")/env.sh"
langrobot_source || exit 1
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0} ROS_LOCALHOST_ONLY=1
exec 9>"$LANGROBOT_LOCK"
flock -n 9 || { echo "Another LangRobot simulation is running. Stop it first." >&2; exit 3; }
if left=$(pgrep -af 'ign gazebo|gz sim' | grep -v pgrep); then      # never two simulations; nothing of others is stopped here
  echo "A Gazebo is still running; stop it first:" >&2; echo "$left" >&2; exit 3
fi
ros2 daemon stop >/dev/null 2>&1
exec ros2 launch langrobot_bringup swarm_sim.launch.py environment:="$ENV" seed:="$SEED" explore:="$EXPLORE" gui:="$WIN" rviz:="$WIN"
