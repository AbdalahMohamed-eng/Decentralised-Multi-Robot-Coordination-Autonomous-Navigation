#!/usr/bin/env bash
# LangRobot demo: Gazebo + RViz, 7 robots, operator flow.   demo.sh [rooms|warehouse] [seed] [nav|explore]
# nav     : Nav2 may plan through unmapped space (2D Goal Pose anywhere)   - default for the warehouse
# explore : Nav2 plans only through mapped free space (exploration settings) - default for rooms
# Every other terminal used for the demo must run:  source ~/ackermann_ws/langrobot_demo_env.sh
ENV=${1:-rooms}; SEED=${2:-1}
MODE=${3:-$([ "$ENV" = warehouse ] && echo nav || echo explore)}
EXPLORE=$([ "$MODE" = explore ] && echo true || echo false)
cat > ~/ackermann_ws/langrobot_demo_env.sh <<'E2'
source /opt/ros/humble/setup.bash
source ~/ackermann_ws/install/setup.bash
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
E2
source ~/ackermann_ws/langrobot_demo_env.sh
# One simulation at a time (B-15): the validation harness (sim_run.sh) holds the same lock.
exec 9>/tmp/langrobot_validation.lock
if ! flock -n 9; then
  echo "Another LangRobot simulation (demo or validation run) is running. Stop it first." >&2
  exit 3
fi
# leftovers of an earlier demo that was not shut down cleanly (safe: we hold the lock)
pkill -f "^ruby /usr/bin/ign gazebo" 2>/dev/null; pkill -f "^ign gazebo" 2>/dev/null; pkill -x rviz2 2>/dev/null
ros2 daemon stop >/dev/null 2>&1
exec ros2 launch langrobot_bringup swarm_sim.launch.py environment:=$ENV seed:=$SEED explore:=$EXPLORE gui:=true rviz:=true
