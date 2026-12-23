#!/usr/bin/env bash
# The physical robots' start-up against Gazebo: one launch per computer (simulator, station, every robot) instead of one for all.
#   launch_split.sh <n> <launch args ...>        used by eval/rviz_check.sh with SPLIT=1
# Same nodes, topics and parameters as mode:=robot on a robot, except: hardware:=false (Gazebo is the robot's body, sensors and
# ros2_control) and simulated time. It does not test the hardware driver, the EKF, the network or the clocks.
set -u
N=$1; shift
pids=()
run() { ros2 launch langrobot_mapscale mapscale.launch.py "$@" & pids+=($!); }
trap 'wait' INT TERM            # the signal goes to the whole process group: wait until every launch has shut down
run mode:=gazebo n:="$N" "$@"
for ((k = 0; k < 200; k++)); do  # the robots exist when every controller is active
  up=0
  for ((i = 1; i <= N; i++)); do
    timeout 20 ros2 control list_controllers -c "/robot$i/controller_manager" 2>/dev/null | grep -q 'ackermann_controller.*active' && up=$((up + 1))
  done
  [ "$up" = "$N" ] && break
  sleep 3
done
echo "launch_split: $up of $N simulated robots ready"
run mode:=station use_sim_time:=true n:="$N" "$@"
for ((i = 1; i <= N; i++)); do run mode:=robot robot:="robot$i" hardware:=false use_sim_time:=true n:="$N" "$@"; done
wait
