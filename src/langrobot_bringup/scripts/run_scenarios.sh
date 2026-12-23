#!/usr/bin/env bash
# Helper for the Gazebo test scenarios (run in a 2nd terminal while formation_sim is up).
#   ros2 run langrobot_bringup run_scenarios.sh straight|left_turn|...|comm_loss|stop_resume|spawn_obstacle
set -e
case "$1" in
  comm_loss)   # TEST G: mute the leader state for ${2:-5} s, then restore
    ros2 param set /leader_state_publisher publish_enabled false
    sleep "${2:-5}"
    ros2 param set /leader_state_publisher publish_enabled true ;;
  stop_resume) # TEST F: cancel the leader goal after 6 s, wait, then resume to the same goal
    ros2 run langrobot_formation goal_sender --goal ${2:-3.0} ${3:-0.0} ${4:-0.0} --cancel-after 6
    sleep "${5:-8}"
    ros2 run langrobot_formation goal_sender --goal ${2:-3.0} ${3:-0.0} ${4:-0.0} ;;
  spawn_obstacle) # TEST H: 0.5 m box at (x, y) (default 2.5, -1.5)
    ign service -s /world/${WORLD:-world_demo}/create --reqtype ignition.msgs.EntityFactory \
      --reptype ignition.msgs.Boolean --timeout 3000 --req "sdf: '<?xml version=\"1.0\"?><sdf version=\"1.7\"><model name=\"test_obstacle\"><static>true</static><pose>${2:-2.5} ${3:--1.5} 0.25 0 0 0</pose><link name=\"l\"><collision name=\"c\"><geometry><box><size>0.5 0.5 0.5</size></box></geometry></collision><visual name=\"v\"><geometry><box><size>0.5 0.5 0.5</size></box></geometry><material><ambient>0.8 0.1 0.1 1</ambient><diffuse>0.8 0.1 0.1 1</diffuse></material></visual></link></model></sdf>'" ;;
  *) ros2 run langrobot_formation goal_sender --scenario "$1" ;;
esac
