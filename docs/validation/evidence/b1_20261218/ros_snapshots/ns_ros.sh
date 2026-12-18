#!/usr/bin/env bash
# run a ros2 command inside the private network namespace of the B1 sim:  ns_ros.sh <ros2 args...>
CH=$(pgrep -f "ign gazebo server" | head -1)
exec nsenter -t $CH -U -n --preserve-credentials env ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp IGN_IP=127.0.0.1 bash -c 'source /opt/ros/humble/setup.bash; source /home/abdalah/ackermann_ws/install/setup.bash; source /home/abdalah/ackermann_ws/b1_dev/ws/install/setup.bash; ros2 "$@"' _ "$@"
