source /root/env.sh; cd /root/ackermann_ws
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF --parallel-workers 4 \
 --packages-up-to nav2_controller nav2_planner nav2_mppi_controller nav2_smac_planner ackermann_description ackermann_bringup ackermann_simulation ackermann_msgs langrobot_msgs langrobot_formation langrobot_bringup \
 --base-paths src/navigation2 src/ackermann_robot --packages-skip langrobot_stage1 2>&1 | tail -25
