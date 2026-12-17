source /root/env.sh; source /root/ackermann_ws/install/setup.bash
mkdir -p /root/ackermann_ws/stage1_dev/ws && cd /root/ackermann_ws/stage1_dev/ws
colcon build --base-paths /root/ackermann_ws/src/ackermann_robot/langrobot_stage1 2>&1 | tail -5
source install/setup.bash
cd /root/ackermann_ws/src/ackermann_robot
echo "=== stage1 tests"; python3 -m pytest langrobot_stage1/test -q 2>&1 | tail -6
echo "=== formation tests"; python3 -m pytest langrobot_formation -q 2>&1 | tail -6
