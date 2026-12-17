source /root/env.sh
export WS=/root/ackermann_ws OVERLAY=/root/ackermann_ws/stage1_dev/ws/install/setup.bash
cd /root/ackermann_ws/src/ackermann_robot
./langrobot_stage1/scripts/run_stage1.sh stage1_run1 1200 7200
