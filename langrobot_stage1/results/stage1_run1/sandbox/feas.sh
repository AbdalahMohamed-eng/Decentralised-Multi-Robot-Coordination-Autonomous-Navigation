source /root/env.sh
export WS=/root/ackermann_ws OVERLAY=/root/ackermann_ws/stage1_dev/ws/install/setup.bash LOG_ROOT=/root/feas_logs
exec 9>/tmp/langrobot_validation.lock; flock -n 9 || exit 3
R=/root/ackermann_ws/src/ackermann_robot
W=$R/langrobot_bringup/worlds/factory.sdf
$R/langrobot_bringup/scripts/validation/sim_run.sh feas1 "langrobot_stage1 stage1.launch.py mapping:=true world:=$W time_limit:=40 out_dir:=/root/feas_logs/feas1/mapping" \
 "sleep 45; timeout 20 ros2 topic echo --once /clock | head -3; timeout 20 ros2 topic hz /leader/scan --window 20 2>&1 | head -3; timeout 20 ros2 topic echo --once /map --field info | head -8"
