# Source after ~/ackermann_ws/install/setup.bash, or pass as OVERLAY=<this file> to sim_run.sh.
# colcon on this machine builds the package without the AMENT_PREFIX_PATH hook, so add it here.
_ws=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
. "$_ws/install/setup.bash"
export AMENT_PREFIX_PATH="$_ws/install/langrobot_mapping:$AMENT_PREFIX_PATH"
unset _ws
