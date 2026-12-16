#!/usr/bin/env bash
# Run ONE isolated headless simulation, execute a probe against it, tear it down, keep the logs.
#
#   sim_run.sh <name> "<launch file> <launch args...>" "<command run while the sim is up>"
#
# Isolation: everything runs inside a private network namespace (unshare -Urn), so DDS and
# Gazebo transport cannot reach any other ROS system, and `tc netem` can be applied to the
# loopback device without root. Environment overrides:
#   LOG_ROOT   (default ~/ackermann_ws/validation_logs/<date>)
#   WS         (default ~/ackermann_ws)
#   ROS_DOMAIN_ID (default 42)
set -u
NAME=$1; LAUNCH=$2; PROBE=$3
WS=${WS:-$HOME/ackermann_ws}
LOG_ROOT=${LOG_ROOT:-$WS/validation_logs/$(date +%Y%m%d)}
OUT=$LOG_ROOT/$NAME
mkdir -p "$OUT"

if [ -z "${LANGROBOT_IN_NS:-}" ]; then
  # only one validation simulation at a time on this machine
  exec 9>"/tmp/langrobot_validation.lock"
  flock -n 9 || { echo "another validation simulation is running" >&2; exit 3; }
  LANGROBOT_IN_NS=1 exec unshare -Urn --fork --pid --mount-proc --kill-child "$0" "$@"
fi

ip link set lo up
ip link set lo multicast on
ip route add 224.0.0.0/4 dev lo
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}
export ROS_LOCALHOST_ONLY=1
export IGN_IP=127.0.0.1
export RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}
export ROS_LOG_DIR=$OUT/ros_log
export PYTHONUNBUFFERED=1
set +u
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
[ -n "${OVERLAY:-}" ] && source "$OVERLAY"
set -u
export HOME_OUT=$OUT

{ echo "name: $NAME"; echo "date: $(date -Is)"; echo "launch: $LAUNCH"; echo "probe: $PROBE"
  echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID RMW=$RMW_IMPLEMENTATION ROS_LOCALHOST_ONLY=1 (private net namespace)"
  git -C "$WS/src/ackermann_robot" rev-parse --abbrev-ref HEAD 2>/dev/null; } > "$OUT/meta.txt"

ros2 launch $LAUNCH > "$OUT/launch.log" 2>&1 &
LPID=$!
( eval "$PROBE" ) > "$OUT/probe.log" 2>&1
RC=$?
echo "probe exit $RC" >> "$OUT/meta.txt"
kill -INT $LPID 2>/dev/null
for _ in $(seq 1 20); do kill -0 $LPID 2>/dev/null || break; sleep 1; done
tail -n 25 "$OUT/probe.log"
exit $RC
# leaving the PID namespace kills every remaining process of this simulation
