#!/usr/bin/env bash
# Pre-run check (owner 2026-12-20: "before every run make sure no earlier simulation or ROS processes are running,
# load average back to normal"). Called by rviz_check.sh and drive_through.sh before the run folder is made.
#   1. refuses (exit 3) while any Gazebo, RViz, ros2 launch or ROS node process is alive (the ros2 CLI daemon is
#      allowed: it is not a node). It stops nothing: leftovers are listed for whoever started them to stop.
#   2. waits until the 1-min load average is below LOAD_MAX, at most PREFLIGHT_WAIT_S; else exit 3.
# LOAD_MAX default nproc/4 (2.0 on the 8-core machine): PROVISIONAL. Idle load measured 2026-12-20 15:55 after the
# runs had stopped: 0.76; the aborted r2 run started at load1 1.51 but load5 14.88 (the earlier sim still unwinding).
# eval/fastsim*.py is allowed (offline, no ROS, no Gazebo); its load still counts in 2.
# Prints one "preflight:" line for meta.txt. The eval/*.py recorders count too (2026-12-20: an orphaned
# record.py from the stopped r3b held /tmp/langrobot_validation.lock and blocked r3c).
set -u
CORES=$(nproc)
LOAD_MAX=${LOAD_MAX:-$(python3 -c "print($CORES / 4)")}
WAIT_S=${PREFLIGHT_WAIT_S:-600}
PAT='langrobot_mapscale/eval/[a-z_]+\.py|ign gazebo|gz sim|ruby .*ign|rviz2|ros2 launch|/opt/ros/humble/lib/|ackermann_ws/install/|mapscale_dev/ws/install/|parameter_bridge|component_container'
left=$(pgrep -af "$PAT" | grep -v -e _ros2_daemon -e preflight.sh -e pgrep -e 'eval/fastsim' || true)
if [ -n "$left" ]; then
  echo "preflight: REFUSED, earlier simulation / ROS processes still running:"
  echo "$left"
  exit 3
fi
t0=$(date +%s)
while :; do
  l1=$(cut -d' ' -f1-3 /proc/loadavg)
  if python3 -c "import sys; sys.exit(0 if float('${l1%% *}') < float('$LOAD_MAX') else 1)"; then
    echo "preflight: OK $(date -Is) no sim/ROS processes; load (1/5/15 min) $l1 < $LOAD_MAX (nproc $CORES)"
    exit 0
  fi
  if [ $(( $(date +%s) - t0 )) -ge "$WAIT_S" ]; then
    echo "preflight: REFUSED $(date -Is) load (1/5/15 min) $l1 not below $LOAD_MAX after ${WAIT_S} s"
    exit 3
  fi
  sleep 10
done
