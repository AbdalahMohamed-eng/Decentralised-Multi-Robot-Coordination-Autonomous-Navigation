#!/usr/bin/env bash
# Pilot P1: one team of 4 in the tuning world. Waits for the simulator to be free, then runs once;
# a run that never starts exploring is kept and tried once more.
#   run_pilot.sh <name>
set -u
DEV=$(cd "$(dirname "$0")/.." && pwd)
export LOG_ROOT=$HOME/ackermann_ws/validation_logs/$(date +%Y%m%d)
export OVERLAY=$DEV/ws/env.sh
export RECORD_ARGS="--ros-args -r /map:=/langrobot/merged_map"
for attempt in 1 2; do
  name=$1_try$attempt
  # start only after the lock stayed free for 90 s, so that runs already queued by others go first
  free=0
  while [ $free -lt 90 ]; do
    if flock -n /tmp/langrobot_validation.lock true; then free=$((free+10)); else free=0; fi
    sleep 10
  done
  echo "=== $name start $(date +%T)"
  "$DEV/run_experiment.sh" "$name" "$DEV/worlds/rack_tune.sdf" 1 \
    "langrobot_mapping mapping_sim.launch.py n:=4 k:=1 seed:=1 time_limit:=420.0 out_dir:=$LOG_ROOT/$name/mapping" \
    "timeout 3300 python3 -u $DEV/pilot/pilot_probe.py 3000 900"
  rc=$?
  echo "=== $name exit $rc $(date +%T)"
  grep -q '"end": "never started exploring"' "$LOG_ROOT/$name/result.json" 2>/dev/null || break
done
