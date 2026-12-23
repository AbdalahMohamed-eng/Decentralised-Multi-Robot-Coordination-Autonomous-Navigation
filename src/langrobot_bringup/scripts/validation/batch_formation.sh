#!/usr/bin/env bash
# Formation fault scenarios, one isolated simulation each, strictly one after another.
#   batch_formation.sh <run-prefix> scenario [scenario ...]
cd "$(dirname "$0")"
PFX=$1; shift
for s in "$@"; do
  echo "=== $PFX $s $(date +%T)"
  ./sim_run.sh "${PFX}_$s" "langrobot_bringup formation_sim.launch.py gui:=false rviz:=false ${EXTRA_LAUNCH:-}" \
    "timeout 560 python3 -u probe.py $s" > /dev/null 2>&1
  echo "exit $? $(date +%T)"
done
