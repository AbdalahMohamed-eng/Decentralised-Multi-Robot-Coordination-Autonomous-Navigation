#!/usr/bin/env bash
# The three measured runs, one after another, same world, start poses, stop condition and environment.
# Stops at the first run that fails. Smoke tests are run by hand beforehand and are not measurements.
#   run_all.sh <date-tag>      e.g. run_all.sh 20261217
set -u
D=$(cd "$(dirname "$0")" && pwd)
TAG=${1:-$(date +%Y%m%d)}
export LOG_ROOT=$HOME/ackermann_ws/validation_logs/$TAG/${VARIANT:-interrobot}
for spec in "n1 1 1200 21600" "n2 2 1200 21600" "n7 7 1200 43200"; do
  set -- $spec
  "$D/run_scaling.sh" "$@" || { echo "run $1 failed: stopping" >&2; exit 1; }
done
