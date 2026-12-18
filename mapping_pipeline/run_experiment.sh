#!/usr/bin/env bash
# One recorded experiment run in an isolated sim: run record, poses + maps, computer load,
# report and video (task 1.2).
#   run_experiment.sh <name> <world.sdf> <seed> "<launch file> <args...>" "<command run while the sim is up>"
# RECORD_ARGS is passed to record.py (mapping mode: --ros-args -r /map:=/langrobot/merged_map).
# The command decides when the run ends and may write $HOME_OUT/result.json.
set -u
[ $# -eq 5 ] || { sed -n 2,6p "$0" >&2; exit 2; }
NAME=$1 WORLD=$2 SEED=$3 LAUNCH=$4 CMD=$5
DEV=$(cd "$(dirname "$0")" && pwd)
WS=${WS:-$HOME/ackermann_ws}
export LOG_ROOT=${LOG_ROOT:-$WS/validation_logs/$(date +%Y%m%d)}
OUT=$LOG_ROOT/$NAME
[ -e "$OUT" ] && { echo "$OUT exists; runs are never overwritten" >&2; exit 2; }

python3 "$DEV/measure/manifest.py" "$OUT" --world "$WORLD" --seed "$SEED" --set "launch=$LAUNCH" --set "command=$CMD"
probe="python3 -u $DEV/recorder/record.py $OUT ${RECORD_ARGS:-} & R=\$!; python3 -u $DEV/measure/resources.py $OUT & S=\$!
$CMD
RC=\$?; kill -INT \$R \$S; wait \$R \$S; (exit \$RC)"
"$WS/src/ackermann_robot/langrobot_bringup/scripts/validation/sim_run.sh" "$NAME" "$LAUNCH" "$probe" > /dev/null
rc=$?
python3 "$DEV/measure/report.py" "$OUT" --world "$WORLD" || echo "report failed"
python3 "$DEV/recorder/render.py" "$OUT" --world "$WORLD" --title "$NAME" || echo "video failed"
exit $rc
