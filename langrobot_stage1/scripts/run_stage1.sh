#!/usr/bin/env bash
# One recorded single-robot mapping run, scored afterwards.
#   run_stage1.sh <run_name> [time_limit_sim_s] [wall_timeout_s]
# Build first:  cd ~/ackermann_ws/stage1_dev/ws && colcon build --base-paths ../ackermann_robot/langrobot_stage1
set -u
NAME=$1 LIMIT=${2:-1200} WALL=${3:-7200}
PKG=$(cd "$(dirname "$0")/.." && pwd); REPO=$(dirname "$PKG")
export WS=${WS:-$HOME/ackermann_ws}
export OVERLAY=${OVERLAY:-$WS/stage1_dev/ws/install/setup.bash}
export LOG_ROOT=${LOG_ROOT:-$WS/validation_logs/$(date +%Y%m%d)}
OUT=$LOG_ROOT/$NAME
WORLD=$REPO/langrobot_bringup/worlds/factory.sdf
START="6.0 8.0 1.5707963"
[ -e "$OUT" ] && { echo "$OUT exists; runs are never overwritten" >&2; exit 2; }

# one simulation at a time on this machine; let runs that are already queued go first. The lock must stay
# free for FREE_S in a row, so that this run does not slip in between the trials of another campaign.
free=0
while [ $free -lt ${FREE_S:-180} ]; do
  if flock -n /tmp/langrobot_validation.lock true && ! pgrep -f 'run_pilot.sh|record_regress.sh' > /dev/null
  then free=$((free+10)); else free=0; fi
  sleep 10
done

set +u; source /opt/ros/humble/setup.bash; source "$WS/install/setup.bash"; source "$OVERLAY"; set -u
python3 "$PKG/eval/manifest.py" "$OUT" --world "$WORLD" --start $START --time-limit "$LIMIT" || exit 2
began=$(date -Is)
"$REPO/langrobot_bringup/scripts/validation/sim_run.sh" "$NAME" \
  "langrobot_stage1 stage1.launch.py mapping:=true world:=$WORLD time_limit:=$LIMIT out_dir:=$OUT/mapping" \
  "bash $PKG/scripts/probe.sh $OUT $WALL"
rc=$?
python3 "$PKG/eval/score.py" "$OUT" --world "$WORLD" --start $START
score=$?
echo "{\"stage\": \"stage1 mapping\", \"run\": \"$NAME\", \"limit_s\": $LIMIT, \"began\": \"$began\", \"ended\": \"$(date -Is)\", \"sim_run_exit\": $rc, \"score_exit\": $score}" >> "$LOG_ROOT/stage1_attempts.jsonl"
exit $((rc + score))
