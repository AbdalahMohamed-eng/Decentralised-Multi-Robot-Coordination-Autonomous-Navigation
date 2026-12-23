#!/usr/bin/env bash
# One recorded run with N robots, then scored. Runs are never overwritten.
#   run_scaling.sh <run_name> <n> [time_limit_sim_s] [wall_timeout_s]
# Options from the environment (defaults = the 1/2/7 campaign):
#   allocation   CLAIM_RADIUS=3.0 GAIN_WEIGHT=0.1 GAIN_DISCOUNT=false RELEASE_STALE=false STALE_TICKS=3 TRIAL=<k>
#   foundations  WORLD=factory|warehouse LAYOUT=row_default|spread SEED=0 JITTER_XY=0 JITTER_YAW=0
#                STOP_RULE=plateau|completion COMPLETION_TICKS=30 BANDWIDTH=0|1 (recorder measures bytes per topic)
# Build first:  cd ~/ackermann_ws/mapscale_dev/ws && colcon build --base-paths ../ackermann_robot/langrobot_mapscale
set -u
NAME=$1 N=$2 LIMIT=${3:-1200} WALL=${4:-21600}
PKG=$(cd "$(dirname "$0")/.." && pwd); REPO=$(dirname "$PKG")
export WS=${WS:-$HOME/ackermann_ws}
export OVERLAY=${OVERLAY:-$WS/mapscale_dev/ws/install/setup.bash}
export LOG_ROOT=${LOG_ROOT:-$WS/validation_logs/$(date +%Y%m%d)/mapscale}
OUT=$LOG_ROOT/$NAME
WORLD_NAME=${WORLD:-factory}
if [ "$WORLD_NAME" = factory ]; then WORLD=$REPO/langrobot_bringup/worlds/factory.sdf; else WORLD=$PKG/worlds/$WORLD_NAME.sdf; fi
[ -f "$WORLD" ] || { echo "no world file $WORLD" >&2; exit 2; }
LAYOUT=${LAYOUT:-row_default} SEED=${SEED:-0} JITTER_XY=${JITTER_XY:-0.0} JITTER_YAW=${JITTER_YAW:-0.0}
STOP_RULE=${STOP_RULE:-plateau} COMPLETION_TICKS=${COMPLETION_TICKS:-30}
FOUND_ARGS="layout:=$LAYOUT seed:=$SEED start_jitter_xy:=$JITTER_XY start_jitter_yaw:=$JITTER_YAW stop_rule:=$STOP_RULE completion_ticks:=$COMPLETION_TICKS"
CLAIM_RADIUS=${CLAIM_RADIUS:-3.0} GAIN_WEIGHT=${GAIN_WEIGHT:-0.1} GAIN_DISCOUNT=${GAIN_DISCOUNT:-false}
RELEASE_STALE=${RELEASE_STALE:-false} STALE_TICKS=${STALE_TICKS:-3}
ALLOC_ARGS="claim_radius:=$CLAIM_RADIUS gain_weight:=$GAIN_WEIGHT gain_discount:=$GAIN_DISCOUNT release_stale_claims:=$RELEASE_STALE stale_ticks:=$STALE_TICKS"
[ -e "$OUT" ] && { echo "$OUT exists; runs are never overwritten" >&2; exit 2; }
mkdir -p "$LOG_ROOT"

# one simulation at a time on this machine (other sessions share it)
wait_free() {
  while ! flock -n /tmp/langrobot_validation.lock true || pgrep -f '^(bash )?[^ ]*(run_pilot|record_regress)\.sh' >/dev/null \
        || pgrep -x 'ruby|gzserver|gzclient' >/dev/null || pgrep -f 'ign gazebo' >/dev/null; do sleep 30; done
}
set +u; source /opt/ros/humble/setup.bash; source "$WS/install/setup.bash"; source "$OVERLAY"; set -u

attempt=1 last=""
while :; do
  wait_free
  python3 "$PKG/eval/manifest.py" "$OUT" "$N" --world "$WORLD" --time-limit "$LIMIT" \
    --claim-radius "$CLAIM_RADIUS" --gain-weight "$GAIN_WEIGHT" --gain-discount "$GAIN_DISCOUNT" \
    --release-stale-claims "$RELEASE_STALE" --stale-ticks "$STALE_TICKS" ${TRIAL:+--trial "$TRIAL"} \
    --layout "$LAYOUT" --seed "$SEED" --start-jitter-xy "$JITTER_XY" --start-jitter-yaw "$JITTER_YAW" \
    --stop-rule "$STOP_RULE" --completion-ticks "$COMPLETION_TICKS" || exit 2
  began=$(date -Is)
  "$REPO/langrobot_bringup/scripts/validation/sim_run.sh" "$NAME" \
    "langrobot_mapscale mapscale.launch.py n:=$N world:=$WORLD gui:=false rviz:=false time_limit:=$LIMIT out_dir:=$OUT separation_guard:=${GUARD:-true} reservation:=${RESV:-true} $ALLOC_ARGS $FOUND_ARGS" \
    "bash $PKG/eval/probe.sh $OUT $N $WALL $((300 + 240 * N))"
  rc=$?
  [ $rc = 3 ] && continue        # somebody else took the lock first: not an attempt
  why=""
  if [ $rc = 4 ]; then
    if grep -q 'Could not contact service' "$OUT/launch.log"; then why="controller spawner could not contact service"
    else why="team never started ($(grep -c 'Managed nodes are active' "$OUT/launch.log")/$N Nav2 stacks active)"; fi
  fi
  echo "{\"run\": \"$NAME\", \"robots\": $N, \"attempt\": $attempt, \"began\": \"$began\", \"ended\": \"$(date -Is)\", \"exit\": $rc, \"startup_failure\": \"$why\"}" >> "$LOG_ROOT/attempts.jsonl"
  [ -z "$why" ] && break
  mv "$OUT" "${OUT}_attempt$attempt"
  if [ "$why" = "$last" ]; then echo "same start-up failure twice: $why" >&2; exit 5; fi
  [ $attempt -ge 3 ] && { echo "three start-up failures" >&2; exit 5; }
  last=$why attempt=$((attempt + 1))
done
python3 - "$OUT/manifest.json" "$LOG_ROOT/attempts.jsonl" "$NAME" "$LOG_ROOT/retries.jsonl" <<'PY'
import json, os, sys
m = json.load(open(sys.argv[1]))
m['attempts'] = [a for a in map(json.loads, open(sys.argv[2])) if a['run'] == sys.argv[3]]
# runs repeated on purpose (code or environment fix), written by hand to retries.jsonl before the repeat
m['retries'] = [a for a in map(json.loads, open(sys.argv[4])) if a['run'] == sys.argv[3]] if os.path.exists(sys.argv[4]) else []
json.dump(m, open(sys.argv[1], 'w'), indent=1)
PY
python3 "$PKG/eval/score.py" "$OUT" --world "$WORLD"
score=$?
echo "run $NAME: sim exit $rc, score exit $score"
exit $((rc + score))
