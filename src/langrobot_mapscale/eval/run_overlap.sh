#!/usr/bin/env bash
# Overlap-reduction sweep: 4 allocation configurations x team sizes x trials, one run at a time (run_scaling.sh).
# Everything except the allocation options is the 1/2/7 campaign (world, start poses, stop rule, time limit, safety).
#   run_overlap.sh <date-tag> [trials=5] [sizes="2 7"] [configs="c1 c2 c3 c4"]
# Order: trial -> size -> configuration, so the configurations are interleaved in time (machine drift spreads evenly).
# Runs go to validation_logs/<date-tag>/overlap/<config>/n<N>_t<K>; existing runs are skipped, never overwritten.
# A configuration/size that fails twice is not run again (the failures are reported in sweep.jsonl).
#   c1 baseline                 all defaults
#   c2 radius6                  CLAIM_RADIUS 6.0
#   c3 radius6_discount         CLAIM_RADIUS 6.0, GAIN_DISCOUNT, GAIN_WEIGHT 0.25
#   c4 radius6_discount_stale   c3 + RELEASE_STALE
set -u
D=$(cd "$(dirname "$0")" && pwd)
TAG=$1 TRIALS=${2:-5} SIZES=${3:-"2 7"} CONFIGS=${4:-"c1 c2 c3 c4"}
ROOT=$HOME/ackermann_ws/validation_logs/$TAG/overlap
mkdir -p "$ROOT"

config_env() {
  case $1 in
    c1) echo "CLAIM_RADIUS=3.0 GAIN_WEIGHT=0.1 GAIN_DISCOUNT=false RELEASE_STALE=false" ;;
    c2) echo "CLAIM_RADIUS=6.0 GAIN_WEIGHT=0.1 GAIN_DISCOUNT=false RELEASE_STALE=false" ;;
    c3) echo "CLAIM_RADIUS=6.0 GAIN_WEIGHT=0.25 GAIN_DISCOUNT=true RELEASE_STALE=false" ;;
    c4) echo "CLAIM_RADIUS=6.0 GAIN_WEIGHT=0.25 GAIN_DISCOUNT=true RELEASE_STALE=true" ;;
    *) echo "unknown configuration $1" >&2; exit 2 ;;
  esac
}

for t in $(seq 1 "$TRIALS"); do
  for n in $SIZES; do
    wall=$([ "$n" -ge 7 ] && echo 43200 || echo 21600)
    for c in $CONFIGS; do
      name=n${n}_t$t
      [ -e "$ROOT/$c/$name" ] && { echo "skip $c/$name (exists)"; continue; }
      fails=$(grep -c "\"config\": \"$c\", \"robots\": $n, .*\"exit\": [1-9]" "$ROOT/sweep.jsonl" 2>/dev/null || true)
      [ "${fails:-0}" -ge 2 ] && { echo "skip $c/$name: this configuration failed twice at n=$n"; continue; }
      began=$(date -Is)
      env $(config_env "$c") TRIAL="$t" LOG_ROOT="$ROOT/$c" "$D/run_scaling.sh" "$name" "$n" 1200 "$wall"
      rc=$?
      echo "{\"config\": \"$c\", \"robots\": $n, \"trial\": $t, \"run\": \"$c/$name\", \"began\": \"$began\", \"ended\": \"$(date -Is)\", \"exit\": $rc}" >> "$ROOT/sweep.jsonl"
    done
  done
done
python3 "$D/overlap_table.py" "$ROOT"
