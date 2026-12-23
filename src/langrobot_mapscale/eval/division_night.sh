#!/usr/bin/env bash
# Overnight: two headless 7-robot sector_division runs on the depot, one after the other, each with its video.
#   1. real_time_factor 0.1 (the validated 7-robot setting, ~50 min + video)
#   2. real_time_factor 0.2 (twice as fast, NOT validated: valid only if its TF-lag check passes)
#   bash eval/division_night.sh            -> log: validation_logs/<date>/sector_division/night_<time>.log
# Keep the desktop session unlocked (the video replays RViz). Written 2026-12-21 from the owner's cloud chat.
set -u
PKG=$(cd "$(dirname "$0")/.." && pwd)
ROOT=$HOME/ackermann_ws/validation_logs/$(date +%Y%m%d)/sector_division
mkdir -p "$ROOT"
LOG=$ROOT/night_$(date +%H%M).log
{
  echo "night start $(date -Iseconds)"
  RTF=0.1 bash "$PKG/eval/division_go.sh" "n7_depot_assembled08_secdiv_v0.45_rtf0.1_night" 300; echo "run 1 exit $?"
  RTF=0.2 bash "$PKG/eval/division_go.sh" "n7_depot_assembled08_secdiv_v0.45_rtf0.2_night" 300; echo "run 2 exit $?"
  echo "night end $(date -Iseconds)"
} 2>&1 | tee "$LOG"
