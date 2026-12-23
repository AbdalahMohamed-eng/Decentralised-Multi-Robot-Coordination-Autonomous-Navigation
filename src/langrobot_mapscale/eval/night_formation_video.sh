#!/usr/bin/env bash
# Overnight: ONE 7-robot warehouse run from the assembled column formation (strategy sector), recorded for a video,
# then the video itself.
#   bash eval/night_formation_video.sh [time_limit_sim_s=300]
#
# Settings = validation_logs/20261219/n7_fix/s2b_n7_headless_rtf0.1_slamlight (the n=7 run that completed: 85 goals
# SUCCEEDED, TF lag pass, 0 collisions, 76.11 % coverage) + layout:=formation strategy:=sector video_bag.
# Kind: FUNCTIONAL CHECK (rviz_check.sh), not a measurement. Expected wall time: about 1 h for 300 sim s
# (s2b: wall/sim 10.12), plus about 6 min for the video.
# Written in a cloud session on 2026-12-20; GAZEBO-EXECUTED once on 2026-12-20 (docs/TEST_RESULTS.md 5n), not checked
# in RViz.
set -u
LIMIT=${1:-300}
PKG=$(cd "$(dirname "$0")/.." && pwd)
ROOT=$HOME/ackermann_ws/validation_logs/$(date +%Y%m%d)/formation_video
NAME=n7_formation_sector_rtf0.1_slamlight
RUN=$ROOT/$NAME
[ -e "$RUN" ] && { echo "$RUN exists; runs are never overwritten. Change NAME." >&2; exit 2; }

# 1. The run (headless: RViz is used only in step 2, from the recorded bag). SAVE_MAPS=1 saves merged + robot maps.
HEADLESS=1 SAVE_MAPS=1 bash "$PKG/eval/sequence.sh" "$ROOT" "$NAME" \
  bash "$PKG/eval/rviz_check.sh" "$RUN" 7 "$LIMIT" world:=warehouse layout:=formation strategy:=sector \
  planning_map:=true clear_no_return:=true abort_blacklists_frontier:=true blacklist_expiry_s:=120.0 \
  boot_mode:=scan_limited real_time_factor:=0.1 slam_profile:=light video_bag:="$RUN/video_bag"

grep -q "end $NAME exit 0" "$ROOT/sequence.log" || { echo "run did not exit 0; see $ROOT/sequence.log" >&2; exit 1; }
[ -d "$RUN/video_bag" ] || { echo "no $RUN/video_bag; the video cannot be made" >&2; exit 1; }

# 2. The video (needs the desktop: keep the session unlocked, or re-run this line in the morning with a new name).
bash "$PKG/eval/make_video.sh" "$RUN" n7_formation_sector.mp4 180
echo "video: $RUN/n7_formation_sector.mp4"
