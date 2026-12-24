#!/usr/bin/env bash
# One command for the owner: build langrobot_mapscale, run the whole offline test suite, check that the world loads,
# then ONE 7-robot sector_division run on the depot from the assembled column, recorded.
#   bash eval/division_go.sh [name] [time_limit_sim_s=300]
# Environment:
#   WATCH=1   Gazebo and RViz open live + desktop recording (eval/bands_watched.sh). Default 0: headless (faster,
#             less CPU); the video is made afterwards from the run's video_bag (eval/make_video.sh, 3 min long).
#   RTF=0.2   real-time factor (default 0.2 since 2026-12-21 evening: every 7-robot run of 2026-12-21 at 0.2 passed the
#             TF-lag check, wall/sim about 5.6). A run is only valid if its TF-lag check passes (printed at the end);
#             if it fails, repeat with RTF=0.1 (wall time doubles).
#   VIDEO=0   no video (quicker test). Default 1.
#   TESTS=0   do not run the offline tests first. Default 1.
# At the end: the collective map (collective_map.pgm/.yaml/.png in the run folder) and the checklist that prints
# PART DONE or NOT DONE (eval/final_map.py).
# Stops early: build or test failure; the world does not load within 120 s (r4 2026-12-20 waited 10 min for a Gazebo
# server that never answered). Kind: FUNCTIONAL CHECK, not a measurement.
# ./langrobot explore calls this script with checked values.
set -u
NAME=${1:-n7_depot_assembled08_secdiv_v0.45_rtf${RTF:-0.1}_$(date +%H%M)}
LIMIT=${2:-300}
# Any world, start formation, team size and sensor (the launch arguments of the same names):
#   WORLD=warehouse LAYOUT=formation N=3 SENSOR=rgbd bash eval/division_go.sh name 900
#   LAYOUT='formation:wedge:0.9@6,4,0' = catalogue formation, spacing [m], leader at x, y [m], yaw [deg]
WORLD=${WORLD:-depot} N=${N:-7} SENSOR=${SENSOR:-lidar}
LAYOUT=${LAYOUT:-assembled_column_08}
# real-time factor: 0.2 is the highest that passed the TF-lag check with 7 robots on the 8-core machine; fewer robots
# load it less. The TF-lag check still decides every run.
[ -n "${RTF:-}" ] || { if [ "$N" -le 2 ]; then RTF=0.6; elif [ "$N" -le 4 ]; then RTF=0.35; else RTF=0.2; fi; }
WATCH=${WATCH:-0}
VIDEO=${VIDEO:-1}   # 0: no video bag and no video (a quicker test: about 6 min less, less CPU during the run)
PKG=$(cd "$(dirname "$0")/.." && pwd)
source "$PKG/../langrobot_bringup/scripts/env.sh"
case $WORLD in factory) WORLD_SDF=$PKG/../langrobot_bringup/worlds/factory.sdf;; */*|*.sdf) WORLD_SDF=$WORLD;; *) WORLD_SDF=$PKG/worlds/$WORLD.sdf;; esac
[ -f "$WORLD_SDF" ] || { echo "no world file $WORLD_SDF" >&2; exit 2; }
langrobot_source --no-install || exit 1

echo "== 1/4 build"
( cd "$LANGROBOT_ROOT" && colcon build --base-paths src --packages-select langrobot_mapscale ) || { echo "BUILD FAILED" >&2; exit 1; }
langrobot_source || exit 1

if [ "${TESTS:-1}" = 1 ]; then
  echo "== 2/4 offline tests"
  bash "$PKG/eval/test_fast.sh" || { echo "TESTS FAILED: no run started" >&2; exit 1; }
else
  echo "== 2/4 offline tests: left out (./langrobot explore --with-tests runs them)"
fi

echo "== 3/4 world loads? (max 120 s)"
timeout 120 ign gazebo -s -r --iterations 200 "$WORLD_SDF" >/dev/null 2>&1; OK=$?
pkill -f "ign gazebo -s -r --iterations 200" 2>/dev/null; sleep 3     # no stray server for the run's preflight
[ "$OK" = 0 ] || { echo "WORLD DID NOT LOAD in 120 s (Gazebo / Fuel lookup). No run started." >&2; exit 1; }

COMMON="world:=$WORLD layout:=$LAYOUT sensor:=$SENSOR strategy:=sector_division planning_map:=true clear_no_return:=true \
abort_blacklists_frontier:=true blacklist_expiry_s:=120.0 boot_mode:=scan_limited real_time_factor:=$RTF \
slam_profile:=light nav_speed:=0.45 stop_rule:=completion"
# ARGS="div_max_helpers:=1 ...": extra launch arguments for this run (one variable per comparison, CLAUDE.md 5)
COMMON="$COMMON ${ARGS:-}"
ROOT=$LANGROBOT_RUNS/$(date +%Y%m%d)/sector_division
RUN=$ROOT/$NAME
echo "== 4/4 $N-robot run $NAME, world $WORLD, start $LAYOUT, sensor $SENSOR, RTF $RTF, $([ "$WATCH" = 1 ] && echo 'watched live' || echo headless)"
if [ "$WATCH" = 1 ]; then
  STRATEGY=sector_division N=$N WORLD=$WORLD LAYOUT=$LAYOUT ALLOW_LAYOUT_PROBLEMS=1 \
    EXTRA="nav_speed:=0.45 stop_rule:=completion ${ARGS:-}" bash "$PKG/eval/bands_watched.sh" "$NAME" "$RTF" "$LIMIT"
else
  [ -e "$RUN" ] && { echo "$RUN exists; runs are never overwritten" >&2; exit 2; }
  mkdir -p "$ROOT"
  # shellcheck disable=SC2086
  HEADLESS=1 SAVE_MAPS=1 ALLOW_LAYOUT_PROBLEMS=1 bash "$PKG/eval/sequence.sh" "$ROOT" "$NAME" \
    bash "$PKG/eval/rviz_check.sh" "$RUN" "$N" "$LIMIT" $COMMON $([ "$VIDEO" = 1 ] && echo "video_bag:=$RUN/video_bag")
  grep -q "end $NAME exit 0" "$ROOT/sequence.log" || { echo "run did not exit 0; see $ROOT/sequence.log" >&2; exit 1; }
  [ "$VIDEO" = 1 ] && [ -d "$RUN/video_bag" ] && bash "$PKG/eval/make_video.sh" "$RUN" sector_division_n7.mp4 180
fi
echo "== result: $RUN"
for f in tf_lag.txt allocator.json; do [ -f "$RUN/$f" ] && { echo "--- $f"; head -c 1500 "$RUN/$f"; echo; }; done
grep -h -i "coverage\|explored" "$RUN/meta.txt" 2>/dev/null | head -5
# leader orders (2026-12-21): goals inside / outside the robot's region, visit orders, % of time in own region
[ -f "$RUN/allocator.json" ] && python3 - "$RUN/allocator.json" <<'PY'
import json, sys
a = json.load(open(sys.argv[1]))
print(f"--- leader orders: goals inside region {a.get('goals_inside_region')}, outside {a.get('goals_outside_region')}; "
      f"visit orders {a.get('visit_grants')} {a.get('visit_results')}")
sw = [x for x in a.get('sector_switches', []) if x.get('robot')]
helper = [x for x in sw if x.get('helper')]
print(f"--- helper of the leader: {helper[0]['robot'] + ' at ' + str(helper[0]['t']) + ' s' if helper else 'none'}; "
      f"other region switches: {[(x['robot'], x['why']) for x in sw if not x.get('helper')]}")
print(f"--- regions done: {[(x['region'], x['t'], x.get('done_by')) for x in a.get('regions_done', [])]}; "
      f"frontier skipped (no spot inside), robot-ticks: {a.get('frontiers_skipped_no_spot_inside', 0)}")
for r, c in sorted((a.get('region_compliance') or {}).items()):
    print(f"    {r}: {c['pct_in_own_region']} % of the time in its own region "
          f"(inside {c['inside']}, outside {c['outside']}, in transit {c['transit']} ticks = "
          f"{c.get('pct_transit')} %)")
PY
# the collective map of all robots' LiDAR and the "part done" checklist (owner 2026-12-21 evening)
python3 "$PKG/eval/final_map.py" "$RUN"; done_rc=$?
# pictures:=true: the data set for a 2D-to-3D model, with its checks (report.json)
if [ -d "$RUN/pictures" ]; then
  echo "== pictures: data set and checks (some minutes)"
  nice -n 10 python3 "$PKG/eval/pictures_dataset.py" "$RUN" > "$RUN/pictures.log" 2>&1 || echo "the data set could not be made, see $RUN/pictures.log" >&2
  tail -n 60 "$RUN/pictures.log"
fi
exit $done_rc
