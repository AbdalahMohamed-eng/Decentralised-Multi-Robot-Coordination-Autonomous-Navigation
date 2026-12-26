#!/usr/bin/env bash
# Functional check with RViz on the desktop (NOT a measured run: not isolated in a network namespace, RViz running).
#   rviz_check.sh <out_dir> <n> <time_limit_sim_s> [launch args...]     (world:=<name> layout:=... seed:=... etc.)
# HEADLESS=1: no RViz (rviz:=false) and no screenshots; the metric recorder (record.py) still runs.
# real_time_factor:=<f> (launch argument) paces Gazebo; recorded in the manifest and in physics.txt.
# SAVE_MAPS=1: after the stop, nav2 map_saver writes the merged map and each robot's map (pgm + yaml) to <out>/maps.
# ALLOW_LAYOUT_PROBLEMS=1: start although check_layout reports problems (owner's decision for one run; the manifest
# records the problems and check_layout_overridden). GUI=1: Gazebo GUI on screen (gui:=true; a watched run, not a measurement). strategy:=bands: RViz uses rviz/bands.rviz
# (strategy:=sector_division: rviz/division.rviz) unless rviz_config:=... is given.
# BANDWIDTH=1: the recorder also measures bytes per topic. Screenshots of RViz: rviz_<sim s>.png every SHOT_S sim s
# after the team start (default 120) and rviz_end.png.
# Holds /tmp/langrobot_validation.lock for the whole run (one simulation at a time). Writes the manifest, records
# (record.py: estimate.csv, truth.csv, maps), captures node list / topic rates once the team has started, waits for the
# stop condition, then shuts down and runs check_claims.py and score.py.
set -u
OUT=$1 N=$2 LIMIT=$3; shift 3
PKG=$(cd "$(dirname "$0")/.." && pwd); REPO=$(dirname "$PKG")
source "$PKG/../langrobot_bringup/scripts/env.sh"
[ -e "$OUT" ] && { echo "$OUT exists; runs are never overwritten" >&2; exit 2; }
PRE=$(bash "$PKG/eval/preflight.sh") || { echo "$PRE" >&2; exit 3; }     # no earlier sim / ROS, load back to normal
mkdir -p "$OUT"
echo "wall_s,pid,cpu_s,rss_kb,script,ns" > "$OUT/proc_cpu.csv"
exec 9>"$LANGROBOT_LOCK"
flock -n 9 || { echo "another validation simulation is running" >&2; exit 3; }
# config/dds_one_computer.xml keeps the messages on this computer, as ROS_LOCALHOST_ONLY=1 does; with that variable set the ROS layer would add its own shared
# memory with the standard values
export FASTRTPS_DEFAULT_PROFILES_FILE=$PKG/config/dds_one_computer.xml ROS_LOCALHOST_ONLY=0
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77} IGN_IP=127.0.0.1 ROS_LOG_DIR=$OUT/ros_log PYTHONUNBUFFERED=1
langrobot_source || exit 1
get() { local k=$1 d=${!#}; shift; for a in "$@"; do case $a in $k:=*) echo "${a#*:=}"; return;; esac; done; echo "$d"; }
WN=$(get world "$@" factory)
case $WN in factory) WORLD=$REPO/langrobot_bringup/worlds/factory.sdf;; */*|*.sdf) WORLD=$WN;; *) WORLD=$PKG/worlds/$WN.sdf;; esac
[ -f "$WORLD" ] || { echo "no world file $WORLD" >&2; exit 2; }
ARGS=(); for a in "$@"; do case $a in world:=*) ;; *) ARGS+=("$a");; esac; done; ARGS+=("world:=$WORLD")
CR=$(get claim_radius "$@" 3.0); GW=$(get gain_weight "$@" 0.1); GD=$(get gain_discount "$@" false)
RS=$(get release_stale_claims "$@" false); ST=$(get stale_ticks "$@" 3); AB=$(get abort_blacklists_frontier "$@" false); BE=$(get blacklist_expiry_s "$@" 0.0)
python3 "$PKG/eval/manifest.py" "$OUT" "$N" --world "$WORLD" --time-limit "$LIMIT" --claim-radius "$CR" \
  --gain-weight "$GW" --gain-discount "$GD" --release-stale-claims "$RS" --stale-ticks "$ST" --abort-blacklists-frontier "$AB" --blacklist-expiry-s "$BE" --boot-mode "$(get boot_mode "$@" fixed_2m)" \
  --odometry "$(get odometry "$@" wheel_gyro)" --wall-heading "$(get wall_heading "$@" true)" \
  --sensor "$(get sensor "$@" lidar)" --nav-team-map "$(get nav_team_map "$@" auto)" \
  --layout "$(get layout "$@" row_default)" --seed "$(get seed "$@" 0)" \
  --start-jitter-xy "$(get start_jitter_xy "$@" 0.0)" --start-jitter-yaw "$(get start_jitter_yaw "$@" 0.0)" \
  --stop-rule "$(get stop_rule "$@" plateau)" --completion-ticks "$(get completion_ticks "$@" 30)" \
  --nav-allow-unknown "$(get nav_allow_unknown "$@" false)" --planning-map "$(get planning_map "$@" false)" \
  --clear-no-return "$(get clear_no_return "$@" false)" \
  --diagnostic-fixed-canvas="$(get diagnostic_fixed_canvas "$@" '')" \
  --real-time-factor="$(get real_time_factor "$@" '')" --headless "${HEADLESS:-0}" \
  --video-camera-hfov "$(get video_camera_hfov "$@" 1.0)" \
  --slam-profile="$(get slam_profile "$@" '')" --strategy "$(get strategy "$@" coop)" --sector-done "$(get sector_done "$@" help)" \
  --sector-done-ticks "$(get sector_done_ticks "$@" 10)" --formation-leader-slot "$(get formation_leader_slot "$@" 0)" \
  --sector-bias-m "$(get sector_bias_m "$@" 20.0)" --sector-fade-s "$(get sector_fade_s "$@" 120.0)" \
  --band-step-m "$(get band_step_m "$@" 8.0)" --band-min-advance-m "$(get band_min_advance_m "$@" 1.0)" \
  --band-advance-timeout-s "$(get band_advance_timeout_s "$@" 60.0)" --band-pair-right "$(get band_pair_right "$@" higher)" \
  --band-train-gap-m "$(get band_train_gap_m "$@" 3.0)" --nav-speed "$(get nav_speed "$@" 0.3)" \
  --div-direction "$(get div_direction "$@" vertical)" --div-pair-right "$(get div_pair_right "$@" higher)" --div-rear-report-timeout-s "$(get div_rear_report_timeout_s "$@" 90.0)" \
  --div-max-redivisions "$(get div_max_redivisions "$@" 1)" --div-redivide-min-change-m "$(get div_redivide_min_change_m "$@" 1.0)" \
  --div-lateral-report-max-m "$(get div_lateral_report_max_m "$@" 11.5)" --measure-timeout-s "$(get measure_timeout_s "$@" 150.0)" \
  --measure-max-run-m "$(get measure_max_run_m "$@" 30.0)" --measure-max-step-m "$(get measure_max_step_m "$@" 12.0)" \
  --measure-min-step-m "$(get measure_min_step_m "$@" 1.0)" --measure-goal-margin-m "$(get measure_goal_margin_m "$@" 1.0)" \
  --nav-reverse "$(get nav_reverse "$@" auto)" --pictures "$(get pictures "$@" false)" --picture-step-m "$(get picture_step_m "$@" 0.3)" --picture-turn-deg "$(get picture_turn_deg "$@" 15.0)" \
  --picture-rule "$(get picture_rule "$@" all)" --view-near-m "$(get view_near_m "$@" 0.0)" \
  --view-round "$(get view_round "$@" true)" --view-time-s "$(get view_time_s "$@" 900.0)" \
  --extent-rate-hz "$(get extent_rate_hz "$@" 1.0)" \
  --div-follow-clear-m "$(get div_follow_clear_m "$@" 3.0)" --div-depart-timeout-s "$(get div_depart_timeout_s "$@" 150.0)" \
  --div-reverse-hold-s "$(get div_reverse_hold_s "$@" 3.0)" --div-done-unknown-frac "$(get div_done_unknown_frac "$@" 0.20)" \
  --div-stall-ticks "$(get div_stall_ticks "$@" 30)" --div-make-way-m "$(get div_make_way_m "$@" 3.0)" \
  --div-max-helpers "$(get div_max_helpers "$@" 2)" --div-share-min-m2 "$(get div_share_min_m2 "$@" 10.0)" \
  --div-done-stalled-unknown-m2 "$(get div_done_stalled_unknown_m2 "$@" 0.0)" \
  --div-goal-in-region "$(get div_goal_in_region "$@" true)" \
  --div-goal-region-margin-m "$(get div_goal_region_margin_m "$@" 0.5)" --div-visit-tries "$(get div_visit_tries "$@" 2)" \
  --div-goal-strict "$(get div_goal_strict "$@" true)" --div-help-mode "$(get div_help_mode "$@" share)" \
  --div-done-after-stalls "$(get div_done_after_stalls "$@" 2)" --div-done-rule "$(get div_done_rule "$@" frontiers)" \
  --div-inside-view-m "$(get div_inside_view_m "$@" 11.0)" \
  --div-rear-keep-clear-m "$(get div_rear_keep_clear_m "$@" 1.5)" \
  --gui "${GUI:-0}" --allow-layout-problems "${ALLOW_LAYOUT_PROBLEMS:-0}" || exit 2
RV=true; [ "${HEADLESS:-0}" = 1 ] && RV=false
GZ=false; [ "${GUI:-0}" = 1 ] && GZ=true
if [ "$(get strategy "$@" coop)" = bands ] && [ -z "$(get rviz_config "$@" '')" ]; then ARGS+=("rviz_config:=$PKG/rviz/bands.rviz"); fi
if [ "$(get strategy "$@" coop)" = sector_division ] && [ -z "$(get rviz_config "$@" '')" ]; then ARGS+=("rviz_config:=$PKG/rviz/division.rviz"); fi
{ echo "kind: FUNCTIONAL CHECK with RViz (not isolated, not a measurement)"; echo "date: $(date -Is)"
  echo "launch: mapscale.launch.py n:=$N time_limit:=$LIMIT rviz:=$RV gui:=$GZ out_dir:=$OUT ${ARGS[*]}"
  echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION FASTRTPS_DEFAULT_PROFILES_FILE=$FASTRTPS_DEFAULT_PROFILES_FILE"; uptime; echo "$PRE"; } > "$OUT/meta.txt"
# the helper service of the ros2 commands outlives a run and keeps a message box whose number a program of this run may own (dds_numbers.py)
timeout 15 ros2 daemon stop > /dev/null 2>&1
# SPLIT=1: the start-up of physical robots, one launch per computer (eval/launch_split.sh)
CMD=(ros2 launch langrobot_mapscale mapscale.launch.py n:=$N)
[ "${SPLIT:-0}" = 1 ] && { CMD=(bash "$PKG/eval/launch_split.sh" "$N"); echo "start-up: SPLIT (gazebo, station, one launch per robot) CAMERA_DRIVER=${CAMERA_DRIVER:-0}" >> "$OUT/meta.txt"; }
setsid "${CMD[@]}" time_limit:=$LIMIT rviz:=$RV gui:=$GZ out_dir:=$OUT "${ARGS[@]}" \
  > "$OUT/launch.log" 2>&1 & L=$!
# DEV_BAG=1: also records odometry, gyro, scans and the true poses, to replay the camera robots' odometry offline (eval/heading_replay.py)
# bash starts background jobs with SIGINT ignored; the recorder needs it to close its files
BAGS=()
bag() { python3 -c 'import os,signal,sys; signal.signal(signal.SIGINT, signal.SIG_DFL); os.execvp(sys.argv[1], sys.argv[1:])' \
          ros2 bag record -o "$OUT/$1" "${@:2}" > "$OUT/$1.log" 2>&1 & BAGS+=($!); }
# REPLAY_BAG=0: without the recording for ./langrobot replay (eval/replay.sh). What rviz/division.rviz shows, no scans, no pictures; one program more, no camera
if [ "${REPLAY_BAG:-1}" = 1 ]; then
  T=(/clock /map /team/pose /team/division_markers /team/claim_markers /team/frontier_markers /team/view_markers)
  for i in $(seq 1 "$N"); do T+=("/robot$i/plan" "/robot$i/local_costmap/published_footprint"); done
  bag replay_bag --compression-mode file --compression-format zstd "${T[@]}"
fi
if [ "${DEV_BAG:-0}" = 1 ]; then
  T=(/clock /tf /tf_static /eval/ground_truth); for i in $(seq 1 "$N"); do T+=(/robot$i/odom /robot$i/imu_broadcaster/imu /robot$i/scan /robot$i/scan_filtered); done
  bag dev_bag "${T[@]}"
fi
python3 -u "$PKG/eval/record.py" "$OUT" "$N" $([ "${BANDWIDTH:-0}" = 1 ] && echo --bandwidth) > "$OUT/record.log" 2>&1 & R=$!
# FAIL="robot4 60" (or robot4@60): kill every process of robot4 60 s after the team start (eval/inject_failure.py)
# shellcheck disable=SC2086
[ -n "${FAIL:-}" ] && { echo "injected failure: $FAIL" >> "$OUT/meta.txt"; python3 "$PKG/eval/inject_failure.py" "$OUT" ${FAIL/@/ } & }
SHOT_S=${SHOT_S:-120} next_shot=$SHOT_S
field() { python3 -c 'import json,sys; v=json.load(open(sys.argv[1])).get(sys.argv[2]); sys.exit(v in (None, ""))' "$OUT/run.json" "$1" 2>/dev/null; }
# gz_ros2_control asks for the description of a robot once and waits for ever. robot_state_publisher drops the answer when it has not found the asker's
# connection within 0.1 s: 4 of about 70 starts until 2026-12-25, always robot1, and nothing else ever wrote this line
lost_answer() { grep -q 'failed to send response to /robot[0-9]*/robot_state_publisher/get_parameters' "$1" 2>/dev/null; }
# Fast DDS deleted the message box of a program that is running: it hears nothing any more (n7_fact_dc2 2026-12-25: the allocator). All 6 runs with
# this line were lost, none of about 95 others has it (langrobot_mapscale/dds_numbers.py)
lost_box() { grep -q 'Failed init_port fastrtps_port' "$1" 2>/dev/null; }
# nobody got a job although the mission has been running for $2 s. In 44 runs the first job came after 20 s at the latest
no_job() { python3 -c 'import json,sys
d = json.load(open(sys.argv[1]))
sys.exit(not (d["t_start"] is not None and d["t_end"] - d["t_start"] > float(sys.argv[2]) and not d["messages_published"]["assign"]))' "$1/run.json" "$2" 2>/dev/null; }
start=$SECONDS audited=0 rc=0
while ! field result; do
  el=$((SECONDS - start))
  if ! kill -0 $L 2>/dev/null; then echo "the launch ended by itself, see launch.log" | tee -a "$OUT/meta.txt"; rc=5; break; fi
  # a healthy start takes at most 187 s wall (25 runs of 2026-12-22); n7_rel_r15 stood still for ever: gz_ros2_control lost the answer to
  # its request for robot1's description and blocked Gazebo. sequence.sh starts the run again on exit status 4. Longer than that, because a robot whose
  # SLAM does not start is helped first (slam_guard.py, up to 120 s wall) and after start_timeout_s (60 s simulated, about 430 s wall) the others start
  if ! field t_start && lost_answer "$OUT/launch.log"; then
    echo "team never started: the description of a robot got lost on its way, Gazebo waits for it for ever" | tee -a "$OUT/meta.txt"; rc=4; break; fi
  if ! field t_start && lost_box "$OUT/launch.log"; then
    echo "team never started: a program lost its message box (Failed init_port in launch.log)" | tee -a "$OUT/meta.txt"; rc=4; break; fi
  if no_job "$OUT" "${JOB_WAIT_S:-60}"; then
    echo "team never started: no robot got a job in the first ${JOB_WAIT_S:-60} s of the mission" | tee -a "$OUT/meta.txt"; rc=4; break; fi
  if ! field t_start && [ $el -gt "${START_WAIT_S:-900}" ]; then echo "team never started" | tee -a "$OUT/meta.txt"; rc=4; break; fi
  # truth.csv is written at every step of the simulated clock from the first second on: when it stands, the start is lost, no need to wait longer
  if ! field t_start && [ "$(wc -l 2>/dev/null < "$OUT/truth.csv" || echo 0)" -gt 1 ] && [ $(($(date +%s) - $(stat -c %Y "$OUT/truth.csv"))) -gt "${CLOCK_WAIT_S:-90}" ]; then
    echo "team never started: the simulated clock no longer arrives" | tee -a "$OUT/meta.txt"; rc=4; break; fi
  if [ $el -gt 14400 ]; then echo "wall timeout" | tee -a "$OUT/meta.txt"; rc=1; break; fi
  if [ $audited = 0 ] && field t_start; then
    sleep 30
    { echo "### $(date -Is) ros2 node list"; timeout 60 ros2 node list
      echo "### ros2 param get /frontier_allocator (allocation)"
      for p in claim_radius gain_weight gain_discount release_stale_claims stale_ticks abort_blacklists_frontier blacklist_expiry_s use_sim_time; do
        echo -n "$p: "; timeout 20 ros2 param get /frontier_allocator $p; done
      echo "### ros2 param get (foundations)"
      for p in start_poses; do echo -n "/map_merger $p: "; timeout 20 ros2 param get /map_merger $p; done
      for p in stop_rule completion_ticks; do echo -n "/team_coordinator $p: "; timeout 20 ros2 param get /team_coordinator $p; done
      for i in $(seq 1 $N); do echo -n "/robot$i/team_awareness spawn_pose: "; timeout 20 ros2 param get /robot$i/team_awareness spawn_pose; done
      echo -n "/map_merger planning_map: "; timeout 20 ros2 param get /map_merger planning_map
      echo -n "/map_merger clear_no_return: "; timeout 20 ros2 param get /map_merger clear_no_return
      echo -n "/frontier_allocator planning_map: "; timeout 20 ros2 param get /frontier_allocator planning_map
      for i in $(seq 1 $N); do echo -n "/robot$i mapping_explorer map_topic: "; timeout 20 ros2 param get /robot$i/mapping_explorer map_topic
        echo -n "/robot$i mapping_explorer boot_mode: "; timeout 20 ros2 param get /robot$i/mapping_explorer boot_mode
        echo -n "/robot$i static_layer.map_topic: "; timeout 20 ros2 param get /robot$i/global_costmap/global_costmap static_layer.map_topic; done
      for t in /map /map_planning /team/pose /team/claim_markers /team/allocator_status /robot1/scan_filtered /clock; do
        echo "### ros2 topic hz $t"; timeout 12 ros2 topic hz "$t" 2>&1 | tail -3; done
      echo "### ros2 topic echo --once /team/allocator_status"; timeout 10 ros2 topic echo --once /team/allocator_status
      for i in $(seq 1 $N); do echo "### TF: map -> robot$i/map (spawn), map -> robot$i/base_footprint"
        timeout 10 ros2 run tf2_ros tf2_echo map robot$i/map 2>&1 | sed -n 2,4p
        timeout 10 ros2 run tf2_ros tf2_echo map robot$i/base_footprint 2>&1 | sed -n 2,4p; done
    } > "$OUT/evidence.txt" 2>&1
    audited=1
  fi
  # per-process cumulative CPU time of the team / interrobot / measurement Python nodes (rates = differences)
  ps -eo pid=,times=,rss=,args= | grep -E 'explorer.py|allocator.py|coordinator.py|merger.py|team_awareness.py|separation_guard.py|reservation.py|record.py|band_leader.py' \
    | grep -v grep | awk -v t="$SECONDS" '{printf "%s,%s,%s,%s,", t, $1, $2, $3; for (i = 5; i <= NF; i++) if ($i ~ /\.py$/) {printf "%s", $i; break}; for (i = 5; i <= NF; i++) if ($i ~ /^__ns:=/) printf ",%s", substr($i, 7); printf "\n"}' >> "$OUT/proc_cpu.csv"
  simt=$(python3 -c 'import json,sys; d=json.load(open(sys.argv[1])); print(int(d["t_end"] - d["t_start"]) if d["t_start"] else -1)' "$OUT/run.json" 2>/dev/null || echo -1)
  if [ "$RV" = true ] && [ "$simt" -ge "$next_shot" ]; then bash "$PKG/eval/rviz_shot.sh" "$OUT/rviz_$(printf %05d "$simt").png" >> "$OUT/meta.txt" 2>&1; next_shot=$((next_shot + SHOT_S)); fi
  echo "$el s wall: sim since start $simt"
  sleep 20
done
sleep 10
[ "$RV" = true ] && bash "$PKG/eval/rviz_shot.sh" "$OUT/rviz_end.png" >> "$OUT/meta.txt" 2>&1
# SAVE_MAPS=1: after the stop, while the simulation is still up, save the merged map and every robot's own map with
# nav2 map_saver (pgm + yaml) into $OUT/maps (first-observer PNG: division.png from score.py)
if [ "${SAVE_MAPS:-0}" = 1 ] && [ $rc != 4 ]; then       # 4: nothing has started, there is no map; the tries would take 7 minutes
  mkdir -p "$OUT/maps"
  for t in /map $(for i in $(seq 1 $N); do echo /robot$i/map; done); do
    f=$OUT/maps/$(echo "${t#/}" | tr / _)
    # save_map_timeout: the default 2 s was too short at real_time_factor 0.2 (rearfix run 2026-12-21: "Failed to
    # spin map subscription" for robots 4/6/7, the others took 1.1-1.7 s); 10 s, and a second try
    ok=0
    for try_ in 1 2; do
      timeout 40 ros2 run nav2_map_server map_saver_cli -t "$t" -f "$f" --ros-args -p use_sim_time:=true \
        -p map_subscribe_transient_local:=true -p save_map_timeout:=10.0 >> "$OUT/maps/map_saver.log" 2>&1 && { ok=1; break; }
    done
    [ "$ok" = 1 ] || echo "map_saver failed for $t (2 tries)" >> "$OUT/meta.txt"
  done
fi
# the recorders pack and close their files; one that hangs must not stop the run from ending
[ ${#BAGS[@]} -gt 0 ] && kill -INT "${BAGS[@]}" 2>/dev/null
for p in "${BAGS[@]}"; do
  for _ in $(seq 1 90); do kill -0 "$p" 2>/dev/null || break; sleep 1; done
  kill -0 "$p" 2>/dev/null && { echo "a bag recorder did not close in 90 s: KILL" >> "$OUT/meta.txt"; kill -KILL "$p"; }
done
# the recorder saves the last map and closes. n7_pictures_real2 (2026-12-24): it hung like every other program of a start that never came to life, and the run
# waited for it for ever instead of starting again. Saving takes a few seconds
kill -INT $R; for _ in $(seq 1 90); do kill -0 $R 2>/dev/null || break; sleep 1; done
kill -0 $R 2>/dev/null && { echo "the recorder did not close in 90 s: KILL" >> "$OUT/meta.txt"; kill -KILL $R; }
wait $R 2>/dev/null
# the launch runs in its own process group (setsid): stop the whole group, Gazebo and RViz included
kill -INT -- -$L; for _ in $(seq 1 30); do kill -0 $L 2>/dev/null || break; sleep 1; done
kill -0 $L 2>/dev/null && { kill -TERM -- -$L; sleep 5; }
# a Gazebo that is blocked in its start-up ignores INT and TERM (n7_rel_r15 2026-12-22) and would hold up every later run; $L is this
# run's own process group
pgrep -g "$L" >/dev/null 2>&1 && { echo "processes of this run ignored INT and TERM: KILL" >> "$OUT/meta.txt"; kill -KILL -- -"$L" 2>/dev/null; sleep 2; }
pgrep -af "ign gazebo|gz sim" | grep -v pgrep >> "$OUT/meta.txt" && echo "(above: Gazebo processes still alive after shutdown)" >> "$OUT/meta.txt"
echo "sim finished rc=$rc $(date -Is)" >> "$OUT/meta.txt"
python3 "$PKG/eval/check_claims.py" "$OUT" > "$OUT/claims_check.txt" 2>&1
python3 "$PKG/eval/score.py" "$OUT" --world "$WORLD" > "$OUT/score.log" 2>&1
python3 "$PKG/eval/tf_lag.py" "$OUT" > "$OUT/tf_lag.txt" 2>&1
echo "done rc=$rc"
exit $rc
