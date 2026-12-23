#!/usr/bin/env bash
# Drive-through test of every narrow passage of a world in Gazebo with RViz (FUNCTIONAL CHECK, not a measurement).
#   drive_through.sh <log_root> [world] [planning_map] [clear_no_return]   (defaults: warehouse, false, false)
# One fresh simulation per passage (one robot, layout = the passage's start, explorer:=false), one at a time under
# /tmp/langrobot_validation.lock. Each run folder: manifest.json, meta.txt (node list, topic rates, TF), launch.log,
# drive_through.json (plan, track, checks), rviz_end.png. Never overwrites a run folder.
# NAV_SPEED=<m/s> (default 0.3): launch argument nav_speed (RPP desired_linear_vel), recorded in manifest and meta.
set -u
ROOT=$1 WN=${2:-warehouse} PLAN=${3:-false} NR=${4:-false} SPEED=${NAV_SPEED:-0.3}
PKG=$(cd "$(dirname "$0")/.." && pwd)
WORLD=$PKG/worlds/$WN.sdf
[ -f "$WORLD" ] || { echo "no world file $WORLD" >&2; exit 2; }
mkdir -p "$ROOT"
exec 9>/tmp/langrobot_validation.lock
flock -n 9 || { echo "another validation simulation is running" >&2; exit 3; }
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77} ROS_LOCALHOST_ONLY=1 IGN_IP=127.0.0.1 PYTHONUNBUFFERED=1
set +u; source /opt/ros/humble/setup.bash; source "$HOME/ackermann_ws/install/setup.bash"
source "$HOME/ackermann_ws/mapscale_dev/ws/install/setup.bash"; set -u
PASSAGES=$(python3 -c 'import sys, yaml; c = yaml.safe_load(open(sys.argv[1]))[sys.argv[2]]
for p in c.get("passages", []): print(p["name"], p["layout"])' "$PKG/config/worlds.yaml" "$WN")
fail=0
while read -r NAME LAYOUT; do
  [ -n "$NAME" ] || continue
  OUT=$ROOT/$NAME
  [ -e "$OUT" ] && { echo "$OUT exists; runs are never overwritten" >&2; fail=1; continue; }
  PRE=$(bash "$PKG/eval/preflight.sh") || { echo "$PRE" >&2; fail=1; break; }   # no earlier sim / ROS, load normal
  mkdir -p "$OUT"; export ROS_LOG_DIR=$OUT/ros_log
  python3 "$PKG/eval/manifest.py" "$OUT" 1 --world "$WORLD" --time-limit 0 --layout "$LAYOUT" --explorer false --planning-map "$PLAN" --clear-no-return "$NR" \
    --nav-speed "$SPEED" > /dev/null || { fail=1; continue; }
  { echo "kind: FUNCTIONAL CHECK, drive-through of passage $NAME (not isolated, not a measurement)"; echo "date: $(date -Is)"
    echo "launch: mapscale.launch.py n:=1 world:=$WORLD layout:=$LAYOUT explorer:=false planning_map:=$PLAN clear_no_return:=$NR nav_speed:=$SPEED rviz:=true gui:=false out_dir:=$OUT"
    echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID ROS_LOCALHOST_ONLY=1"; uptime; echo "$PRE"; } > "$OUT/meta.txt"
  setsid ros2 launch langrobot_mapscale mapscale.launch.py n:=1 world:="$WORLD" layout:="$LAYOUT" explorer:=false planning_map:="$PLAN" clear_no_return:="$NR" \
    nav_speed:="$SPEED" rviz:=true gui:=false out_dir:="$OUT" > "$OUT/launch.log" 2>&1 & L=$!
  python3 -u "$PKG/eval/drive_through.py" "$OUT" "$WN" "$NAME" > "$OUT/drive_through.log" 2>&1 & D=$!
  # evidence once Nav2 is up (the planner action server exists)
  for _ in $(seq 1 180); do ros2 node list --no-daemon 2>/dev/null | grep -q "^/robot1/planner_server$" && break; sleep 5; done
  { echo "### $(date -Is) ros2 node list"; timeout 60 ros2 node list
    echo "### ros2 action list"; timeout 30 ros2 action list
    echo -n "/robot1/team_awareness spawn_pose: "; timeout 20 ros2 param get /robot1/team_awareness spawn_pose
    echo -n "static_layer.map_topic: "; timeout 20 ros2 param get /robot1/global_costmap/global_costmap static_layer.map_topic
    for p in planning_map clear_no_return; do echo -n "/map_merger $p: "; timeout 20 ros2 param get /map_merger $p; done
    for t in /clock /robot1/scan_filtered /robot1/map /map /map_planning; do
      echo "### ros2 topic hz $t"; timeout 12 ros2 topic hz "$t" 2>&1 | tail -3; done
    echo "### TF map -> robot1/base_footprint"; timeout 10 ros2 run tf2_ros tf2_echo map robot1/base_footprint 2>&1 | sed -n 2,4p
  } >> "$OUT/meta.txt" 2>&1
  wait $D; rc=$?
  sleep 5
  bash "$PKG/eval/rviz_shot.sh" "$OUT/rviz_end.png" >> "$OUT/meta.txt" 2>&1
  echo "drive_through.py exit $rc; $(date -Is)" >> "$OUT/meta.txt"
  [ $rc = 0 ] || fail=1
  kill -INT -- -$L; for _ in $(seq 1 30); do kill -0 $L 2>/dev/null || break; sleep 1; done
  kill -0 $L 2>/dev/null && { kill -TERM -- -$L; sleep 5; }
  kill -0 $L 2>/dev/null && kill -KILL -- -$L
  sleep 5
done <<< "$PASSAGES"
exit $fail
