#!/usr/bin/env bash
# Plays a finished run in RViz, without Gazebo: map, robots, goals, plans, photo places.   replay.sh <run_dir> [speed=1]
# <run_dir>/replay_bag is recorded by eval/rviz_check.sh. The recording holds the clock of the run: no --clock here (two clocks reset RViz all the time).
# speed 1: as fast as the mission itself. The recorder stamps with the clock of the computer, on which a run takes 5 to 8 times as long (n7_fact_dc4: 7.8).
# HEADLESS=1: without the window (test). Ends with the recording or when the window is closed.
set -u
RUN=$1 RATE=${2:-1} PKG=$(cd "$(dirname "$0")/.." && pwd)
[ -d "$RUN/replay_bag" ] || { echo "no recording $RUN/replay_bag (runs before 2026-12-26 have none)" >&2; exit 2; }
source "$PKG/../langrobot_bringup/scripts/env.sh"
langrobot_source || exit 1
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-78} ROS_LOCALHOST_ONLY=1 DISPLAY=${DISPLAY:-:0}
P=()
trap 'kill "${P[@]}" 2>/dev/null; wait 2>/dev/null; rm -f "${VIEW:-}"' EXIT
N=$(python3 -c 'import json, sys; print(len(json.load(open(sys.argv[1]))["robots"]))' "$RUN/run.json" 2>/dev/null || echo 7)
RATE=$(python3 -c 'import json, sys; r = json.load(open(sys.argv[1])); print(round(float(sys.argv[2]) * r["wall_elapsed_s"] / (r["t_end"] - r["t_start"]), 2))' \
       "$RUN/run.json" "$RATE" 2>/dev/null) || { echo "$RUN/run.json does not say how long the run took: played as recorded" >&2; RATE=${2:-1}; }
PYTHONPATH="$PKG/langrobot_mapscale:${PYTHONPATH:-}" python3 "$PKG/eval/video_feed.py" --ros-args -p n_robots:="$N" & P+=($!)      # arrows and names of the robots
if [ "${HEADLESS:-0}" = 0 ]; then
  VIEW=$(mktemp --suffix=.rviz)                                                                    # the view on the whole hall, wherever its zero point is
  python3 - "$PKG/rviz/division.rviz" "$RUN/maps.npz" "$VIEW" <<'PY' || cp "$PKG/rviz/division.rviz" "$VIEW"
import sys

import numpy as np
import yaml

view, z = yaml.safe_load(open(sys.argv[1])), np.load(sys.argv[2])
(res, x0, y0), (r, c) = map(float, z['merged_info']), np.nonzero(z['merged'] >= 0)
now, wide, high = view['Visualization Manager']['Views']['Current'], np.ptp(c) * res + 3.0, np.ptp(r) * res + 3.0
now['X'], now['Y'] = float(x0 + (c.min() + c.max()) / 2 * res), float(y0 + (r.min() + r.max()) / 2 * res)
now['Scale'] = float(min(900 / wide, 590 / high))                   # [pixels per m] the picture beside the list, in a window of 1300 x 700
yaml.safe_dump(view, open(sys.argv[3], 'w'))
PY
  # all recorded messages are in the frame map, but no frames are recorded: without one RViz says "Global Status: No tf data" (owner 2026-12-27)
  "$(ros2 pkg prefix tf2_ros)/lib/tf2_ros/static_transform_publisher" --frame-id map --child-frame-id replay > /dev/null & P+=($!)
  rviz2 -d "$VIEW" --ros-args -p use_sim_time:=true > /dev/null 2>&1 & V=$!; P+=($V)
  sleep 6                                                                                                                      # until the window listens
fi
ros2 bag play "$RUN/replay_bag" --rate "$RATE" < /dev/null & B=$!; P+=($B)
while kill -0 "$B" 2>/dev/null; do [ -n "${V:-}" ] && ! kill -0 "$V" 2>/dev/null && exit 0; sleep 1; done
[ -n "${V:-}" ] && { echo "end of the recording; close the RViz window to finish"; wait "$V"; }
exit 0
