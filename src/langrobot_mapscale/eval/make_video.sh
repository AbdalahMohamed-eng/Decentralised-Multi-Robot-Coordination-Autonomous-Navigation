#!/usr/bin/env bash
# EVAL ONLY: video of a finished run from its bag, without loading the run itself.
#   make_video.sh <run_dir> <out_name.mp4> [target_video_s=180]
# Replays <run_dir>/video_bag (launch argument video_bag), driven by the bag's own recorded /clock, into RViz (rviz/sector.rviz, or rviz/bands.rviz
# when the run's manifest says strategy bands; sim time), captures
# the RViz window every STEP sim seconds with eval/video_capture.py (X11, as eval/rviz_shot.sh), then composes RViz |
# overhead camera with captions (eval/video_compose.py). STEP and FPS are chosen so the video lasts about
# target_video_s (2-4 min); the replay rate is kept low enough for the window capture to keep up.
# Needs the desktop (DISPLAY) and the one-simulation lock is NOT taken: run it when no simulation is running.
set -u
RUN=$1 NAME=$2 TARGET=${3:-180}
PKG=$(cd "$(dirname "$0")/.." && pwd)
TAG=${NAME%.mp4}
BAG=$RUN/video_bag FR=$RUN/video_frames_$TAG LOG=$RUN/video_$TAG   # per video: an earlier attempt is never overwritten
[ -d "$BAG" ] || { echo "no bag $BAG" >&2; exit 2; }
[ -e "$RUN/$NAME" ] && { echo "$RUN/$NAME exists; never overwritten" >&2; exit 2; }
[ -e "$FR" ] && { echo "$FR exists; never overwritten" >&2; exit 2; }
set +u; source /opt/ros/humble/setup.bash; source "$HOME/ackermann_ws/install/setup.bash"
source "$HOME/ackermann_ws/mapscale_dev/ws/install/setup.bash"; set -u
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-78} ROS_LOCALHOST_ONLY=1 DISPLAY=${DISPLAY:-:0}
SIM=$(python3 -c 'import json,sys; d=json.load(open(sys.argv[1])); print(d["t_end"] - d["t_start"])' "$RUN/run.json")
FPS=5
STEP=$(python3 -c "print(max(0.5, round($SIM / ($TARGET * $FPS), 2)))")
RATE=$(python3 -c "print(max(0.25, min(4.0, round($STEP / 0.6, 2))))")    # about 0.6 s wall per window capture
echo "sim $SIM s -> capture every $STEP sim s, $FPS fps, replay rate $RATE" | tee "$LOG.log"
mkdir -p "$FR"
RVIZ=$(python3 -c 'import json,sys; d=json.load(open(sys.argv[1])); s=json.dumps(d); print("bands" if "\"strategy\": \"bands\"" in s else "division" if "\"strategy\": \"sector_division\"" in s else "sector")' "$RUN/manifest.json")
echo "rviz config: rviz/$RVIZ.rviz" | tee -a "$LOG.log"
rviz2 -d "$PKG/rviz/$RVIZ.rviz" --ros-args -p use_sim_time:=true > "$LOG.rviz.log" 2>&1 & V=$!
sleep 8
python3 "$PKG/eval/video_capture.py" "$FR" "$STEP" --ros-args -p use_sim_time:=true > "$LOG.capture.log" 2>&1 & C=$!
sleep 2
# No --clock: the bag already holds the run's /clock (100 Hz). A second clock from the player made sim time jump
# back and forth: RViz reset itself 1386 times in the frontfix replay (2026-12-21) and never kept the map.
ros2 bag play "$BAG" --rate "$RATE" >> "$LOG.log" 2>&1
sleep 3
kill -INT $C $V 2>/dev/null; wait $C $V 2>/dev/null
python3 "$PKG/eval/video_compose.py" "$RUN" "$FR" "$RUN/$NAME" "$FPS" | tee -a "$LOG.log"
