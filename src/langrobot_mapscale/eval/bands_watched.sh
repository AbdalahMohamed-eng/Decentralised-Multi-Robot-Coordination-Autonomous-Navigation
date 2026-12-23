#!/usr/bin/env bash
# strategy:=bands T3 (docs/PROMPT_band_division.md): ONE watched, recorded 7-robot warehouse run. Gazebo GUI and RViz
# (rviz/bands.rviz) on the desktop, a desktop recording (ffmpeg x11grab, 10 fps), the run's video_bag; afterwards a 10x
# copy of the recording and the replayed video (eval/make_video.sh).
#   bash eval/bands_watched.sh <name> [real_time_factor=0.1] [time_limit_sim_s=300]      (WORLD=warehouse, LAYOUT=formation default)
# Writes runs/<YYYYMMDD>/bands/<name>/ with screen_live.mp4, screen_10x.mp4, bands_n7.mp4.
# RECORD=0: no desktop recording and no 10x copy (the owner records the screen; also the only option on a Wayland
# desktop, where x11grab records black). Kind: FUNCTIONAL CHECK, watched (GUI open, not isolated): not a measurement.
# Needs the unlocked desktop, and ffmpeg unless RECORD=0.
# STRATEGY=sector_division (default bands): that strategy instead, folder runs/<date>/sector_division/,
# video sector_division_n7.mp4 (bands keeps bands/ and bands_n7.mp4). EXTRA='<launch args>' are appended (e.g.
# nav_speed:=0.45 stop_rule:=completion).
set -u
NAME=$1 RTF=${2:-0.1} LIMIT=${3:-300} LAYOUT=${LAYOUT:-formation} WORLD=${WORLD:-warehouse}
STRATEGY=${STRATEGY:-bands} EXTRA=${EXTRA:-}
PKG=$(cd "$(dirname "$0")/.." && pwd)
source "$PKG/../langrobot_bringup/scripts/env.sh"
ROOT=$LANGROBOT_RUNS/$(date +%Y%m%d)/$STRATEGY
RUN=$ROOT/$NAME
[ -e "$RUN" ] && { echo "$RUN exists; runs are never overwritten" >&2; exit 2; }
RECORD=${RECORD:-1}
[ "$RECORD" = 0 ] || command -v ffmpeg >/dev/null || { echo "ffmpeg is not installed (sudo apt install ffmpeg)" >&2; exit 2; }
export DISPLAY=${DISPLAY:-:0}
mkdir -p "$ROOT"
SIZE=$(xdpyinfo | awk '/dimensions/{print $2}')
REC=$ROOT/$NAME.screen_live.mp4          # rviz_check.sh refuses an existing run folder: record beside it, move after
F=
if [ "$RECORD" != 0 ]; then
  ffmpeg -loglevel error -nostdin -f x11grab -framerate 10 -video_size "$SIZE" -i "$DISPLAY" -c:v libx264 \
    -preset veryfast -crf 23 "$REC" & F=$!
fi
GUI=1 HEADLESS=0 SAVE_MAPS=1 ALLOW_LAYOUT_PROBLEMS=${ALLOW_LAYOUT_PROBLEMS:-0} bash "$PKG/eval/sequence.sh" "$ROOT" "$NAME" \
  bash "$PKG/eval/rviz_check.sh" "$RUN" "${N:-7}" "$LIMIT" world:="$WORLD" layout:="$LAYOUT" strategy:="$STRATEGY" \
  planning_map:=true clear_no_return:=true abort_blacklists_frontier:=true blacklist_expiry_s:=120.0 \
  boot_mode:=scan_limited real_time_factor:="$RTF" slam_profile:=light video_bag:="$RUN/video_bag" $EXTRA
if [ -n "$F" ]; then
  kill -INT "$F"; wait "$F"
  mkdir -p "$RUN" && mv "$REC" "$RUN/screen_live.mp4"
  ffmpeg -loglevel error -nostdin -i "$RUN/screen_live.mp4" -filter:v "setpts=PTS/10" -an -c:v libx264 \
    -preset veryfast -crf 23 "$RUN/screen_10x.mp4"
fi
grep -q "end $NAME exit 0" "$ROOT/sequence.log" || { echo "run did not exit 0; see $ROOT/sequence.log" >&2; exit 1; }
[ -d "$RUN/video_bag" ] || { echo "no $RUN/video_bag; the replayed video cannot be made" >&2; exit 1; }
bash "$PKG/eval/make_video.sh" "$RUN" "${STRATEGY}_n7.mp4" 180
echo "video: $RUN/${STRATEGY}_n7.mp4$([ -n "$F" ] && echo " $RUN/screen_live.mp4 $RUN/screen_10x.mp4")"
