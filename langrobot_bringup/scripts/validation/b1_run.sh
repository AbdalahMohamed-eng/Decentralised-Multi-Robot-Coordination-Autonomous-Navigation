#!/usr/bin/env bash
# B1 baseline evidence run (new evidence tooling, not Tier 2 S01): ONE fresh warehouse session
# (A-01 assembly -> 60 s hold -> D-03 route W1) with Gazebo GUI + RViz and a desktop recording.
#   b1_run.sh <prefix>     env: WS (default ~/ackermann_ws), B1_WS (overlay workspace)
set -u
cd "$(dirname "$0")"
PFX=${1:-b1}
WS=${WS:-$HOME/ackermann_ws}
export OVERLAY=${B1_WS:-$WS/b1_dev/ws}/install/setup.bash
export LOG_ROOT=$WS/validation_logs/$(date +%Y%m%d)/b1_baseline
export GUI=1
mkdir -p "$LOG_ROOT/video"
# B1_DELAY: seconds to wait first (time to minimise other windows; the desktop recording shows everything on screen)
sleep "${B1_DELAY:-0}"
# tile Gazebo + RViz as soon as they exist, THEN start recording so the capture does not show other windows
bash -c "python3 tile_windows.py > '$LOG_ROOT/video/${PFX}_tile.log' 2>&1; exec python3 record_wayland.py '$LOG_ROOT/video/${PFX}_full.mp4'" &
REC=$!
./regress.sh "$PFX" 'uf_session:B1W@warehouse#1'
kill -INT $REC; wait $REC
