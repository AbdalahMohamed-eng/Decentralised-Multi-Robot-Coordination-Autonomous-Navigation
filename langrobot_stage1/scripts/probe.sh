#!/usr/bin/env bash
# Runs inside the simulation's namespace (called by run_stage1.sh): records, waits for the explorer
# to fire a stop condition, saves evidence that no mapping node reads ground truth.
#   probe.sh <run_dir> <wall_timeout_s>
OUT=$1
PKG=$(cd "$(dirname "$0")/.." && pwd)
python3 -u "$PKG/eval/record.py" "$OUT" > "$OUT/record.log" 2>&1 & R=$!
ros2 bag record -o "$OUT/bag" /clock /map /tf /tf_static /leader/scan /leader/odom /leader/plan \
  /leader/cmd_vel_nominal /leader/cmd_vel_stamped /leader/safety_status /stage1/state /eval/ground_truth \
  > "$OUT/bag.log" 2>&1 & B=$!

done_() { python3 -c 'import json,sys; sys.exit(not json.load(open(sys.argv[1]))["result"])' "$OUT/mapping/exploration.json" 2>/dev/null; }
start=$SECONDS rc=0 audited=0
while ! done_; do
  if [ $((SECONDS - start)) -gt "$2" ]; then echo "wall timeout"; rc=1; break; fi
  # the launch log stops growing for good when the simulator dies
  if [ $((SECONDS - start)) -gt 240 ] && [ -z "$(timeout 30 ros2 topic echo --once /clock 2>/dev/null)" ]; then
    echo "no /clock: simulation is gone"; rc=1; break; fi
  if [ $audited = 0 ] && [ -f "$OUT/mapping/exploration.json" ]; then
    { echo "### ros2 node list"; ros2 node list --no-daemon --spin-time 15
      for n in /mapping_explorer /slam_toolbox /leader/planner_server /leader/controller_server \
               /leader/bt_navigator /leader/global_costmap/global_costmap \
               /leader/local_costmap/local_costmap; do
        echo "### ros2 node info $n"; timeout 60 ros2 node info --no-daemon --spin-time 15 "$n"; done
      echo "### ros2 topic info -v /eval/ground_truth"; ros2 topic info -v --no-daemon --spin-time 15 /eval/ground_truth; } > "$OUT/isolation.txt" 2>&1
    audited=1
  fi
  sleep 15
done
sleep 5
kill -INT $B $R; wait $B $R
exit $rc
