#!/usr/bin/env bash
# Runs inside the simulation's namespace: records, captures the overhead camera, samples CPU/RAM, waits for the stop condition.
#   probe.sh <run_dir> <n> <wall_timeout_s> <startup_timeout_s>
# exit 0 stop condition fired, 1 wall timeout or simulator gone, 4 the team never started
OUT=$1 N=$2 WALL=$3 STARTUP=$4
PKG=$(cd "$(dirname "$0")/.." && pwd)
python3 -u "$PKG/eval/record.py" "$OUT" "$N" $([ "${BANDWIDTH:-0}" = 1 ] && echo --bandwidth) > "$OUT/record.log" 2>&1 & R=$!
if [ "${RESIDUE:-1}" = 1 ]; then python3 -u "$PKG/eval/residue.py" "$OUT" "$N" > "$OUT/residue.log" 2>&1 & X=$!; fi
python3 -u "$PKG/eval/capture.py" "$OUT/video.mp4" > "$OUT/capture.log" 2>&1 & C=$!
python3 -u "$PKG/eval/resources.py" "$OUT/resources.csv" > "$OUT/resources.log" 2>&1 & M=$!

field() { python3 -c 'import json,sys; v=json.load(open(sys.argv[1])).get(sys.argv[2]); sys.exit(v in (None, ""))' "$OUT/run.json" "$1" 2>/dev/null; }
start=$SECONDS rc=0 audited=0
while ! field result; do
  el=$((SECONDS - start))
  if ! field t_start && [ $el -gt "$STARTUP" ]; then
    echo "team never started"; rc=4
    { echo "### resource state at the moment of failure ($(date -Is))"; uptime; free -m
      echo "### top 15 by CPU"; ps -eo pid,pcpu,pmem,rss,etime,args --sort=-pcpu | head -16 | cut -c1-200
      echo "### status of the robots (what each explorer waited on)"
      timeout 20 ros2 topic echo --once /team/status 2>&1 | head -5
      for i in $(seq 1 $N); do echo "### robot$i lifecycle"; timeout 10 ros2 lifecycle get /robot$i/controller_server 2>&1 | head -2
        timeout 10 ros2 lifecycle get /robot$i/planner_server 2>&1 | head -2
        timeout 10 ros2 action list 2>/dev/null | grep "robot$i/" | head -4; done
    } > "$OUT/startup_failure.txt" 2>&1
    break
  fi
  if [ $el -gt "$WALL" ]; then echo "wall timeout"; rc=1; break; fi
  if [ $el -gt 600 ] && [ -z "$(timeout 60 ros2 topic echo --once /clock 2>/dev/null)" ]; then
    echo "no /clock: simulation is gone"; rc=1; break; fi
  if [ $audited = 0 ] && field t_start; then
    { echo "### ros2 node list"; timeout 60 ros2 node list
      for n in /map_merger /team_coordinator /robot1/mapping_explorer /robot1/slam_toolbox /robot1/team_awareness \
               /robot1/planner_server; do echo "### ros2 node info $n"; timeout 30 ros2 node info "$n"; done
      echo "### ros2 topic info -v /eval/ground_truth"; timeout 30 ros2 topic info -v /eval/ground_truth
    } > "$OUT/isolation.txt" 2>&1
    audited=1
  fi
  echo "$el s wall: $(python3 -c 'import json,sys; d=json.load(open(sys.argv[1])); print("sim", d["t_end"], "start", d["t_start"])' "$OUT/run.json" 2>/dev/null)"
  sleep 20
done
sleep 10
kill -INT $C $R $M ${X:-}; wait $C $R $M ${X:-}
exit $rc
