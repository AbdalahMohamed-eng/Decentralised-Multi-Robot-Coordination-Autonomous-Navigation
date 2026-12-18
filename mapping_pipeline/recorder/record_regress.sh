#!/usr/bin/env bash
# The older dedicated regression scenarios, one isolated sim at a time, each with a recorded video.
# Same launch lines, probe and pass criteria as langrobot_bringup/scripts/validation/regress.sh;
# the only addition is record.py running beside the probe.
#   record_regress.sh <run-prefix> <scenario> [<scenario> ...]     (demo_nav / demo_assembly: warehouse, seed 1)
set -u
REC=$(cd "$(dirname "$0")" && pwd)
WS=${WS:-$HOME/ackermann_ws}
V=$WS/src/ackermann_robot/langrobot_bringup/scripts/validation
S=$WS/install/langrobot_bringup/share/langrobot_bringup
export LOG_ROOT=${LOG_ROOT:-$WS/validation_logs/$(date +%Y%m%d)}
BENCH="langrobot_bringup formation_sim.launch.py gui:=false rviz:=false metrics:=false nav:=false fleet_monitor:=false world:=$S/worlds/validation_flat.sdf formation_config:=$S/config/validation_bench.yaml"
FORM="langrobot_bringup formation_sim.launch.py gui:=false rviz:=false"
FLAT=$S/worlds/validation_flat.sdf
# warehouse.sdf is formation_sim's default world and the warehouse environment of swarm_sim
WAREHOUSE=$WS/src/ackermann_robot/ackermann_simulation/worlds/warehouse.sdf
FORM_WORLD=$WAREHOUSE
PFX=$1; shift
mkdir -p "$LOG_ROOT"
for s in "$@"; do
  name=${PFX}_$s; tmo=900; world=$FORM_WORLD; launch=$FORM
  case $s in
    reverse|reverse_faults|estop_bench|obstacles|local_failures) launch=$BENCH; world=$FLAT ;;
    demo_nav|demo_assembly)
      launch="langrobot_bringup swarm_sim.launch.py environment:=warehouse seed:=1 explore:=false gui:=false rviz:=false assembly_mode:=simultaneous"
      world=$WAREHOUSE; name=${name}_warehouse_s1_sim; tmo=3600 ;;
  esac
  out=$LOG_ROOT/$name
  probe="python3 -u $REC/record.py $out & R=\$!; timeout $tmo python3 -u probe.py $s; RC=\$?; kill -INT \$R; wait \$R; (exit \$RC)"
  t0=$(date +%s); echo "=== $name $(date +%T)"
  # Start-up failures (B-27, or Nav2 lifecycle stuck on a lost service response): rerun, at most 3 attempts,
  # keeping every failed attempt on disk so the retries are not hidden.
  for attempt in 1 2 3; do
    (cd "$V" && ASSEMBLY_WALL=$((tmo-300)) timeout $((tmo+600)) ./sim_run.sh "$name" "$launch" "$probe" > /dev/null 2>&1)
    rc=$?
    why=''
    grep -q 'Could not contact service' "$out/launch.log" && why='B-27 controller spawner'
    # every launch except the bench starts Nav2; without this line its lifecycle bring-up never finished
    [ "$launch" != "$BENCH" ] && ! grep -q 'Managed nodes are active' "$out/launch.log" && why=${why:-'Nav2 never active'}
    [ -z "$why" ] && break
    echo "start-up failure ($why), attempt $attempt"
    [ $attempt -lt 3 ] && mv "$out" "${out}_startup_attempt$attempt"
  done
  verdict=$(python3 -c "import json;r=json.load(open('$out/result.json'));print('pass=%s sim_s=%s wall_s=%s collisions=%d'%(r.get('pass'),r.get('_sim_time_s'),r.get('_wall_time_s'),len(r.get('_collisions',[]))))" 2>/dev/null || echo "no result")
  echo "exit $rc $verdict total_wall_s=$(( $(date +%s)-t0 ))"
  python3 "$REC/render.py" "$out" --world "$world" --title "$name" || echo "render failed: $name"
done
