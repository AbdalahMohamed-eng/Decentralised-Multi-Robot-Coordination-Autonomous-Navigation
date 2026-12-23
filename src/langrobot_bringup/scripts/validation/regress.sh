#!/usr/bin/env bash
# LangRobot regression runner: one isolated headless Gazebo simulation per scenario, strictly one
# after another.   regress.sh <run-prefix> <scenario> [<scenario> ...]
# A scenario may carry arguments:  assembly[:estop|:rearloss][@env][#seed][+seq]
cd "$(dirname "$0")"
source ../env.sh
S=$LANGROBOT_ROOT/install/langrobot_bringup/share/langrobot_bringup
L=${LOG_ROOT:-$LANGROBOT_RUNS/$(date +%Y%m%d)/validation}
export LOG_ROOT=$L
BENCH="langrobot_bringup formation_sim.launch.py gui:=false rviz:=false metrics:=false nav:=false fleet_monitor:=false world:=$S/worlds/validation_flat.sdf formation_config:=$S/config/validation_bench.yaml"
FORM="langrobot_bringup formation_sim.launch.py gui:=false rviz:=false"
PFX=$1; shift
mkdir -p "$L"
for spec in "$@"; do
  s=${spec%%[:@#+]*}; arg=""; env=warehouse; seed=1; mode=simultaneous
  [[ $spec == *:* ]] && { arg=${spec#*:}; arg=${arg%%[@#+]*}; }
  [[ $spec == *@* ]] && { env=${spec#*@}; env=${env%%[#+]*}; }
  [[ $spec == *#* ]] && { seed=${spec#*#}; seed=${seed%%+*}; }
  [[ $spec == *+seq ]] && mode=sequential
  name=${PFX}_$s${arg:+_$arg}
  tmo=900
  g=false; [ "${GUI:-}" = 1 ] && g=true      # GUI=1: Gazebo GUI + RViz (uf_* scenarios)
  case $s in
    reverse|reverse_faults|estop_bench|obstacles|local_failures) launch=$BENCH ;;
    assembly) launch="langrobot_bringup swarm_sim.launch.py environment:=$env seed:=$seed explore:=false gui:=false rviz:=false assembly_mode:=$mode"
              name=${name}_${env}_s${seed}_${mode:0:3}; tmo=2100 ;;
    demo_assembly|demo_nav)
              launch="langrobot_bringup swarm_sim.launch.py environment:=$env seed:=$seed explore:=false gui:=false rviz:=false assembly_mode:=$mode"
              name=${name}_${env}_s${seed}_${mode:0:3}; tmo=3600 ;;
    demo_explore)
              launch="langrobot_bringup swarm_sim.launch.py environment:=$env seed:=$seed explore:=true gui:=false rviz:=false assembly_mode:=$mode"
              name=${name}_${env}_s${seed}; tmo=$(( ${EXPLORE_WALL:-4200} + 2400 )) ;;
    demo_gui) launch="langrobot_bringup swarm_sim.launch.py environment:=$env seed:=$seed explore:=true gui:=true rviz:=true"
              name=${name}_${env}_s${seed}; tmo=3600 ;;
    uf_*)     launch="langrobot_bringup swarm_sim.launch.py environment:=$env seed:=$seed explore:=false gui:=$g rviz:=$g${RVIZ_CONFIG:+ rviz_config:=$RVIZ_CONFIG}${GUI_CONFIG:+ gui_config:=$GUI_CONFIG}${RVIZ_SOFTWARE_GL:+ rviz_software_gl:=$RVIZ_SOFTWARE_GL} assembly_mode:=$mode"
              arg="${env}${arg:+:$arg}"; name=${PFX}_${s}${arg:+_${arg//:/_}}_s${seed}; tmo=3600
              [[ $s == uf_session ]] && tmo=7200 ;;          # Tier 2 sessions chain several trials
    *) launch=$FORM ;;
  esac
  t0=$(date +%s); echo "=== $name $(date +%T)"
  ASSEMBLY_WALL=$((tmo-300)) timeout $((tmo+600)) ./sim_run.sh "$name" "$launch" "timeout $tmo python3 -u probe.py $s $arg" > /dev/null 2>&1
  rc=$?
  verdict=$(python3 -c "import json;r=json.load(open('$L/$name/result.json'));print('pass=%s sim_s=%s wall_s=%s collisions=%d'%(r.get('pass'),r.get('_sim_time_s'),r.get('_wall_time_s'),len(r.get('_collisions',[]))))" 2>/dev/null || echo "no result")
  echo "exit $rc $verdict total_wall_s=$(( $(date +%s)-t0 ))"
done
