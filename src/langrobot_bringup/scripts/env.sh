# shellcheck shell=bash
# Where things are. Every run script sources this file; nothing else in the project names a folder of one computer.
#   LANGROBOT_ROOT      this repository = the colcon workspace (src/, build/, install/)
#   LANGROBOT_UNDERLAY  optional workspace with Nav2 built from source (install.sh writes it to .langrobot.env)
#   LANGROBOT_RUNS      where the runs go (default <root>/runs, not in git)
# Own values: export them, or write them to <root>/.langrobot.env (install.sh does).
LANGROBOT_ROOT=${LANGROBOT_ROOT:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)}
if [ -f "$LANGROBOT_ROOT/.langrobot.env" ]; then
  while IFS='=' read -r _key _value; do      # KEY=VALUE lines only; a value already in the environment wins
    case $_key in LANGROBOT_UNDERLAY|LANGROBOT_RUNS) [ -n "${!_key:-}" ] || printf -v "$_key" '%s' "$_value";; esac
  done < "$LANGROBOT_ROOT/.langrobot.env"
  unset _key _value
fi
LANGROBOT_UNDERLAY=${LANGROBOT_UNDERLAY:-}
LANGROBOT_RUNS=${LANGROBOT_RUNS:-$LANGROBOT_ROOT/runs}
export LANGROBOT_ROOT LANGROBOT_UNDERLAY LANGROBOT_RUNS

# One simulation at a time on this computer: every run holds this lock.
export LANGROBOT_LOCK=/tmp/langrobot_validation.lock

# Middleware: with CycloneDDS the ~95 processes of a 7-robot launch run out of participant indices ("team never started",
# run n7_final 2026-12-21), so it is fixed here and not taken from the shell.
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp

langrobot_source() {   # langrobot_source [--no-install]: ROS, the underlay and (default) this workspace
  local had_u=0 f
  case $- in *u*) had_u=1;; esac
  set +u
  [ -f /opt/ros/humble/setup.bash ] || { echo "ROS 2 Humble is not installed (/opt/ros/humble is missing); see install.sh" >&2; return 1; }
  source /opt/ros/humble/setup.bash
  if [ -n "$LANGROBOT_UNDERLAY" ]; then
    f=$LANGROBOT_UNDERLAY/setup.bash
    [ -f "$f" ] || { echo "LANGROBOT_UNDERLAY=$LANGROBOT_UNDERLAY has no setup.bash" >&2; return 1; }
    source "$f"
  fi
  if [ "${1:-}" != --no-install ]; then
    f=$LANGROBOT_ROOT/install/setup.bash
    [ -f "$f" ] || { echo "not built yet: run ./langrobot build" >&2; return 1; }
    source "$f"
  fi
  [ "$had_u" = 1 ] && set -u
  return 0
}
