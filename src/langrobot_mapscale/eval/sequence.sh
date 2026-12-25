#!/usr/bin/env bash
# Run checks one after another, one simulation at a time, with a log of start, end and the real exit status.
#   sequence.sh <log_root> <name> <command...> [--- <name> <command...>]...
# Waits while /tmp/langrobot_validation.lock is held or Gazebo runs (another session's simulation). A command that
# exits 3 (the lock was taken in between) is retried; its empty run folder <log_root>/<name> is removed first.
# A run whose team never started (exit 4, nothing has driven) is kept as <name>_nostart1, _nostart2 and started again, twice at most (START_TRIES=0: never).
# Writes <log_root>/sequence.log (start: time + load average; end: exit status) and <log_root>/<name>.console.
set -u
ROOT=$1; shift
mkdir -p "$ROOT"; LOG=$ROOT/sequence.log
busy() { ! flock -n "${LANGROBOT_LOCK:-/tmp/langrobot_validation.lock}" true || pgrep -f 'ign gazebo' >/dev/null; }
one() {
  local name=$1 rc tries=0; shift
  while :; do
    while busy; do sleep 20; done
    echo "$(date -Is) start $name | load $(cut -d' ' -f1-3 /proc/loadavg) | $*" >> "$LOG"
    "$@" > "$ROOT/$name.console" 2>&1
    rc=$?                                    # captured before anything else runs
    if [ "$rc" = 3 ]; then
      echo "$(date -Is) lock taken, retry $name" >> "$LOG"; rm -rf "${ROOT:?}/$name"; sleep 30; continue
    fi
    if [ "$rc" = 4 ] && [ $tries -lt "${START_TRIES:-2}" ]; then
      tries=$((tries + 1))
      echo "$(date -Is) $name never started, kept as ${name}_nostart$tries, start again" >> "$LOG"
      mv "$ROOT/$name" "$ROOT/${name}_nostart$tries"; mv "$ROOT/$name.console" "$ROOT/${name}_nostart$tries.console"
      sleep "${RETRY_WAIT_S:-30}"; continue
    fi
    break
  done
  echo "$(date -Is) end $name exit $rc" >> "$LOG"
}
while [ $# -gt 0 ]; do
  name=$1; shift; cmd=()
  while [ $# -gt 0 ] && [ "$1" != --- ]; do cmd+=("$1"); shift; done
  [ $# -gt 0 ] && shift
  one "$name" "${cmd[@]}"
done
echo "$(date -Is) sequence done" >> "$LOG"
