#!/usr/bin/env bash
# One Gazebo assembly session per formation through the assemble CLI (fresh simulation each, one at a time).
#   OUT=<dir> SEED=2 LAYOUT=2 scripts/formation_gazebo_runs.sh column two_teams diamond ...
# Each run goes to its own new folder under OUT (never overwritten); INFEASIBLE requests start no session.
# The command lines and exit codes are appended to OUT/driver.log.
set -u
HERE=$(cd "$(dirname "$0")" && pwd)
OUT=${OUT:?set OUT to the results folder}
SEED=${SEED:-2}
LAYOUT=${LAYOUT:-2}
GUI_FLAG=${GUI_FLAG:---gui}
mkdir -p "$OUT"
[ "$(git -C "$HERE" status --porcelain --untracked-files=no | wc -l)" = 0 ] || { echo "tree is dirty: commit first" >&2; exit 2; }
echo "# $(date -Is) commit $(git -C "$HERE" rev-parse HEAD) seed $SEED layout $LAYOUT $GUI_FLAG" >> "$OUT/driver.log"
for f in "$@"; do
  cmd=("$HERE/assemble.sh" --formation "$f" --layout "$LAYOUT" --seed "$SEED" "$GUI_FLAG" --out "$OUT")
  echo "$(date -Is) START ${cmd[*]}" >> "$OUT/driver.log"
  "${cmd[@]}" > "$OUT/$f.console.log" 2>&1
  rc=$?
  echo "$(date -Is) END $f exit $rc" >> "$OUT/driver.log"
  [ $rc = 2 ] && { echo "wrong arguments for $f: stopping" >&2; exit 2; }
done
