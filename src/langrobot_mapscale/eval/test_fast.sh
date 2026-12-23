#!/usr/bin/env bash
# The whole offline test suite (no Gazebo), test files spread over JOBS parallel processes (default 4). Exit 0 only if
# every file passed.   bash eval/test_fast.sh
set -u
JOBS=${JOBS:-4}
cd "$(dirname "$0")/.." || exit 2
set +u; source /opt/ros/humble/setup.bash; source "$HOME/ackermann_ws/install/setup.bash"
source "$HOME/ackermann_ws/mapscale_dev/ws/install/setup.bash"; set -u
T=$(mktemp -d); trap 'rm -rf "$T"' EXIT
# one process per file: a slow file does not hold up the others; output is kept per file
ls test/test_*.py | xargs -P "$JOBS" -I{} sh -c \
  'f=$(basename "{}"); python3 -m pytest -q -p no:cacheprovider "{}" > "$1/$f.log" 2>&1; echo "$?" > "$1/$f.rc"' _ "$T"
bad=0 passed=0 n=0
for rc in "$T"/*.rc; do
  log=${rc%.rc}.log; n=$((n + 1))
  if [ "$(cat "$rc")" != 0 ]; then bad=$((bad + 1)); cat "$log"; fi
  p=$(grep -oE '[0-9]+ passed' "$log" | tail -n 1 | cut -d' ' -f1); passed=$((passed + ${p:-0}))
done
[ "$n" -gt 0 ] || { echo "no test file ran" >&2; exit 1; }
echo "test_fast: $passed passed in $n files, $bad files failed"
[ "$bad" = 0 ]
