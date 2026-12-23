# Fix: robots 2-5 follow the leader until it divides; the front is taken only from a seen wall

Written 2026-12-20 ~19:30 from the owner's cloud chat (not Claude Code), after runs r3c and r3d of
`strategy:=sector_division` on the depot. Offline only: UNVERIFIED IN GAZEBO. Code base: the worktree as of 18:17
(after commit 9341c14 + uncommitted edits). Plan picture: `docs/sector_division_plan.png`.

## What was wrong
1. r3d: robots 2-5 had creep stops from the PROVISIONAL division (front = leader + 12 m, the hall is 22.2 m), so
   robot5's stop was 0.4 m ahead of it: it stopped following after 0.43 m.
2. The whole train was released after the last follower's first depart step, or after 60 s.
3. r3c: the leader divided only when its own run ended; the run timed out at 60 s, 12.4 m from a wall it never
   saw, and the front became "leader + 12 m" (28.2 m).

## What changed (langrobot_mapscale/sector_division.py, measure.py, launch/mapscale.launch.py)
- `DivisionPlan.creep_stops()` is empty until the first re-division: robots 2-5 follow the leader as a train.
- `_depart_step_done` no longer releases the train. Robots 2-5 depart ('divided') when the leader divides.
- `_maybe_redivide` divides as soon as a real front wall return (< `div_lateral_report_max_m`) is seen in any
  live report, or the leader's run ended; the leader's run is then cancelled ('front_seen') so it explores its band.
  Event field `front_source`: seen | run | lidar_range.
- A `lidar_range` front (nothing seen, lower bound) is corrected ONCE by an extra division (`kind: front_correction`)
  when a wall is seen later; the rear end is kept. A seen front is never corrected.
- `measure_timeout_s` and `div_depart_timeout_s` 60 -> 150 s (PROVISIONAL; r3c: 25 s for the leader's first 7.8 m).

## Tests (test/test_division_runtime.py)
New: followers follow until the division (no creep stops before it, nobody departs early, all depart 'divided');
division as soon as the front is seen; lidar_range front corrected once; a seen front never corrected.
Updated: follower order test (no provisional stops), creep stops checked after the division.
Cloud result: 158 passed (all test files except test_alloc.py and test_mapscale.py, which need the installed
langrobot_formation package). Run the full suite on the robot PC before any run.
