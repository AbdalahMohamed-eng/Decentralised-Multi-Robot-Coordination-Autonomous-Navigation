# Robots stay in their regions; one helper for the leader (2026-12-21, evening)

UNVERIFIED IN GAZEBO. Written in a cloud session. Offline: 208 tests pass (test_mapscale's `score` import fails in the
cloud only).

## Owner's request

"Robots move outside their regions: I want it to stop. The nearest robot to the leader that already finished its
region goes to help the leader. Only one robot; the rest stop in their region. Fix the two weak points and all bugs."

## Evidence (runs n7_orders_full_front and _r2)

- 7–8 goals per run stood outside the robot's region. All were the allowed fallback: a frontier behind the crates in
  band 3 right, which no reachable spot inside that region could see.
- Finished robots were moved to other regions 13 times in _r2 (help mode 'share').
- The leader's region was done at 135 s, and the leader was then sent to band 2 right; a make-way move had also put
  it into band 4 right. Result: leader 4.3 % of the time in its own region.

## Changes

1. **Strict goals** (`div_goal_strict`, default true, together with `div_goal_in_region`).
   - A frontier that no spot inside the robot's region can see is dropped from that robot's candidates. The robot
     never stands outside to look into its region.
   - allocator.json `frontiers_skipped_no_spot_inside` counts robot-ticks.
2. **DONE after repeated stalls** (`div_done_after_stalls`, default 2, PROVISIONAL; 0 = off).
   - A visited region that stalls a second time (nothing reachable from inside) is DONE, with
     `done_by: no_reachable_inside`. Without this, a strict region with unknown area behind crates could never be
     DONE and the mission could not end.
   - An unvisited region is never DONE this way; the visit order still applies.
3. **Help mode 'leader'** (`div_help_mode`, default leader; `share` = before).
   - A robot whose region is DONE or stalled stays in it. It keeps that region, so its goals and make-way moves
     stay inside it.
   - The leader, when its region is DONE, takes the free side of its band.
   - One helper: the first time a robot other than the leader has a DONE region while the leader's job (its region
     plus the free side) has an open region, the finished robot nearest the leader becomes the helper. It goes to
     the open job region with nobody working in it, moves on to the other job region when that one is done, and
     parks when the job is done.
   - Later finishers never become a second helper.
   - Switch events carry `helper: true`.
4. **Make-way inside the region.** `make_way_target(..., keep_in_region=True)`, on with `div_goal_in_region`: the
   move stays `DEFAULT_GOAL_REGION_MARGIN_M` inside the blocker's region. If that leaves less room ahead, the robot
   steps back along u instead.
5. **Reporting.**
   - `region_compliance` adds `pct_transit`.
   - division_go.sh prints the helper, the other switches (should be none), and the regions done with their
     `done_by`.

## Still possible (not changed)

- Nav2 plans paths through the free space: a path between two points of the same region can cross a neighbour
  region around an obstacle. A keep-out costmap would stop that, but it is a Nav2 config change (protected,
  CLAUDE.md), so ask first.
- The start-up is unchanged. All robots move together, and the followers cross other regions on their way to
  their own after the division (counted as transit).
- A robot also crosses other regions on its way to help the leader (the owner's request).

## Comparison (CLAUDE.md section 5)

The previous behaviour is `div_help_mode:=share div_goal_strict:=false div_done_after_stalls:=0`.

## Results of n7_helper1 and n7_helper1_r2 (2026-12-21, 19:20–20:15, RTF 0.2)

| | run 1 | run 2 |
|---|---|---|
| end | TIME_LIMIT 301 s (last region DONE at 295 s) | COMPLETED 251 s |
| coverage / free IoU | 99.19 % / 0.960 | 98.93 % |
| front wall | 66 s, 22.00 m, seen | 74 s, 21.96 m, seen |
| goals outside own region | 0 of 26 | 0 of 26 |
| helper | robot7 at 76 s | robot7 at 84 s |
| other region switches | none | leader takes the free side |
| collisions, TF lag, map files | 0, pass, all saved | 0, pass, all saved |

By ground truth (truth.csv), robots 2–6 never left their region after entering it, in either run. robot7 (the helper)
crossed to the leader's job, which is allowed. The leader:
- run 1: stuck on its region's border, see below;
- run 2: moved to the free side, which is allowed.
The few 'outside' ticks for robots 3 and 5 in the compliance monitor come from SLAM pose estimates a few cm over a
border line.

## Three more bugs found in these runs, fixed (UNVERIFIED IN GAZEBO; 210 tests pass)

1. **DONE-after-stalls fired one tick after the first stall** (`band 3, right` stalled at 118 s, DONE at 119 s with
   0.5 unknown; same in run 2). While a region is stalled its empty count stays above done_ticks, so the rule fired
   at once. It now counts only when the region is not stalled, i.e. after it reopened and stalled again.
   Test: `test_visited_region_that_stalls_twice_is_done` (it fails on the 19:00 version).
2. **The leader kept driving its last measurement step after the division** (run 1).
   - The division came at 66 s, but the leader kept going towards u 17.8 m and ended with its nose against a thin
     pillar at (16.2, 0.9). Thin pillars stand at y ≈ +0.9 and −1.7, at x ≈ 13.6, 16.2 and 17.4.
   - Its safety layer flagged the pillar, RPP reported "collision ahead", and the leader stayed there 220 s.
     Its region was DONE only at 295 s, hence TIME_LIMIT.
   - Fix: `Allocator.cancel_finished_measure` cancels a measurement claim as soon as its robot is no longer in the
     division's `measuring` list (allocator.json `measure_cancelled`, event `measure_cancel`).
   - Test: `test_measure_step_cancelled_when_the_run_ended`.
3. **A robot wedged against an obstacle never backed out.** The explorer's nudge counted only planner REJECTED
   results, not controller ABORTED results. Now `STUCK_AFTER` = 2 (PROVISIONAL) goals ABORTED in a row while the
   robot moved less than 0.3 m trigger the existing nudge. With scan_limited it backs out 0.7 m when there is no
   room ahead. Reported as `stuck_nudges` in exploration_<robot>.json. No offline test: explorer.py needs ROS.
