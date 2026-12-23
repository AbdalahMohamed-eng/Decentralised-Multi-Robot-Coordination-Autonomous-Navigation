# Leader orders enforced (2026-12-21, afternoon)

UNVERIFIED IN GAZEBO. Written in a cloud session. Offline: 199 tests pass. test_mapscale.py
`test_registration_recovers_a_known_offset` cannot import `score` in the cloud; this is unrelated and was
already the case.

## Evidence (runs rearfix, frontfix, helpers2 of 2026-12-21)

- Localisation drift is small: estimate vs truth median 1–3 cm, max 0.18 m (rearfix).
- Every frontier a robot was sent to (117 grants) was in its own region: the robots obeyed the leader.
- But 57–69 % of the goal SPOTS (where the robot drives to look at that frontier) were in a neighbour's
  region. `sectors.filter` checks the frontier centroid only; `alloc.rank` picked the cheapest viewpoint anywhere.
  Time in own region (rearfix, 20 s transit excluded): robot1 16 %, robot2 10 %, robot3 37 %, robot4 45 %,
  robot5 32 %, robot6 33 %, robot7 94 %.
- helpers2: 'band 2, left' and 'band 3, left' were 97–99 % mapped but never entered (`visited: False`). With no
  frontier, no robot got a goal there, so they were never DONE; robot5 looped between them until the time limit.

## Changes

1. **Goal inside the region** (`div_goal_in_region`, default true).
   - `alloc.rank(prefer=..., outside=...)`: for each frontier, the goal spot is searched first inside the
     preferred area, then anywhere.
   - With `prefer=None` the result is identical to before: checked against the old alloc.py on 80 frontier goals.
   - The allocator passes `DivisionState.goal_mask(robot, div_goal_region_margin_m)`, which is the working
     region shrunk by 0.5 m.
   - Each grant logs `goal_outside_region`. Totals go to allocator.json: `goals_inside_region`,
     `goals_outside_region`.
2. **Visit order** (`div_visit_tries`, default 2; 0 = off). `Allocator.dispatch_visits` sends one goal to the
   nearest reachable spot inside the region (`alloc.visit_goal`, 0.5 m inside its borders) when an idle robot's
   working region meets all of these:
   - open, not stalled, not visited;
   - the start-up is over;
   - the robot has no frontier candidate this tick.

   The goal goes through the normal chain (registry, explorer, separation guard, reservation). While the visit
   claim is active the region counts as having work, so it cannot stall before the robot arrives. A failed visit
   black-lists that spot, and the next try picks another. Logged as `visit_grant` / `visit_result`.
3. **Compliance monitor**. `DivisionState.observe` runs once per allocator tick (1 s) and counts each robot as
   `inside` its working region, `transit` (re-assigned and not yet inside the new region) or `outside`.
   allocator.json `region_compliance`: per robot, `pct_in_own_region = inside / (inside + outside)`.
   division_go.sh prints it at the end.

Option (b) `div_done_stalled_unknown_m2` (added by another session, default 0 = off) is kept unchanged. It is a
different answer to the same stuck-region problem; leave it off when you judge the visit order.

## New launch arguments (all recorded in the manifest)

| argument | default | meaning |
|---|---|---|
| `div_goal_in_region` | true | false = the goal rule before 2026-12-21 |
| `div_goal_region_margin_m` | 0.5 (PROVISIONAL) | how far inside the region a goal / visit goal must be |
| `div_visit_tries` | 2 (PROVISIONAL) | visit orders per region; 0 = off |

## Comparison (CLAUDE.md section 5)

This adds two behaviours. Clean A/B runs:
- `div_goal_in_region:=false div_visit_tries:=0`: baseline (= helpers2)
- `div_visit_tries:=0`: goal rule only
- defaults: goal rule + visit order

## Tests

`test/test_leader_orders.py`:
- region mask;
- goal mask;
- rank unchanged without prefer;
- goal moved inside, with an outside fallback that is flagged;
- visit goal;
- compliance counts;
- the allocator's `dispatch_visits` with stand-in ROS modules (test only).

## Results of the three runs (2026-12-21, 15:00–16:45, RTF 0.2) and two follow-up fixes

| run | end | coverage | goals standing in own region | visit orders | regions DONE / unvisited stalls |
|---|---|---|---|---|---|
| baseline (rule off, visits off) | TIME_LIMIT 301 s | 98.21 % | 29 of 48 | 0 | 5 / 12 |
| goalrule (visits off) | TIME_LIMIT 301 s | 97.13 % | 43 of 46 | 0 | 2 / 26 (robots 2, 3 looped) |
| full (defaults) | **COMPLETED 281 s** | **99.35 %** | **33 of 33** | 3, all SUCCEEDED | 6 / 0 |

0 collisions and the transform-lag check passed in all three. Goals were counted by position from allocation.jsonl.

Follow-up fixes (UNVERIFIED IN GAZEBO):
1. **Front wall: the leader's own report only** (`DivisionPlan.on_extent`). In goalrule and full, a follower
   reported a crate 6.4 m / 10.6 m ahead and the division came at 40 s with that front (true 22.2 m). The baseline
   divided at 65 s with 21.97 m. Test: `test_a_crate_seen_by_another_robot_is_not_the_front_wall` (it fails on the
   old code).
2. **Goal counter by position.** `goals_inside_region` / `goals_outside_region` and the grant field
   `goal_outside_region` now test where the goal stands (margin 0), whether or not the rule is on; the baseline
   had reported 49 inside / 0 outside. New grant field `no_spot_inside`: the rule found no spot inside that sees
   the frontier.

Reading the compliance numbers: `pct_in_own_region` leaves out `transit`. A robot that never reaches its region
shows only transit ticks (goalrule robots 2, 4, 6: 304 of 304), so read transit next to the percentage.
