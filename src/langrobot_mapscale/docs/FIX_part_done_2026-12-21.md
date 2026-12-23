# Finish sooner, every region fully scanned, leader helps, collective map + PART DONE (2026-12-21, night)

UNVERIFIED IN GAZEBO. Written in a cloud session. Offline: 217 tests pass (test_mapscale's `score` import fails in the
cloud only).

## Owner's request

"The test must finish early, not all this time. Each robot makes sure it fully covered and scanned its region.
After the leader finishes it can go to help the robot of an unfinished area. Finish the collective map from the
LiDAR: this is the 'done' of this part. Fix all bugs and give me done."

## Evidence (n7_helper1_r2, COMPLETED at 251 s, 98.93 %)

- **Start-up.** The leader set off at 31 s (its start-up creep). Its first measuring step stopped at u 9.83 m, which
  is 12.12 m from the front wall, out of LiDAR range (12 m). It needed two more steps; the division came at 74 s.
  Robots 2–5 waited in the column until then.
- **Per region.** Scanned against the real layout (crate insides excluded by eye), six regions were 97–99.9 %
  scanned. 'band 3, right' was closed by the stall fallback with frontiers left in the aisles between the crates;
  goal spots inside the region were looked for only within 8 m (view_distance).
- **DONE test.** The old test (unknown share of the region's box < 20 %) counts the inside of every crate as
  unknown, so it cannot mean "fully scanned".

## Changes

1. **DONE = fully scanned** (`div_done_rule`, default `frontiers`; `unknown_frac` = before).
   - A visited region is DONE (`done_by: fully_scanned`) only when no frontier is left inside it.
   - The frontiers counted are the allocator's own: >= 0.5 m (min_frontier_size) and worth a goal (gain >=
     MIN_GAIN_M2, the same test as "work left" in sectors.filter). Gaps in a crate's outline are smaller, so a
     crate's inside does not hold a region open.
   - A region closed by the stall fallback records `frontier_left_m` (what could not be scanned from inside).
2. **Look further from inside** (`div_inside_view_m`, default 11.0, PROVISIONAL). When no spot inside the robot's
   region within 8 m sees a frontier, spots inside the region up to 11 m are tried (LiDAR 12 m) before the
   frontier is given up. With the option off, `alloc.rank` is unchanged (checked on 80 frontier goals).
3. **The leader helps after its job** (help mode `leader`). When the leader's region and the free side are both
   DONE, the leader goes to the open region with the most frontier left (ties: nearest) and helps that robot.
   It moves on to the next unfinished region; nobody else moves.
4. **Finish sooner.**
   - `measure_max_step_m` 8 → 12 (PROVISIONAL): the leader sees the front wall during its first step (at u ≈ 10)
     and the division comes about 20 s earlier. The rest of the step is cancelled at the division (fix of 20:20).
   - division_go.sh default RTF 0.1 → 0.2. Every 7-robot run of 2026-12-21 at 0.2 passed the TF-lag check; the
     check still decides each run.
   - `VIDEO=0` skips the video: no video bag during the run, and about 6 min less.
5. **Collective map and PART DONE** (`eval/final_map.py RUN`, run by division_go.sh at the end).
   - `collective_map.pgm/.yaml`: the merged map of all robots' LiDAR (from map_saver).
   - `collective_map.png`: that map with the final regions, each region's result and every robot's path.
   - `part_done.json`, and printed:

| check | pass when |
|---|---|
| mission ended by itself | stop_condition COMPLETED |
| every region done | all regions in regions_done |
| every region fully scanned | done_by fully_scanned, or closed with < 1.0 m of frontier left (PROVISIONAL) |
| coverage | >= 98 % (PROVISIONAL) |
| no collision | run_failed_collision false |
| transform lag | tf_lag.txt pass |
| maps saved | maps/map.pgm, no map_saver failure |
| no goal outside its robot's region | goals_outside_region 0 |
| no robot sent to another region | only the helper and the leader switched |

   Prints **PART DONE** when every check passes, else **NOT DONE: <failed checks>**.
   - On n7_helper1_r2 (made before these changes) it says NOT DONE: every region fully scanned ('band 3, right'
     closed with its frontier left not recorded). That is the honest result for that run.

## Comparison (CLAUDE.md section 5)

The previous behaviour is
`div_done_rule:=unknown_frac div_inside_view_m:=8.0 measure_max_step_m:=8.0` (and RTF=0.1 for the old default).
