# Frozen metric definitions (LiDAR mapping, 1 / 2 / 7 robots)

Frozen in git before the first measured run. Implementation: `eval/score.py`. Identical for all three
configurations. Ground truth (the world file and Gazebo model poses) is read by the evaluator only.

| Metric | Definition |
|---|---|
| coverage % | cells of the final merged map that are known / true free cells reachable from robot1's start (disc radius 0.115 m), at 0.05 m |
| unknown-space % | unknown cells / all cells of the 30 x 20 m hall, obstacle interiors included |
| free IoU | merged free vs true reachable free, strict cell IoU |
| occupied IoU | merged occupied vs true occupied cells bordering reachable space, strict cell IoU |
| time to stop | sim time from the team start signal to the stop condition |
| path length | sum of ground-truth displacements between start and stop, per robot and team |
| collisions | separate episodes of robot outline (0.34 x 0.20 m) within 5 mm of a true obstacle or another robot, from spawn to end of recording |
| near-collisions | same with a gap under 0.10 m |
| alignment error per pair | each robot's final local map is registered to the true walls (rigid search +-0.6 m, +-5 deg); translation = distance between where one true point (centroid of both maps' occupied cells) sits in the two maps; yaw = difference of the two corrections |
| merge converged | every pair <= 0.20 m and <= 2 deg |
| multi-observed disagreement | cells known in >= 2 local maps where one says occupied and another free / cells known in >= 2 local maps |
| inter-robot messages | deliveries of a robot's pose or goal-claim message to each other robot, start to stop. Robot-to-central traffic (map uploads, status) is listed separately |
| wall : sim ratio | wall-clock seconds / simulated seconds between start and stop |

## Stop condition (the same for every team size) — replaces the old one
Stop when the team's explored free area (known free cells x 0.05 m x 0.05 m, from the merged map the
robots themselves plan on, never the world file) has risen by less than **eps = 2.0 m^2 over a window of
180 simulated seconds**, and **at least 5 goals have been assigned**; or **1200 simulated seconds** after the
start (TIME_LIMIT, a cap that is the same as before). The rule looks only at the team total, so it is the same
code for one robot and for seven. Constants are fixed in `alloc.py` (`PlateauStop`) and recorded in `run.json`.

Old rule, kept for comparison only (`logic.team_stop`): stop when no robot is driving and every robot has had
3 consecutive planning cycles with no frontier or with frontiers Nav2 cannot serve. It stopped the one-robot
run after 42 s.

## Division metrics (added; implementation `eval/score.py::division`, 5 s resolution, from `robot_maps/`)
| Metric | Definition |
|---|---|
| duplicated exploration, per robot | fraction of the robot's path (ground-truth samples) lying in cells that were already known at the previous 5 s snapshot in another robot's local map ("by another robot"), or in any robot's map including its own ("by any robot incl. self"). The first is the measure of interest; the second is always high because a robot drives through ground it has just seen |
| duplicated exploration, team | path-length-weighted mean of the per-robot "by another robot" values |
| overlap ratio | mapped free cells (final merged) observed as free by more than one robot / mapped free cells |
| unique coverage share | cells only this robot's final local map knows / cells known by any |
| first-observer share | share of the merged free cells whose first observation (5 s snapshots) was by this robot |
| time to 25 / 50 / 75 % coverage | first snapshot at which the merged map's coverage reaches the level, from the team start; "not reached" otherwise |
| CPU / RAM | psutil every 5 wall s: whole machine and groups of processes (gazebo, nav_stack, slam, team_nodes, safety, measurement, other_ros) |

## Start poses (world frame, yaw +90 deg, y = 8.0)
robot1..robot7 at x = 6.0, 7.2, 4.8, 8.4, 3.6, 9.6, 2.4. A team of N uses the first N.

A metric that cannot be computed is written as `not_computed` with the reason.
A run with a collision is a failed run.

## Inter-robot safety metrics (added with the separation guard; `eval/score.py`, `eval/compare.py`)
| Metric | Definition |
|---|---|
| min robot-robot centre distance | smallest centre distance of any pair over the run, 0.05 s true tracks, with the time |
| min robot-robot outline gap | smallest gap between the 0.34 x 0.20 m outlines, reported only below 0.8 m centre distance |
| contact | outline gap <= 5 mm (unchanged acceptance rule, `stage1 CONTACT`); a run with one fails |
| deepest penetration | largest overlap depth of two outlines (separating-axis, mm); 0 when outlines only touch within 5 mm |
| pose estimate error | distance between a robot's published pose (SLAM + spawn pose, the input of the guard) and its true pose, every 5 s from team start + 30 s |

## Additions 2026-12-19 (gap-closure Phase 2; `eval/score.py`, `eval/record.py`). Definitions above are unchanged
except where a row below says "amends".

**Single environment.** Every result of the gap-closure experiments comes from ONE simulated environment,
`worlds/warehouse.sdf` (40 x 30 m; generated by `worlds/make_worlds.py` from factory_large.sdf of feature/factory-world
7f8df26: storage racks, long aisles, an intersection, a dead-end aisle, two rooms, rotated machines, and two straight
narrow passages of 1.4 m and 1.55 m). No claim generalises to other layouts without new runs. `factory` (bringup
factory.sdf, unchanged) is only the link to the 1/2/7 campaign.

| Metric | Definition |
|---|---|
| coverage % (amends the denominator) | reachable free cells are now the union of the cells reachable from EVERY start pose (was: robot1's start only). For every run of the 1/2/7 campaign both are the same set (all row starts are in one region; `test_foundations.py::test_reach_from_all_starts_equals_robot1_on_the_campaign_world`); a rescore of `validation_logs/20261218/interrobot/n2` reproduced every earlier value |
| unknown-space % (amends the region) | region = `score_box` of the world (`config/worlds.yaml`, recorded in the manifest); factory keeps the 30 x 20 m hall |
| start poses | from the run's manifest (`start_poses_world`), i.e. `config/start_layouts.yaml` + seeded jitter; runs without a manifest: factory `row_default` (= the list in "Start poses" above) |
| time to 90 / 95 % coverage | as time to 25 / 50 / 75 %, two more levels |
| exploration efficiency | known reachable area of the final merged map (m^2: the coverage numerator) / sim seconds from team start to stop |
| travel efficiency | the same area / team path length (m^2 per m); per robot: its first-observed free area / its own path length |
| robot utilization | share of start..stop each robot spent per explorer state class, from `explorer_states.csv` (state changes on `/team/status`, recorder receive time): idle = WAIT, IDLE, SETTLE; exploring = PLAN, RESERVE, DRIVE (working on an assigned frontier goal); navigating = BOOT (start-up drive, not to a frontier); recovery = NUDGE (creep after repeated planner refusals), REPLAN_WAIT (route reservation retry); comms_down = no status received for 2.0 s (the explorer reports at 2 Hz), counted from the last receipt; unknown = before the first status |
| cell multiplicity | mapped free cells of the final merged map by the number of robots whose final local map knows them (histogram 1..n, cells and share) |
| latencies | wall-clock time inside the node per tick (perf_counter): allocator per working tick and per phase (frontier extraction, ranking + assignment, stale-claim check) from `allocator.json`; merge (resample of all local maps + publish) from `merger.json`. Not end-to-end message latency |
| bandwidth | only with `record.py --bandwidth` (`BANDWIDTH=1`): serialized CDR bytes and messages received by the recorder per topic, start..stop: `/map`, `/robotK/map`, `/robotK/scan`, `/team/pose`, `/team/status`, `/team/assign`, `/team/frontiers`, `/team/allocator_status`. One subscriber; no DDS or UDP overhead, no fan-out. Off by default because the extra `/robotK/scan` subscriptions load the measured run |
| coverage estimate (runtime, coordinator) | from the merged map only, logged every 5 s in `run.json` (`series_t_m2_attempts_estimate_pct`, `coverage_estimate`): known free / (known free + unknown cells of unknown regions that touch known free space). APPROXIMATE (unknown space behind an unmapped wall gap counts until the gap is seen); never a stop condition and never compared with ground truth at runtime |

### Stop rule option (2026-12-19): `stop_rule:=plateau` (default, unchanged) or `stop_rule:=completion`
COMPLETED when, for `completion_ticks` (default 30) consecutive allocator ticks (each `/team/allocator_status` report
counts once; amended 2026-12-19 after check g2, where a 4.5 s allocator tick made a 2.5 s freshness limit reset the
count forever), the report says the allocator extracted frontiers and offered no (robot, frontier) candidate
to any idle robot, AND no robot was driving (explorer status). A frontier is not offered when its gain is below
MIN_GAIN_M2 (observed), it is exhausted, it is black-listed for that robot (failed there), or the planner gives no
path. Hard cap TIME_LIMIT as before. Under `completion` the run also records `plateau_would_fire_s`. The coverage
estimate is logged only. `logic.team_stop` (the old rule above) was removed: it had no caller.

### Seed (2026-12-19)
The manifest's `seed` drives every random choice of the stack: today only the optional start-pose jitter
(`start_jitter_xy`, `start_jitter_yaw`, default 0 = none). Allocation tie-breaks are deterministic. Gazebo Fortress
has no seed option, so **Gazebo sensor noise (LiDAR gaussian, stddev 0.01 m) is unseeded**: runs with the same seed
are repeated runs, not replays, and are told apart by `trial`. "n seeds" in a table means n repeated runs.

### Unknown-environment rule and priors (2026-12-19)
- No runtime node uses a prebuilt map, a world file, ground truth or a per-world setting (enforced by
  `test/test_runtime_priors.py`). Ground truth is used only by `eval/` (scoring) and offline diagnosis.
- **The one remaining prior: known start poses.** Every robot's spawn pose in a common frame (map_merge-style known
  initial poses): the merger places local maps with it, team_awareness and the spawn TF build teammate poses from it.
  Removing it is Phase 8 (map registration).
- Merge canvas: grows with the map (union of local SLAM map extents), no bounds, the same for every world. The
  `canvas` of `config/worlds.yaml` is the eval scoring canvas only. Results before this change used a per-world
  canvas that contained the whole mapped area, so their /map is the same cell for cell (unit test
  `test_growing_canvas_gives_the_same_map_as_the_old_fixed_canvas`).
- **Simulation assumption, `clear_no_return:=true`:** a +inf LiDAR range is read as "nothing within 10 m" and
  free space is added along it in /map_planning only. True for the Gazebo gpu_lidar; on a real LiDAR +inf can also
  come from glass, dark or specular surfaces, so this option is not evidence for a real robot. /map, the SLAM input
  and every metric are computed without it.

## Addition 2026-12-26: two robot maps compared directly. Definitions above are unchanged

| Metric | Definition |
|---|---|
| `robot_map_shift` per pair | the occupied cells of one robot's final map are laid on those of the other (rigid search +-0.45 m, +-3 deg), only for walls that both have within 0.30 m, at least 200 cells. When the shift is not determined (one straight wall in common: fits within 2.5 % of the best lie more than 0.30 m apart) the smallest counts |
| `robot_maps_agree` | every such pair <= 0.20 m and <= 2 deg (the limits of `merge converged`) |

Why: `merge converged` lays each map on the true walls. These are solid blocks there, so a map also fits inside a wall or on its outer side, 0.15 m away, and the true walls of the warehouse stand several
centimetres beside what the camera sees. In `n7_fact_dc4` it says 0.33 m for robot1 and robot7, whose believed places were never more than 0.09 m wrong. Compared on 13 recorded runs in TEST_RESULTS 5cr.
It says nothing about pairs with too little in common, and nothing about where the robots believed to be: in `n7_fast1` two robots were 0.22 m apart on average and their maps agree. `merge converged` stays for
the comparison with earlier runs.
