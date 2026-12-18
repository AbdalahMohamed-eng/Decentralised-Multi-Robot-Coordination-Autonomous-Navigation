# Experiment: which formation do 7 robots assemble into fastest, from scattered starts?

**Status: PILOT DONE (1 layout, seed 2); full run NOT RUN.** Everything below is checked against the code of
commit `2c9875e` (+ this branch). The first design (written without reading the code) had errors; they are corrected here.

## 1. Real definitions found in the code

| Item | Real value / location |
|---|---|
| Gazebo | Ignition Fortress 6.18.0 (`ign gazebo --versions`); ROS 2 Humble |
| Start layouts | **The simulator's own**: `prior_map.deployment(cfg, world, seed)` (`launch/formation_sim.launch.py:120`). The Tier 1 `formation_benchmark.starts_for` layouts are **different** (other region/keep-out); Tier 1 planned numbers are NOT used |
| Planned times | recomputed offline on the exact spawn poses with the mission's own call (`assembly_experiment.OfflinePlanner`: `find_assembly`, anchor = rendezvous, `transition_multi_params`) - label PLANNED (recomputed) |
| First assembly path | `ConfigureFormation` EXECUTE from `AWAITING_FORMATION` (`swarm_mission.py:1649`), anchor `rendezvous` (0,0,0), single anchor step |
| Tolerances | `swarm_warehouse.yaml` `assembly.position_tolerance` 0.15 m, `yaw_tolerance` 0.25 rad; static formations accept heading error up to `static_yaw_tolerance` 0.6 rad (`swarm_mission.py:217`); 2 correction passes (`swarm_mission.py` `_ft_verification`) |
| Assembled (this experiment) | all 7 within tolerance, ground truth, continuously for 10 s (`HoldTracker`); time = start of that window minus t0 (t0 = request) |
| Drivable | only `column` and `two_teams`; the other 7 are static-only in simulation (navigation cancelled: "static formations are never driven") |
| Route D-03 | column route W1 = (4.0, 0.0, 0 deg): `tier2_matrix.py:25` `W['W1']`, S06 in `TIER2_GAZEBO_TEST_PLAN.md` |
| Session | `regress.sh <prefix> uf_assemble:<formation>:<seed>@warehouse#<seed>` (`GUI=1` for Gazebo GUI + RViz) through `sim_run.sh` (private network namespace; GUI and RViz are visible through it - tested) |
| Row | INFEASIBLE in the warehouse for every seed: `slot 6 at (0.00, -2.40): obstacle clearance 0.21 m < required 0.27 m` (static geometry, not the start) |

## 2. Offline feasibility (PLANNED, recomputed; 9 formations x seeds 1-5)
Row infeasible for all seeds. Wedge and circle infeasible for seed 1 ("no path"), circle also for seeds 3 and 4. Seed 2 and 5: 8 of 9
feasible, hence the pilot on seed 2. File: `validation_logs/20261218/formation_assembly/planned_recomputed.json`.

## 3. Trial = one fresh session per (layout, formation), order randomised and recorded (`order.json`)
assemble (t0 = request) -> 10 s hold -> assembly metrics frozen -> ONE goal D-03. Static formation: `NAV_REFUSED_STATIC` with the
phase text / log lines. Separate step (not assembly time): request column; if executed, drive D-03.

## 4. Pilot A result - SUPERSEDED (old stand-still check; see pilot B) (seed 2, GAZEBO-EXECUTED vs PLANNED recomputed; commit f7c2439 / 6a4392b, see manifests)
| Formation | planned s | executed s | min footprint gap m | nav D-03 direct | return-to-column + D-03 |
|---|---|---|---|---|---|
| column | 81.1 | 91.0 | 0.356 | SUCCEEDED, err 0.18 m, 13.1 s | n/a (already drivable) |
| two_teams | 84.4 | 79.2 | 0.356 | SUCCEEDED, err 0.24 m, 12.8 s | n/a |
| diamond | 68.7 | 78.0 | 0.326 | NAV_REFUSED_STATIC | executed, SUCCEEDED, err 0.24 m |
| cross | 74.8 | 88.8 | 0.340 | NAV_REFUSED_STATIC | executed, SUCCEEDED, err 0.28 m |
| wedge | 73.4 | 82.7 | 0.277 | NAV_REFUSED_STATIC | executed, SUCCEEDED, err 0.22 m |
| v | 69.1 | 82.6 | 0.295 | NAV_REFUSED_STATIC | FROZEN: correction of follower_5 not possible: no path |
| circle | 68.7 | 87.1 | 0.313 | NAV_REFUSED_STATIC | slots reached, stuck in FORMATION_VERIFICATION (old stand-still check), not driven |
| double_column | 69.4 | 82.7 | 0.354 | NAV_REFUSED_STATIC | same as circle |
| row | INFEASIBLE (no session) | - | - | - | - |
Zero collisions, 0 correction passes, 0 replans in all 8 assembled sessions. Executed times include the mission's planning latency
(10-18 s sim before EXECUTING). One pilot layout: no ranking is claimed. Executed times are NOT comparable to Tier 2 (different code state).

## 5. Measured cost
8 sessions + 1 lost start-up + 1 aborted = about 146 min wall; per assembled session 11.7-23.7 min (mean 16.9 min).
Full run estimate: 5 layouts x about 8 sessions = 40 sessions, about 11 h (not the earlier 6 h guess).

## 6. Known problems
Start-up failure (cross, first try: sim stalled at 6.5 s sim time, no leader odom; re-run succeeded). `2c9875e` still has the OLD stand-still
check (fixed only in an uncommitted tree); circle and double_column sat in `FORMATION_VERIFICATION` 'waiting for all robots to stand still' until the probe gave up (cause consistent with that old check, not isolated); it also may affect
column/two_teams timing. Seed 1 differs in feasibility (wedge, circle).


## Navigation results of pilot A and pilot G: UNRELIABLE (2026-12-18)

The D-03 goal W1 = (4.0, 0.0) equals the position the return-to-column transition gives the formation (anchor 4.0 m ahead of
the leader), and `drive()` accepted the status of a goal it had not sent. See `docs/TEST_RESULTS.md` section 10. The
`return-to-column + D-03` and `nav D-03 direct` columns of the pilot A table above must not be quoted (the
`NAV_REFUSED_STATIC` entries stay valid). Redesign proposed, NOT approved or implemented: assembly sessions end after the
10 s hold and the screenshots; navigation becomes a separate session type for column and two_teams only.
