# Formation results

> Raw data named here (`results/`, `validation_logs/`, `benchmark_results/`) is not in this folder. It is in the tag `archive/formation-assembly` or on the development computer.

Terminology: **PLANNED** = evaluated by the real generator, feasibility check and planner, not executed (Tier 1);
**GAZEBO-EXECUTED** = actually executed in the simulation (Gazebo runs, Tier 2). A planned clearance is not a measured
Gazebo clearance, and zero planned footprint violations do not establish real-world safety. Planning CPU time (per
trial, one process) and wall-clock runtime (whole run, 6 worker processes) are different metrics. Four seeds are a
limited robustness check, not statistical evidence that one formation is superior.

Status words: **PASS** verified · **FAIL** tested and failed · **BLOCKED** could not be executed · **NOT TESTED**.
Gazebo = headless seven-robot simulation through `regress.sh` (one at a time, isolated); evidence in
`~/ackermann_ws/validation_logs/20261204/`. Simulation results are **not** evidence of physical safety or physical
deployment readiness; static side-lane formations are simulation-only by the owner's decision.

## 1. Offline tests

| Suite | Result |
|---|---|
| `test_formation_catalog.py` (generation, validation, footprints, drivability, custom files, spacing shorthand) | 52 PASS |
| `test_formation_feasibility.py` (real planner on synthetic maps; planned, not executed) | 13 PASS |
| `test_formation_request.py` (ConfigureFormation conversion, CLI validation before sending) | 27 PASS |
| `test_formation_benchmark.py` (matrix, reproducible starts across processes, area rule, ranking with hard rejection, resume, reduced staged design) | 11 PASS |
| complete `langrobot_formation` suite | **288 PASS** (final regression, 2026-12-04 after Tier 2) |

## 2. Gazebo integration of the execution path (factory world, seed 1)

The development runs are kept, not hidden: each one found a real defect that was fixed before the next.

| Run | Verdict | Finding / fix |
|---|---|---|
| `G15_uf_core` | NO RESULT | harness: the factory launch runs the operator flow; the probe waited for READY (fixed: assemble 0 + confirm first) |
| `G15b_uf_core` | FAIL | invalid requests rejected and V preview planned with nothing moving (PASS parts); EXECUTE refused "robots still moving": 0.2 s speed estimate from positioning with 2 cm noise (fixed) |
| `G15c_uf_core` | FAIL | still refused: the supervisors' `allowed_speed` is a speed cap, not the command (my misreading; fixed: the mission reads the final commands `cmd_vel_stamped`, read-only) |
| `G15d_uf_core` | FAIL | column -> V executed (7 robots together, 21.4 m, 51 s, minimum outline gap 0.347 m ground truth, no collision); FROZEN: settle check on noisy estimates, then a 0.54 rad heading error. V -> column reached READY and the column drove a goal. Fixed: robust settle check, per-robot correction passes |
| `G15e_uf_core` | FAIL | V froze: heading correction found no path between neighbours; V -> column froze correctly on the runtime separation guard (0.378 m < 0.38 m; outlines 0.163 m apart vs 0.263 m planned: ~0.10 m tracking deviation). Fixed: reserved gap 0.35 m for formation plans, static-formation heading policy |
| `G15e_uf_estop` | **PASS** | |
| `G15e_uf_fault` | FAIL (recovery) | freeze and hold PASS; re-plan from the interrupted positions impossible. Added rear-first / nearest-first priority orders |
| **`G15f_uf_core`** | **PASS** | below |
| **`G15f_uf_estop`** | **PASS** | below |
| **`G15f_uf_fault`** | **FAIL** (recovery only) | below |

### G15f (final code)

* **uf_core PASS** (0 collisions): 4 invalid requests rejected, nothing moved; V preview planned (1 m ahead), nothing
  moved; column -> V executed in 25.2 s sim (planned 21.7 s), minimum complete-footprint gap 0.379 m (ground truth),
  one correction pass, follower_2 heading error 0.51 rad accepted under the static-formation policy (position within
  0.15 m, actual footprints checked); STATIC_HOLD; a navigation goal while held: leader moved 0.000 m, phase stayed
  STATIC_HOLD; V -> column 31.3 s, minimum gap 0.25 m, existing column verification -> READY; the column then drove a
  2 m goal: SUCCEEDED.
* **uf_estop PASS**: E-stop at 31 % of a column -> diamond transition: acknowledged by all 7 within 0.07 s sim, motion
  ceased within 0.09 s; FROZEN; still during the stop and after reset + resume (TRANSITION_FROZEN, nothing moved);
  explicit re-execute from the interrupted positions -> diamond STATIC_HOLD, minimum gap 0.327 m.
* **uf_fault FAIL (recovery)**: follower_3's front sensors dropped at 31 %: FROZEN ("front stale"), swarm held,
  everybody still; after repair + recovery still FROZEN and still (PASS). Re-executing the diamond from the interrupted
  positions was not plannable at any anchor and priority order ("no path for robot 7 to slot 6"): the swarm stays
  FROZEN. Limitation of the prioritised planner from tightly packed interrupted configurations; the operator must
  choose another formation. Recorded, not hidden.

## 3. Tier 1 (PLANNED, not executed)

### 3.1 Runs

| Run | Status |
|---|---|
| `benchmark_results/tier1_20261204/` (original 5 280-trial design) | **stopped by the owner's request** at 924 trials (all `open`, 11 formations complete); kept unchanged as reference (`STOPPED.txt`, `PRESERVED_SHA256.txt`) |
| **`benchmark_results/tier1_reduced_20261204/`** (approved reduced design, TIER1_REDUCED_EXPERIMENT_DESIGN.md) | **complete**: 476 trials (A2 44, B 252 new + 42 reused from A2, C 180); 09:48:14-10:10:24 = **22 min wall** (stages 140 s / 712 s / 478 s), 6 workers, git HEAD e5237b6 + uncommitted working tree (recorded in `config.json`) |

Audit (`scripts/formations/audit_tier1_reduced.py` -> `audit.json`), all **PASS**: 476 records = 476 expected
(224 + 12 x 21), 0 duplicates, 0 missing, 0 unexpected, all labelled PLANNED, stage labels consistent, trials.jsonl and
summary.json identical to the per-trial file, 40 start configurations identical in two separate processes, 69 keys
shared with the stopped run with identical outcomes.

### 3.2 Catalogue and environments

Stage A: 21 of 22 formations passed; **inverted_v excluded** (not assemblable in `open` from either start: "no path
for robot 2 to slot 1"). Geometry: all 22 GEOMETRY_VALID at scales 1.0 and 1.25 (orientation 0).

Feasibility at seed 1, scale 1.0, orientation 0 (21 formations x 2 starts per condition):

| Condition | all | column start | scattered start |
|---|---|---|---|
| open (factory zone A) | 0.955 | 0.955 | 0.955 |
| main_aisle (3.5 m) | 0.571 | 0.619 | 0.524 |
| narrow_aisle (1.8 m) | **0.095** | 0.190 | 0.000 |
| dense (factory_dense) | 0.643 | 0.619 | 0.667 |
| warehouse | 0.952 | 1.000 | 0.905 |

Formation x condition (seed 1; `cs` = column start / scattered start, 1 = assemblable):

| formation | open | main_aisle | narrow_aisle | dense | warehouse |
|---|---|---|---|---|---|
| column (control) | 11 | 11 | 10 | 11 | 11 |
| two_teams (control) | 11 | 10 | 10 | 11 | 11 |
| diamond | 11 | 11 | 10 | 11 | 11 |
| staggered | 11 | 11 | 10 | 11 | 11 |
| arrow, cross, double_column, grid, rectangle, square, triple_column, wedge | 11 | 11 | 00 | 11 | 11 |
| circle | 11 | 10 | 00 | 00 | 11 |
| echelon_left | 11 | 00 | 00 | 10 | 11 |
| v, custom_example | 11 | 00 | 00 | 01 | 11 |
| echelon_right | 11 | 00 | 00 | 00 | 10 |
| row | 11 | 00 | 00 | 00 | 10 |
| semicircle, three_teams, two_teams_side | 11 | 00 | 00 | 00 | 11 |

Only column, two_teams, diamond and staggered can be assembled inside the 1.8 m aisle, and only from a column start.

Variations (Stage B): spacing 1.25 vs 1.0 (column start): open 1.00 vs 0.955, main_aisle 0.571 vs 0.619, dense
**0.333** vs 0.619. Orientation 90 deg (open, column start): **0.333** vs 0.955 at 0 deg.

Limiting constraints of the 157 non-assemblable trials: slot on or near an obstacle 65, formation does not fit the
condition's area 48, no Ackermann path for a robot 37, approach lane blocked 6, no conflict-free schedule 1.
Footprint violations: **0** in 476 trials.

Over the 319 assemblable trials: planned makespan 38.0 +- 26.5 s (0-115.5), total path 34.9 +- 23.2 m (0-81.0),
minimum complete-footprint gap 0.362 +- 0.031 m (min **0.311**), minimum chassis-to-obstacle gap 1.05 +- 1.00 m
(min **0.116**), planning CPU 13.4 +- 14.2 s (0.75-87.4).

**Dense-world disclosure.** `factory_dense.sdf` (seed 1, 24 obstacles) was generated with
`COLUMN_LANE = (6.0, 1.3, 1.0, 9.2)` in `scripts/formations/make_factory_worlds.py`: no obstacle **centre** lies in
x 4.7-7.3 m, y 1.0-9.2 m (2.6 m x 8.2 m; obstacle edges may reach up to ~0.72 m into it, half a pallet diagonal).
It was kept clear deliberately so that the mission can form its first column at the rendezvous (6.0, 8.0, 90 deg),
whose column runs back to y = 3.2 m. It keeps exactly the column's footprint and approach lane free and can therefore
favour column-like formations (column, two_teams, staggered, diamond) in every dense result above and below.

### 3.3 Robustness (Stage C, seeds 1-4, scale 1.0, orientation 0)

Selection by the fixed rule (`selection.json`): 14 eligible static formations, Pareto set {circle, cross,
custom_example, diamond, double_column, rectangle, square, triple_column, v}, one per family ->
**diamond (blocks), cross (others), double_column (lanes), v (V family)** + controls **column, two_teams**.

| formation | conditions feasible (seed 1) | mean makespan [s] | mean total path [m] | mean min footprint gap [m] | mean min obstacle gap [m] | mean CPU [s] |
|---|---|---|---|---|---|---|
| column | 5 | 34.4 | 30.2 | 0.40 | 1.16 | 12.9 |
| two_teams | 5 | 31.4 | 32.2 | 0.39 | 0.98 | 12.8 |
| diamond | 5 | 42.2 | 35.8 | 0.35 | 1.01 | 12.7 |
| cross | 4 | 39.9 | 39.2 | 0.34 | 0.97 | 20.5 |
| double_column | 4 | 43.6 | 40.1 | 0.35 | 0.91 | 15.8 |
| v | 3 | 42.6 | 39.9 | 0.34 | 1.13 | 17.8 |

Consistency over 4 seeds (from `audit.json`, `stageC_consistency`; feasible seeds / 4, planned makespan mean +- sd
[min-max], minimum planned complete-footprint gap; column-start makespan 0.0 s for the column = already in place):

| formation | start | open | main_aisle | narrow_aisle | dense | warehouse |
|---|---|---|---|---|---|---|
| column | column | 3/4: 0.0 +- 0.0 s [0.0-0.0], gap >= 0.423 m | 4/4: 0.0 +- 0.0 s [0.0-0.0], gap >= 0.410 m | 4/4: 0.0 +- 0.0 s [0.0-0.0], gap >= 0.412 m | 4/4: 0.0 +- 0.0 s [0.0-0.0], gap >= 0.410 m | 4/4: 0.0 +- 0.0 s [0.0-0.0], gap >= 0.420 m |
| column | scattered | 4/4: 66.6 +- 9.2 s [54.6-75.0], gap >= 0.353 m | 4/4: 76.0 +- 13.5 s [61.8-94.2], gap >= 0.336 m | 0/4 | 4/4: 69.2 +- 8.5 s [61.0-79.5], gap >= 0.340 m | 4/4: 66.3 +- 4.3 s [61.1-70.7], gap >= 0.351 m |
| two_teams | column | 3/4: 8.7 +- 0.3 s [8.5-9.1], gap >= 0.415 m | 4/4: 8.8 +- 0.6 s [8.0-9.5], gap >= 0.394 m | 4/4: 8.2 +- 0.2 s [8.0-8.5], gap >= 0.407 m | 4/4: 8.4 +- 0.5 s [8.0-9.0], gap >= 0.401 m | 4/4: 8.0 +- 0.5 s [7.5-8.6], gap >= 0.413 m |
| two_teams | scattered | 4/4: 61.9 +- 11.7 s [46.5-74.4], gap >= 0.353 m | 0/4 | 0/4 | 4/4: 67.2 +- 15.3 s [53.8-89.0], gap >= 0.318 m | 4/4: 63.3 +- 8.3 s [54.8-73.7], gap >= 0.317 m |
| diamond | column | 3/4: 19.2 +- 1.2 s [17.8-19.9], gap >= 0.331 m | 4/4: 17.9 +- 0.8 s [17.2-19.1], gap >= 0.318 m | 4/4: 17.2 +- 0.7 s [16.3-17.9], gap >= 0.334 m | 4/4: 18.4 +- 1.7 s [16.5-20.3], gap >= 0.331 m | 4/4: 18.1 +- 1.8 s [15.8-19.8], gap >= 0.346 m |
| diamond | scattered | 4/4: 56.5 +- 13.3 s [43.8-75.2], gap >= 0.315 m | 4/4: 87.8 +- 6.4 s [79.0-93.9], gap >= 0.319 m | 0/4 | 4/4: 61.1 +- 14.5 s [52.4-82.8], gap >= 0.333 m | 4/4: 61.1 +- 4.9 s [55.6-66.8], gap >= 0.318 m |
| cross | column | 3/4: 16.9 +- 0.3 s [16.6-17.2], gap >= 0.349 m | 4/4: 17.2 +- 0.9 s [16.5-18.5], gap >= 0.354 m | 0/4 | 4/4: 17.3 +- 0.5 s [17.0-18.1], gap >= 0.342 m | 4/4: 17.1 +- 0.3 s [16.7-17.3], gap >= 0.324 m |
| cross | scattered | 4/4: 51.5 +- 8.0 s [41.7-61.2], gap >= 0.341 m | 4/4: 77.5 +- 5.2 s [70.4-82.3], gap >= 0.354 m | 0/4 | 4/4: 59.0 +- 14.6 s [44.0-77.1], gap >= 0.316 m | 4/4: 54.8 +- 1.9 s [53.3-57.6], gap >= 0.311 m |
| double_column | column | 3/4: 18.6 +- 2.8 s [16.9-21.9], gap >= 0.339 m | 4/4: 19.6 +- 2.1 s [16.7-21.3], gap >= 0.345 m | 0/4 | 4/4: 19.1 +- 2.1 s [17.2-21.6], gap >= 0.321 m | 4/4: 21.0 +- 1.4 s [18.9-21.9], gap >= 0.349 m |
| double_column | scattered | 4/4: 54.7 +- 9.7 s [41.2-64.2], gap >= 0.327 m | 4/4: 83.3 +- 2.9 s [80.8-87.4], gap >= 0.320 m | 0/4 | 4/4: 61.7 +- 14.0 s [45.0-77.3], gap >= 0.343 m | 4/4: 55.2 +- 5.0 s [50.0-60.1], gap >= 0.351 m |
| v | column | 3/4: 23.2 +- 0.1 s [23.1-23.3], gap >= 0.359 m | 0/4 | 0/4 | 0/4 | 4/4: 23.3 +- 1.4 s [22.1-25.2], gap >= 0.328 m |
| v | scattered | 4/4: 55.6 +- 10.9 s [40.8-67.0], gap >= 0.315 m | 0/4 | 0/4 | 4/4: 58.1 +- 13.8 s [43.2-75.5], gap >= 0.320 m | 4/4: 53.2 +- 5.5 s [49.3-61.2], gap >= 0.322 m |

Outcomes are consistent per formation x condition x start (all 4/4 or 0/4) **except the column start in `open`: 3/4
for every formation, column included**. Cause (verified): the benchmark's start noise (+-3 cm per robot) put two
column robots 0.574 m apart at disc level in seed 4, below the 0.58 m that transition plans reserve (0.35 m gap),
so no plan can start. Real consequence: a transition cannot start from a column whose spacing is more than ~5 cm
short (robot centres < ~0.75 m). Reported as found; margin and seed unchanged.
Makespans vary little from a column start (sd 0.1-2.8 s, e.g. diamond 17.2-19.9 s, v 22.1-25.2 s) and much from
scattered starts (sd 2-15 s, e.g. diamond 43.8-93.9 s), as expected from random first-assembly distances.

### 3.4 Runtime and early rejection

Wall time 22 min for 476 trials (2.8 s per trial with 6 workers), versus 7.0 s per trial in the stopped run (open only).
Infeasible trials in the narrow aisle and dense area mostly fail **before planning**, at the slot check (slot on or near
an obstacle 65, outside the condition's area 48, approach lane blocked 6: 119 of 157 failures), which costs milliseconds; the expensive failures are
those where every anchor and priority order is planned and fails (no Ackermann path, no schedule: 38). Planning CPU of
assemblable trials: 13.4 s mean, 87.4 s max per trial (one process).

### 3.5 Interpretation (planned results only; no formation is "best" universally)

* Open area and warehouse: almost every formation is assemblable; column and two_teams have the shortest planned
  makespans and largest clearances; among static formations diamond and cross are fastest.
* Narrow 1.8 m aisle: only column, two_teams, diamond and staggered, and only as a transition from a column.
* Dense obstacles: diamond, cross, double_column (and the controls) remain assemblable; V only from scattered starts;
  larger spacing halves feasibility.
* Rotated (90 deg) static formations are much harder to plan (0.33 vs 0.955).

## 4. Tier 2 (GAZEBO-EXECUTED, lean plan)

Details: `docs/validation/TIER2_GAZEBO_RESULTS.md`. 22 trials (owner's lean plan): **12 PASS, 3 FAIL, 7 BLOCKED,
0 serious safety failures**. Every executed E-stop / fault trial (E-02, E-03, E-05, F-01, F-05) passed safety and
recovery (standstill <= 0.14 s, <= 0.034 m after an E-stop command, freeze, no motion until explicit re-execution).
Column assembly, 60 s hold, column navigation (2 routes) and column <-> cross / double_column transitions passed.
Failures: three transitions from or to the column were refused before motion because the real column's spacing
(0.75-0.85 m) leaves boxed-in robots no Ackermann path in the planner's model (Tier 1 predicted the mechanism). Executed
clearance fell to 0.177 m in A-04 (planned >= 0.20 m; hard limit 0.10 m). two_teams was not executed in Tier 2.

## 5. Status per completion criterion (formation programme §14)

| Criterion | Status | Evidence |
|---|---|---|
| All specified geometries implemented or documented as unsupported | **PASS** | 21 types + custom (FORMATION_CATALOG.md); inverted_v not assemblable at the open site (Tier 1 Stage A) |
| Operator selects formations from the terminal | **PASS** (service path, Gazebo); live CLI program **NOT TESTED** against Gazebo | `/langrobot/configure_formation` used by every G15 / Tier 2 trial; CLI unit-tested (27 tests) |
| Spacing and parameters configurable | **PASS** (offline / PLANNED); Gazebo used defaults | catalogue + request tests; Tier 1 spacing 1.25 / orientation 90 |
| Custom formations can be loaded | **PASS** (offline / PLANNED); **NOT TESTED** in Gazebo | custom file tests; Tier 1 custom_example |
| Dry-run previews do not move robots | **PASS** | G15b-f, Tier 2: nothing moved in any preview or refusal |
| Invalid configurations rejected | **PASS** | G15 uf_core, unit tests |
| Feasible formations assembled by the seven robots | **PASS** for column, cross, double_column (normal Gazebo execution); diamond and v **recovery-only** evidence in the Tier 2 campaign (reached only in re-executions after an E-stop / fault: diamond E-02 and the G15f E-stop run, v F-05); outside Tier 2 the development integration run G15f `uf_core` executed column -> v normally once; **FAIL** where the plan was refused (A-02, A-03, C-04); two_teams **NOT TESTED** (never executed in Gazebo) | TIER2_GAZEBO_RESULTS.md |
| Tested transitions operate safely | **PASS** | 0 collisions / contacts, min outline gap >= 0.177 m, refusals before motion |
| Safety supervisors keep final command authority | **PASS** | architecture unchanged; E-stop / fault trials |
| Benchmarking reproducible | **PASS** | Tier 1 audit (476 records, reproducible starts, determinism vs stopped run) |
| Best formations identified for defined conditions | **PASS (PLANNED)**; Gazebo confirmation limited | FORMATION_RESULTS.md §3.3-3.5 |
| Existing functionality passes regression | **PASS** offline (288 tests); Gazebo: navigation, E-stop, sensor / comm faults, assembly exercised in Tier 2; the dedicated existing regression scenarios were **NOT re-run** after this programme | §1, Tier 2 |

Known limitations and the operator recovery procedure: FORMATION_TRANSITIONS.md (recovery analysis, procedure) and
TIER2_GAZEBO_RESULTS.md §3.

## 6. Limitations preserved at closure (2026-12-04)

1. **two_teams has not been normally executed in Gazebo** (A-02 refused; holds, return and navigation BLOCKED or not run).
2. **diamond and v have recovery-only execution evidence in the Tier 2 campaign** (reached only in re-executions after an
   E-stop or fault). Outside Tier 2: diamond only as E-stop recovery (G15f); v once as a normal transition in the
   development integration run G15f `uf_core` (not part of the Tier 2 matrix).
3. **The older dedicated Gazebo regression scenarios have not been re-run** after this programme.
4. **No physical robot validation has been performed**; all execution evidence is simulation.
5. **A-02, A-03 and C-04 remain unresolved** (TIER2_ENGINEERING_REVIEW.md; solution options are proposals only).
6. **A-04 achieved a minimum actual (ground-truth) outline gap of 0.177 m** (planned >= 0.20 m; hard limit 0.10 m).
