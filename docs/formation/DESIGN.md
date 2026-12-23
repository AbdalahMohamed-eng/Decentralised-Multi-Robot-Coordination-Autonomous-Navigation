# Formation assembly: design and Phase B decisions

Labels: decisions are backed by **PLANNED (offline)** measurements unless a line says GAZEBO-EXECUTED.
Nothing here is verified in Gazebo/RViz by the owner yet.

## 1. Architecture

Data flow and module roles: [CODE_REVIEW.md §1](CODE_REVIEW.md#1-architecture-data-flow).

| Layer | Module (ROS-free unless marked) | Responsibility |
|---|---|---|
| Parameters | `assembly_params.py` | user request (formation, robots, spacing, layout, seed), its limits and validation; experiment constants (HOLD_S, tolerances); end-state classification |
| Planning | `formation_catalog.py`, `formation_feasibility.py`, `multi_robot_assembly.py`, `assembly_planner.py` | shape, slot feasibility, assignment, Hybrid A* paths, space-time schedule, footprint verification |
| Planning input | `planning/robust_input.py`, `planning/candidates.py` | averaged start poses from a window of readings; plans from independent averages, choice among them |
| Execution (ROS) | `swarm_mission.py` (node) | collects readings, calls the planner in a background thread, tracks the schedule, safety freeze |
| Positioning (ROS, sim only) | `sim_positioning.py` (node) | ground truth + seeded noise, low-pass filtered, as map→odom |
| Experiment | `assembly_experiment.py`, `experiment/assembly_plan_spread.py`, `experiment/spread_report.py`, `experiment/gazebo_runs_report.py`, `experiment/provenance.py` | offline planner mirror, manifests, hold tracker, spread and run tables, code provenance |
| CLI | `cli/assemble.py`, `langrobot_bringup/launch/assemble.launch.py`, `scripts/assemble.sh` | one entry point; validation through `AssemblyRequest`; offline-only, dry-run, Gazebo session |
| Session (scripts) | `langrobot_bringup/scripts/validation/{sim_run.sh,probe.py,probe_assembly.py,screenshot.py}` | isolated simulation, ground-truth judge, screenshots, result.json |

**Decision: existing modules were not moved into `planning/`/`execution/` packages.** `multi_robot_assembly`,
`formation_feasibility` and `swarm_mission` are imported by protected nodes, tests, probes and the
benchmark; moving them would be a wide rename with no behaviour change and a risk of breaking a
consumer that is not exercised by the unit tests. New code goes into `planning/`, `experiment/`
and `cli/`. A later, separate refactor commit can move the rest once CI exists (CODE_REVIEW finding o).

## 2. Phase B decisions

| # | Decision | Commit | Why | Status |
|---|---|---|---|---|
| B1 | Positioning noise is seeded (`seed`, random when < 0, logged; one stream per robot) | ad1be89 | runs were not reproducible | kept. Same seed = same noise sequence; Gazebo timing still decides which sample is current, so runs are not bit-identical |
| B2 | Plan from the median x/y and circular-mean yaw of 10 readings per robot over 1 s while all stand still (`assembly.planning`) | b0ece5e | one noisy snapshot was the planner input | kept, together with B3 (alone it does not reduce the spread, see §3) |
| B3a | `planning_margin` (+0.06 m on the reservation distance only, safety check unchanged) | 97481bb | the task's preferred fix for the threshold sensitivity | **rejected**, default 0. On layout 2 it made circle, column, cross, double_column and two_teams infeasible in 10/10 draws, and diamond, v and wedge in 7-9/10 |
| B3b | Plan twice from independent averages (two halves of the reading window), use the shorter feasible plan; both pass the same collision/footprint checks | 4b3f799 | next option of the task (re-plan check) | **kept**: smaller spread in 29 of 37 pairs, none newly infeasible. Cost: planned times biased low by selection (1-3 s in the medians), second plan runs in parallel (planning delay 6-14 s in Gazebo) |
| B4 | Offline and online plan, poses used, seed, priority rule, candidates logged in `request.json` / `result.json` | b0ece5e, a9b2b12 | numbers must trace back to a run | kept |
| B5 | Git commit, dirty files, code sha256 recorded by the CLI before launch (probe keeps its own record at probe start) | a9b2b12 | provenance was taken after the launch had started | kept |
| B6 | One parameter schema (`assembly_params.py`) for formation, robots, spacing, layout, seed, hold and tolerances | 4a29bd7 | limits were scattered | kept; the catalogue keeps its own geometric limits (CODE_REVIEW q) |
| B7 | Noise seed in the manifest falls back to the node's start-up log line | 72caf6a | one manifest had `noise_seed: null` after a parameter-read timeout | kept |

## 3. BEFORE / AFTER evidence

All PLANNED (offline). Same 10 noise draws in every variant (base seed 20261219; the BEFORE run had 20 draws and
is cut to its first 10 with `spread_report --draws 10`). Full tables: [OFFLINE_SPREAD.md](OFFLINE_SPREAD.md).

| Variant (file) | Pairs with a spread | Spread smaller / larger | Median change of the spread (max-min) | Newly infeasible pairs |
|---|---|---|---|---|
| BEFORE: 1 reading, 1 plan (`offline_spread_before.json`) | 37 | reference | reference | - |
| margin 0.06 m, 1 reading, layout 2 only (`offline_spread_margin006_l2.json`) | 3 | 3 / 0 (only because most draws became infeasible) | -13.0 s | 5 (circle, column, cross, double_column, two_teams on layout 2) |
| 10 readings, 1 plan (`offline_spread_after.json`, `rows_first`) | 37 | 20 / 17 | -0.2 s | 0 |
| **10 readings, best of 2 (shipped; `offline_spread_after.json`, `rows`)** | 37 | **29 / 8** | **-3.8 s** | **0** |

Largest reductions (shipped vs BEFORE, layout 2): column 24.3 -> 4.6 s, two_teams 19.6 -> 5.3 s; diamond keeps a
wide range (26.3 -> 22.0 s). Largest increases: two_teams layout 3 (10.8 -> 20.9 s) and layout 1 (6.4 -> 10.7 s).
With 10 draws per pair the min-max range is itself uncertain; the owner chose 10 instead of 20 draws on
2026-12-19 to save time.

Interpretation: averaging the input does not remove the sensitivity, because even millimetres change the discrete
path search and the greedy delay search (CODE_REVIEW c). Taking the shorter of two plans cuts the long tail of
the distribution; it is a choice among plans that are all checked against the same safety distance.
