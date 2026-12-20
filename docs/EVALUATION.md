# Evaluation methodology and results

All results are simulation or offline-model results. None is evidence of physical safety or real-robot
performance.

## Evidence labels

| Label | Meaning |
|---|---|
| `GAZEBO-EXECUTED` | Measured in a real Gazebo session (ros2_control, SLAM Toolbox, Nav2, the ROS nodes), judged against Gazebo ground truth |
| `PLANNED (offline)` | Produced by the pure-Python planner or an offline model with no Gazebo; a plan, not an execution |
| `UNVERIFIED IN GAZEBO` | Code or document written without a Gazebo run; must not be read as a pass |
| `NOT RUN` | Defined in a plan but not executed |

A result is "verified" only after a Gazebo run plus a visual check in RViz with the evidence recorded
([TEST_RESULTS.md](TEST_RESULTS.md)). Planned and executed values are never mixed in one column without a label.

## Metrics

| Metric | Definition | Source |
|---|---|---|
| Assembly time | request → start of the first 10 s window in which every robot is within tolerance of its slot (ground truth) | `probe_assembly.HoldTracker`, `result.json` |
| Planned makespan | EXECUTING → last robot parked, from the schedule | `assembly_planner`, `planned.json` |
| Planning delay | request → EXECUTING (6 to 14 s of simulated time with two plans in parallel) | `result.json` |
| Slot error | position (tolerance 0.15 m) and yaw (0.25 rad drivable, 0.6 rad static) at the end | `slot_errors_gt_end` |
| Cross-track / along-track error | follower deviation from the leader's driven path | `metrics_logger` |
| Footprint overlap | oriented 0.34 × 0.20 m rectangles, separating-axis test, 2 Hz, ground truth | `metrics_logger`, probe |
| Static clearance | footprint to nearest occupied map cell (5 cm cells, approximate) | `metrics_logger` |
| Stop latency | E-stop or fault injection → all robots at standstill | Tier 2 probe |
| Spread | max − min planned makespan over 10 noisy-pose draws per formation/layout pair | `assembly_plan_spread`, `spread_report` |

## Experiments

| Experiment | Design | Document |
|---|---|---|
| Column acceptance | One continuous session: initial formation, straight, left and right turns, multiple goals, stop and resume, communication failure, obstacle detour, RViz goal | [TEST_RESULTS.md](TEST_RESULTS.md) §1 |
| Stabilisation baseline | Safety and fault scenarios B01 to B06, S01 to S14, with explicit FAIL and NOT TESTED rows | [validation/LANGROBOT_BASELINE_RESULTS.md](validation/LANGROBOT_BASELINE_RESULTS.md) |
| Tier 1 benchmark | 476 planned trials, reduced staged design, integrity audit | [formations/FORMATION_BENCHMARKING.md](formations/FORMATION_BENCHMARKING.md), [formations/TIER1_REDUCED_EXPERIMENT_DESIGN.md](formations/TIER1_REDUCED_EXPERIMENT_DESIGN.md) |
| Tier 2 campaign | Lean plan, 22 Gazebo trials: assembly, hold, reassembly, navigation, E-stop, faults | [validation/TIER2_GAZEBO_TEST_PLAN.md](validation/TIER2_GAZEBO_TEST_PLAN.md), [validation/TIER2_GAZEBO_RESULTS.md](validation/TIER2_GAZEBO_RESULTS.md) |
| Assembly spread | 37 formation/layout pairs, BEFORE vs AFTER the planner-input changes, 10 noise draws | [formation/OFFLINE_SPREAD.md](formation/OFFLINE_SPREAD.md) |
| Assembly in Gazebo | one run per formation, layout 2, seed 2 | [formation/GAZEBO_RUNS.md](formation/GAZEBO_RUNS.md) |

## Results summary

### Column acceptance run (`GAZEBO-EXECUTED`, 2026-11-25, 385 s sim, 50.67 m driven)

| Metric | Value |
|---|---|
| Robot–robot footprint overlaps | 0 |
| Static-obstacle contacts | 0 |
| Minimum centre distance between robots | 0.593 m |
| Cross-track error, mean / max | 0.017 m / 0.114 m |
| Along-track error, mean / max (excluding the communication-failure catch-up) | 0.076 m / 0.61 m |
| Follower localisation error, max | 0.040 to 0.051 m |

### Assembly planner spread (`PLANNED (offline)`)

Planner changes B2 + B3b (10 averaged readings, best of two plans) reduced the min–max spread in 29 of 37
pairs and increased it in 8, with a median change of −3.8 s and no newly infeasible pair. The
rejected `planning_margin` variant made five layout-2 formations infeasible in 10 of 10 draws. On layout 2
there is no clear fastest formation among `two_teams`, `double_column`, `column`, `circle` and `v` (planned
medians 70.4 to 71.5 s, overlapping ranges); `cross`, `wedge` and `diamond` are slower.

### Assembly in Gazebo (`GAZEBO-EXECUTED`, layout 2, seed 2, checked by the owner on 2026-12-19)

Eight formations assembled with zero collisions; time from request 75.8 s (`v`) to 93.0 s (`diamond`); minimum
footprint gap 0.246 m (`circle`) to 0.365 m (`cross`); real-time factor 0.089 to 0.165. `row` is infeasible on
this layout. One run per formation is one random draw, so these runs rank nothing.

### Tier 2 (`GAZEBO-EXECUTED`, 2026-12-04)

12 PASS, 3 FAIL, 7 BLOCKED, 0 serious safety failures. The three failures are planner refusals before any
motion (A-02 column→two_teams, A-03 column→diamond, C-04 double_column→column); the blocked trials depend on
them. All three E-stop trials and both executed fault trials stopped the swarm (E-stop standstill within
0.14 s, displacement after the command at most 0.034 m) and recovered. A-04 (column→cross) executed with a
minimum outline gap of 0.177 m against a planned 0.20 m.

## Threats to validity

- **Single environment family.** Warehouse and factory worlds with five fixed start layouts; no randomised
  maps.
- **Few repetitions.** Gazebo evidence is mostly one seed per condition. Offline spread uses 10 draws, so its
  min–max range is itself uncertain.
- **Simulated positioning.** Followers use ground truth plus seeded noise, not SLAM or AMCL; the leader uses
  real LiDAR + SLAM. Results do not transfer to a real localisation stack.
- **Software drift.** A system `apt upgrade` on 2026-12-16 changed Fast DDS, rclcpp, ros2_control,
  gz_ros2_control and SLAM Toolbox; results from before and after come from different software and are labelled
  as such ([formations/KNOWN_LIMITATIONS.md](formations/KNOWN_LIMITATIONS.md), note B-27).
- **Selection bias in planning.** Taking the shorter of two plans biases planned times low by 1 to 3 s in the
  medians (documented in [formation/DESIGN.md](formation/DESIGN.md)).
- **Evidence outside git.** Raw run folders and screenshots (about 30 MB for assembly runs) live on the
  developer's machine; the repository keeps JSON/CSV summaries and SHA-256 manifests
  (`results/formation/gazebo_screens_sha256.txt`).
- **Not a safety validation.** The software E-stop is not safety rated; no physical robot was used.

## How to reproduce

```bash
# offline planner spread (no Gazebo), 10 noise draws per pair
ros2 run langrobot_formation assembly_plan_spread --help
# one Gazebo session per formation from a clean tree
scripts/formation_gazebo_runs.sh
# render the run table from the run folders
python3 -m langrobot_formation.experiment.gazebo_runs_report --help
# unit tests (no ROS)
cd langrobot_formation && PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -p no:launch_testing test
```

Run folders are written to `~/.ros/langrobot_assembly/<date>_<formation>_n<robots>_sp<spacing>_l<layout>/`.
Only one simulation can run at a time (lock `/tmp/langrobot_validation.lock`).
