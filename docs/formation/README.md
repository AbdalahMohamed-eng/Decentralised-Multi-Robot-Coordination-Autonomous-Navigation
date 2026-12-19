# Formation assembly (LangRobot, simulation)

Seven Ackermann robots start scattered in the warehouse world (one of five fixed start layouts) and
drive into a formation chosen by the user (column, row, two_teams, double_column, v, wedge, circle,
diamond, cross). A central planner in the mission node assigns robots to slots, plans one Hybrid A*
path per robot and schedules the start times so that no two footprints come closer than the safety
distance. The robots then follow the schedule. A formation counts as assembled when every robot has
stayed within tolerance of its slot (ground truth) for 10 s. Everything here is **simulation (Gazebo
Fortress)**, not real-robot evidence.

## Which formation is fastest?

Short answer: **on the test layout 2 there is no clear winner** among two_teams, double_column, column,
circle and v; cross, wedge and diamond are slower. Across the five layouts, v has the lowest median on layouts 1, 3
and 4, but its range overlaps the second-best formation on every layout.

| Layout 2 | PLANNED median [min-max] (offline, 10 noisy draws, as the mission plans) | GAZEBO-EXECUTED assembled from request (one run; checked by the owner 2026-12-19) |
|---|---|---|
| two_teams | 70.4 s [68.9-74.2] | 78.3 s |
| double_column | 70.5 s [69.0-74.2] | 76.8 s |
| column | 70.9 s [69.6-74.2] | 78.1 s |
| circle | 71.1 s [69.5-73.7] | 82.1 s |
| v | 71.5 s [69.5-74.9] | 75.8 s |
| cross | 76.0 s [72.6-79.6] | 81.3 s |
| wedge | 78.3 s [74.3-81.9] | 79.5 s |
| diamond | 87.7 s [71.0-93.0] | 93.0 s |
| row | INFEASIBLE | INFEASIBLE (not started) |

The PLANNED column is the planned makespan (from EXECUTING to the last robot parked): sources
`results/formation/offline_spread_after.json` and [OFFLINE_SPREAD.md](OFFLINE_SPREAD.md). The Gazebo column
is the time from the request to the start of the 10 s window in which every robot stayed in tolerance, so it
includes the 6-14 s planning delay: sources
`results/formation/gazebo_runs.csv` and [GAZEBO_RUNS.md](GAZEBO_RUNS.md). The first five planned ranges
overlap, so their order is not a result. One Gazebo run per formation is one random draw and ranks nothing.

## Requirements and build

- Ubuntu 22.04, ROS 2 Humble, Gazebo Ignition Fortress 6.18 (`ign gazebo --versions`).
- The base workspace `~/ackermann_ws` built (vendor `ackermann_*` packages, `navigation2`, `sllidar_ros2`).
- This repository checked out; the LangRobot packages are built as an overlay:

```bash
source /opt/ros/humble/setup.bash
source ~/ackermann_ws/install/setup.bash
cd <overlay_ws>            # e.g. ~/ackermann_ws/assembly_dev/ws
colcon build --base-paths <this repo> --packages-select langrobot_msgs langrobot_formation langrobot_bringup --symlink-install
source install/setup.bash
```

`--symlink-install` is required: the session runner (`langrobot_bringup/scripts/validation/sim_run.sh`)
is found next to the installed config.

## How to run it

One command, `assemble`. Type the formation name in the terminal. `scripts/assemble.sh` is the same
command with ROS and the workspace sourced (`WS=` base workspace, `OVERLAY=` overlay `setup.bash`).

```bash
ros2 run langrobot_formation assemble --formation diamond                       # Gazebo + RViz, 7 robots, 0.8 m, layout 2
ros2 run langrobot_formation assemble --formation column --headless --seed 11   # no windows, reproducible noise seed
ros2 run langrobot_formation assemble --formation wedge --layout 4 --offline-only   # plan + spread, no Gazebo
ros2 run langrobot_formation assemble --formation v --robots 5 --spacing 1.0 --dry-run  # check arguments only
OVERLAY=~/ackermann_ws/assembly_dev/ws/install/setup.bash scripts/assemble.sh --formation cross
ros2 launch langrobot_bringup assemble.launch.py formation:=two_teams spacing:=0.9 gui:=true
```

Only one simulation can run at a time (lock `/tmp/langrobot_validation.lock`); a second `assemble`
exits with "another simulation is running". `--help` lists every option.

## Parameters

All limits are in one file, `langrobot_formation/langrobot_formation/assembly_params.py`
(`AssemblyRequest` validates them when it is created). The CLI, the launch file and the probe read them from there.

| Option | Meaning | Default | Allowed | Enforced by |
|---|---|---|---|---|
| `--formation` | formation name | (required) | column, row, two_teams, double_column, v, wedge, circle, diamond, cross | `AssemblyRequest` (exit 2, prints the list) |
| `--robots` | robots in the formation | 7 | 2..7; per formation: column/row 2..7, two_teams/double_column/v/wedge/circle 3..7, diamond 4..7, cross 5..7 | `AssemblyRequest` (exit 2 with the reason and the supported range) |
| `--spacing` | distance between neighbouring robots [m]; circle: neighbour distance on the ring | 0.8 | [0.70, 3.0] (the catalogue's range) | `AssemblyRequest` (exit 2); a shape the catalogue refuses or that does not fit in the warehouse is reported INFEASIBLE by the planner (exit 3) |
| `--layout` | scattered start layout | 2 | 1..5 | `AssemblyRequest` |
| `--seed` | positioning-noise seed | random, printed and logged | 0..2^31-1 | `AssemblyRequest`; passed to `sim_positioning` |
| `--gui` / `--headless` | Gazebo + RViz windows and screenshots | `--gui` | either | argparse |
| `--offline-only` | plan, print the schedule and the noisy-pose spread | off | | CLI |
| `--dry-run` | validate and print the resolved configuration | off | | CLI |
| `--draws` | noisy plans for `--offline-only` | 5 | 0..50 | CLI |

Fixed experiment constants (same file): hold 10 s (`HOLD_S`), position tolerance 0.15 m, yaw
tolerance 0.25 rad (drivable) / 0.6 rad (static). Planner input (`langrobot_bringup/config/swarm_warehouse.yaml`,
`assembly.planning`): `pose_samples` 10 readings per robot over `pose_window_s` 1 s, `candidates` 2 (the shorter feasible plan is used). `assembly.simultaneous.planning_margin` exists (default 0) but is not used: it made most formations infeasible (DESIGN.md).

## Outputs

`~/.ros/langrobot_assembly/<date>_<formation>_n<robots>_sp<spacing>_l<layout>/` (change with `--out`):
`request.json` (request, code commit / dirty files / sha256 before launch, offline plan),
`planned.json`, and `session/` (`manifest.json`, `result.json`, `launch.log`, `probe.log`,
`screens/{start_scattered,assembled,end}/{gazebo,rviz}.png`). Offline spread results:
`results/formation/offline_spread_<tag>.{json,csv}`.

## Limitations

- **Spacing.** The CLI accepts 0.70-3.0 m (owner decision 2026-12-19), the range the formation catalogue builds:
  0.70 m is its minimum centre distance, 3.0 m its largest spacing parameter. Outside it the CLI exits 2.
  Inside it the catalogue still refuses six combinations, reported INFEASIBLE with its reason (exit 3):
  column and two_teams with 6 or 7 robots at 3.0 m (rearmost slot beyond its 12 m extent limit), and circle
  with 3 or 4 robots at 0.70 m (ring radius below its 0.5 m minimum). CODE_REVIEW.md finding q.
- **Robot counts.** 2..7 in total; per formation see the parameter table. Only 7 robots have been run in Gazebo;
  fewer robots (generated robots.yaml / swarm config) is NOT VERIFIED.
- **Infeasible formations.** row on every layout (slot 6 at (0.00, -2.40) is 0.21 m from the pillar, 0.27 m
  required); wedge on layout 1 and circle on layouts 1 and 4 (no collision-free path for one robot). These are design
  limits; the clearances were not loosened. Per-pair reasons: OFFLINE_SPREAD.md.
- **Driving after assembly.** Only column and two_teams can drive as a formation (READY); the other formations are
  static (STATIC_HOLD, navigation refused).
- **Central planner.** Assignment, paths and schedule are computed centrally in the mission node, not decentralised.
- **Positioning.** Followers use simulated positioning (Gazebo ground truth + seeded Gaussian noise, low-pass
  filtered), not real localisation. The leader uses LiDAR + SLAM Toolbox.
- **Known map.** The planner uses the prior warehouse map (`prior_map.py`); a known map is required.
- **Tracking.** In the 2026-12-19 runs the largest cross-track error per run was 0.08-0.13 m and the final slot error
  at most 0.10 m (result.json `max_cross_track_m`, `slot_errors_gt_end`); the owner reports 0.10-0.37 m in earlier
  runs, against the 0.15 m tolerance.
- **Speed.** The simulation ran at 0.09-0.17 x real time in these runs (0.13-0.24 reported earlier); sessions take
  11-19 min of wall time.
- **Planning delay.** 6-14 s of simulated time pass between the request and EXECUTING (two plans in parallel); it is
  not part of the planned makespan.
- **Simulation only.** All results are simulated; nothing here is evidence of real-robot behaviour or safety.

## Further documents

[CODE_REVIEW.md](CODE_REVIEW.md) · [DESIGN.md](DESIGN.md) · [OFFLINE_SPREAD.md](OFFLINE_SPREAD.md) ·
[GAZEBO_RUNS.md](GAZEBO_RUNS.md) · [REPORT_DATA.md](REPORT_DATA.md)
