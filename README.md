# LangRobot: multi-robot Ackermann swarm (ROS 2 Humble, Gazebo)

Final-year graduation project, Coventry University (Egypt branch). A swarm of seven Ackermann-steering
robots that assemble and hold formations, navigate as a column behind a LiDAR leader, and stay safe when
sensors, links or robots fail. The long-term goal is decentralised cooperative exploration with a
Vision-Language-Action layer on top of conventional robotics.

> **Evidence level.** Every result in this repository comes from **Gazebo simulation** (Gazebo Sim
> Fortress 6.18) or from offline Python models. Nothing has run on physical robots. Each number in the docs
> carries one of the labels in [docs/EVALUATION.md](docs/EVALUATION.md#evidence-labels): `PLANNED (offline)`,
> `GAZEBO-EXECUTED`, `UNVERIFIED IN GAZEBO` or `NOT RUN`.

## What is implemented

| Capability | State | Where |
|---|---|---|
| 7-robot spawn, namespaces, per-robot TF prefix, serial bring-up | Gazebo-executed | `langrobot_bringup/launch/formation_sim.launch.py` |
| Leader (LiDAR, SLAM Toolbox, Nav2) + 6 followers column, path-following by the leader's executed trail | Gazebo-executed (acceptance run, 385 s, 0 collisions) | `langrobot_formation/follower_controller.py` |
| Formation assembly from scattered starts, 9 shapes, 5 start layouts | Gazebo-executed, 8 shapes assembled at one seed | `langrobot_formation/cli/assemble.py` |
| Central assembly planner: Hungarian slot assignment, Hybrid A\* per robot, space-time schedule, footprint verification | offline-evaluated (37 formation/layout pairs, 10 noise draws) | `multi_robot_assembly.py`, `formation_feasibility.py` |
| Safety layer: per-robot ultrasonic supervisor, software E-stop gate, fleet health, formation-integrity state machine | Gazebo-executed (E-stop and fault trials passed) | `ultrasonic_safety.py`, `fleet_monitor.py` |
| Leadership lease and election logic | unit-tested; handover **unsupported** (only robot 1 has LiDAR/SLAM/Nav2) | `leader_election.py` |
| Real-robot hardware path | single robot only, not namespaced for seven | `ackermann_hardware/` (third-party) |
| Decentralised exploration, shared/merged mapping, task allocation, VLA | **not in this branch** | see [Roadmap](#roadmap) |

Honest scope note: the mission and navigation layer is **centralised**. Distribution exists only in local
protection (each robot's supervisor stops it on its own). See
[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md#4-what-is-and-is-not-decentralised).

## System at a glance

```
 Ground station / one PC (simulation)
 ┌─────────────────────────────────────────────────────────────────────────┐
 │ swarm_mission  (assembly planner, schedule, formation commands)         │
 │ fleet_monitor  (health, safety authority, heartbeat, leadership lease)  │
 └───────────────┬──────────────────────────────────────┬──────────────────┘
                 │ /langrobot/* topics                  │
 ┌───────────────▼─────────────┐        ┌───────────────▼───────────────────┐
 │ /leader                      │        │ /follower_1 … /follower_6          │
 │  2-D LiDAR → SLAM Toolbox    │        │  follower_controller (trail follow)│
 │  Nav2 (SmacHybrid + MPPI)    │        │  ultrasonic_safety (supervisor)    │
 │  leader_state_publisher 20Hz │        │  ackermann_steering_controller     │
 │  ultrasonic_safety           │        │                                    │
 └───────────────┬─────────────┘        └───────────────┬───────────────────┘
                 └────────── Gazebo + gz_ros2_control ──┘
```

Command path on every robot: `Nav2 / follower_controller / swarm_mission → /<ns>/cmd_vel_nominal →
ultrasonic_safety → /<ns>/cmd_vel_stamped → ackermann_steering_controller`. The supervisor is the only
intended publisher of the drive reference. Full interface tables: [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).

## Repository map

| Path | Purpose | Authorship |
|---|---|---|
| `langrobot_msgs/` | `LeaderState`, `LeaderTrajectory`, `FollowerState`, `SafetyStatus`, `FormationPlan/Assignment/Status`, two services | LangRobot |
| `langrobot_formation/` | Control, planning, safety, fleet logic and experiment tooling (ROS-free cores plus ROS nodes); `test/` holds 21 test modules | LangRobot |
| `langrobot_bringup/` | Launch files, per-robot config (`robots.yaml`, `swarm*.yaml`), Nav2 params and BT, worlds, validation and demo scripts | LangRobot |
| `ackermann_description/`, `ackermann_bringup/`, `ackermann_simulation/`, `ackermann_hardware/`, `ackermann_msgs/`, `ackermann_agent/` | Single-robot base (B0): model, controller config, hardware interface, LLM agent | Third party: `sseifsalama/ackermann_robot`, Apache-2.0 |
| `docs/` | Architecture, design, test evidence, research notes ([index](docs/README.md)) | LangRobot |
| `results/formation/` | Offline spread JSON/CSV, Gazebo run table, screenshot hashes | LangRobot |
| `scripts/` | `assemble.sh`, `formation_gazebo_runs.sh` | LangRobot |

## Requirements

- Ubuntu 22.04, ROS 2 Humble, Gazebo Sim Fortress 6.18 (`ign gazebo --versions`).
- Base workspace with the vendor packages, Nav2 (Humble branch, built from source) and `sllidar_ros2`
  (see [docs/upstream/ackermann_robot_README.md](docs/upstream/ackermann_robot_README.md)).
- Python 3.10. Pure-Python cores run without ROS.

## Quick start

Build the LangRobot packages as an overlay (`--symlink-install` is required, because the session runner is
located next to the installed config):

```bash
source /opt/ros/humble/setup.bash
source ~/ackermann_ws/install/setup.bash
colcon build --base-paths <this repo> \
  --packages-select langrobot_msgs langrobot_formation langrobot_bringup --symlink-install
source install/setup.bash
```

Leader plus six followers as a column (Gazebo GUI and RViz):

```bash
ros2 launch langrobot_bringup formation_sim.launch.py          # column, 0.8 m spacing
```

Assemble a formation from a scattered start:

```bash
ros2 run langrobot_formation assemble --formation diamond                          # GUI, 7 robots, layout 2
ros2 run langrobot_formation assemble --formation column --headless --seed 11      # reproducible noise
ros2 run langrobot_formation assemble --formation wedge --layout 4 --offline-only  # plan only, no Gazebo
```

Only one simulation can run at a time (lock `/tmp/langrobot_validation.lock`). Parameters, outputs and
limits: [docs/formation/README.md](docs/formation/README.md); CLI reference:
[docs/formations/CLI_REFERENCE.md](docs/formations/CLI_REFERENCE.md).

Offline unit tests need no ROS:

```bash
cd langrobot_formation && PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -p no:launch_testing test
```

## Key results (simulation only)

| Result | Value | Label | Source |
|---|---|---|---|
| Column acceptance run, straight/turns/obstacle/comm-loss/stop-resume, 50.7 m driven | 0 footprint overlaps, 0 static contacts, max cross-track 0.114 m, min robot-robot distance 0.593 m | GAZEBO-EXECUTED (2026-11-25) | [docs/TEST_RESULTS.md](docs/TEST_RESULTS.md) §1 |
| Assembly of 8 shapes, layout 2, seed 2 | all assembled, 0 collisions, 75.8 to 93.0 s from request | GAZEBO-EXECUTED, one run per shape, checked by the owner 2026-12-19 | [docs/formation/GAZEBO_RUNS.md](docs/formation/GAZEBO_RUNS.md) |
| Planned makespan, layout 2 (10 noise draws) | two_teams, double_column, column, circle, v: 70.4 to 71.5 s, ranges overlap, so no winner | PLANNED (offline) | [docs/formation/OFFLINE_SPREAD.md](docs/formation/OFFLINE_SPREAD.md) |
| Tier 2 campaign (lean plan, 22 trials) | 12 PASS, 3 FAIL (planner refusals before motion), 7 BLOCKED, 0 serious safety failures | GAZEBO-EXECUTED (2026-12-04) | [docs/validation/TIER2_GAZEBO_RESULTS.md](docs/validation/TIER2_GAZEBO_RESULTS.md) |

## Known limitations (read before citing any result)

- Simulation only. No physical robot, no real localisation: followers use simulated positioning (Gazebo
  ground truth plus seeded Gaussian noise).
- Centralised mission and planner. Followers have no LiDAR or SLAM, and no leader handover.
- `row` is infeasible on every layout, `wedge` on layout 1, `circle` on layouts 1 and 4 (clearance to the
  prior map).
- Only `column` and `two_teams` can drive as a formation; the other shapes are static after assembly.
- Transitions out of an assembled column are fragile (open items A-02, A-03, C-04, A-04).
- Single-seed Gazebo evidence. The simulation runs at about 0.09 to 0.17 times real time, so a session takes
  11 to 19 min of wall time.
- A known start-up race (B-27) can invalidate a run; it is re-run and logged.

Full list with IDs: [docs/formations/KNOWN_LIMITATIONS.md](docs/formations/KNOWN_LIMITATIONS.md).

## Roadmap

The staged plan is: single robot, sensors and navigation, multi-robot simulation, inter-robot communication,
shared mapping, decentralised task allocation and exploration, VLM/VLA integration, fault tolerance, and
experimental evaluation. Stages 1 to 4 and the safety layer exist in this branch. Mapping experiments
(1, 2 and 7 robots) and semantic-mapping work live on separate branches (`claude/mapping-*`,
`feat/semantic-*`); see [docs/README.md](docs/README.md#branches).

## Attribution and licence

The single-robot base (`ackermann_*` packages) is by `sseifsalama` and is used unmodified under the
Apache-2.0 licence. Nav2 and `sllidar_ros2` are upstream dependencies. This repository is licensed under
Apache-2.0 (see [LICENSE](LICENSE)).
