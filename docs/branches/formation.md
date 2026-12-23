# Branch `feature/formation`

One leader with a LiDAR and six followers without, and seven scattered robots that drive into a formation. This is the first feature; the later ones build on it.

## What is in it

| Package | Content |
|---|---|
| `src/ackermann_*` | the robot: model, controllers, motor driver (from sseifsalama's project) |
| `src/langrobot_msgs` | 7 messages and 2 services of the team, for example `LeaderTrajectory`, `FollowerState`, `SetFormation` |
| `src/langrobot_formation` | formations, planner, follower control, safety, 238 test functions |
| `src/langrobot_bringup` | start files, settings, worlds and scripts |

## Two features

**Leader and followers.** The leader publishes the path it really drove, with the distance at every point. Follower *k* drives *k* x 0.8 m behind it along
this path, so it does not cut corners. It slows down below 0.65 m to the robot in front and stops below 0.5 m.

**Assembly.** The Hungarian method decides who takes which place, Hybrid A* plans one path per robot, and the start times are shifted until no two robots meet.

## Main nodes

| Node | Task | Main topics |
|---|---|---|
| `leader_state_publisher` | tells the others where the leader is and where it drove | out: `/langrobot/leader_state`, `/langrobot/leader_trajectory` |
| `follower_controller` (one per follower) | keeps the distance along the path | in: the two above; out: `/langrobot/follower_states` |
| `formation_manager` | checks and announces a formation | service `SetFormation` |
| `ultrasonic_safety` (one per robot) | last word before the wheels: slows down or stops | in: ultrasonic sensors |
| `fleet_monitor` | emergency stop, watches every robot | out: safety state, 10 times a second |

## Build and run

Needs Ubuntu 22.04, ROS 2 Humble, Gazebo Fortress and Nav2. This branch has no installer; `./install.sh` on `main` installs everything.

```bash
colcon build --base-paths src
```

Leader and followers. Then give goals in RViz with **2D Goal Pose**:

```bash
bash src/langrobot_bringup/scripts/demo.sh warehouse
```

Load the workspace before the next commands:

```bash
source src/langrobot_bringup/scripts/env.sh && langrobot_source
```

Seven scattered robots drive into a wedge:

```bash
ros2 run langrobot_formation assemble --formation wedge --robots 7 --spacing 0.8
```

Only plan it, without Gazebo:

```bash
ros2 run langrobot_formation assemble --formation wedge --offline-only
```

The guides in `docs/features/` use the `./langrobot` command. It comes with `feature/terminal` and is on `main`, not on this branch.

## Results

GAZEBO-EXECUTED on 2026-12-19, seven robots, 0.8 m apart, one run per shape, checked by the owner:

| Shape | Time |
|---|---|
| v | 76 s |
| double_column | 77 s |
| column, two_teams | 78 s |
| wedge | 80 s |
| cross | 81 s |
| circle | 82 s |
| diamond | 93 s |
| row | refused |

The row was refused because one place would be 0.21 m from a pillar and 0.27 m are required. One run per shape does not show which one is fastest.

## Limits

- The followers get their position from the simulator, with 2 cm of noise. Physical robots need something in its place, for example UWB radio.
- If the leader fails, the column stops. Choosing a new leader is only a tested prototype (`leader_election.py`).
- Only teams of seven have assembled in Gazebo.

More: [formations](../features/formations.md), [leader and followers](../features/leader-followers.md),
[architecture](../LEADER_FOLLOWER_ARCHITECTURE.md).
