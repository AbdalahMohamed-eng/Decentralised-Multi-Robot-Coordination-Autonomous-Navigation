# System design

What the software consists of, how the parts talk, and what happens when something fails. Single topics and settings: [reference/nodes.md](reference/nodes.md).

## 1. Task and limits

Seven Ackermann robots (0.34 x 0.20 m, turning radius 0.6 m, at most 0.5 m/s) map an unknown hall together, without touching anything, and
end by themselves. They also drive in formation.

| Must | How it is met |
|---|---|
| no prior map while exploring | a unit test forbids the running nodes to open world files |
| no contact | four independent layers, section 5 |
| end by itself | the mission ends when no frontier is left, or at the time limit |
| survive one lost robot | its area goes to another robot |
| run seven robots on one computer | about 95 processes; the simulation is slowed to 0.2 x real time |
| simulated and physical robots run the same nodes | one launch file, `mode:=sim`, `robot` or `station` |

Known start poses are required. Assumed: flat floor, nothing else moves, one hall.

## 2. Overview

```mermaid
flowchart TB
  subgraph terminal["Terminal"]
    CLI["./langrobot<br/>checks, places, starts"]
  end
  subgraph station["Station: one per team"]
    CO[team_coordinator]
    DL[division_leader]
    AL[frontier_allocator]
    RR[route_reservation]
    MM[map_merger]
  end
  subgraph robot["Each robot, namespace /robotK"]
    SL[SLAM Toolbox]
    TA[team_awareness]
    FE[free_extent]
    EX[mapping_explorer]
    NV[Nav2: Smac planner,<br/>Regulated Pure Pursuit]
    SG[separation_guard]
    US[ultrasonic_safety]
    CT[ackermann controller]
  end
  CLI --> CO
  CO -->|start, stop| EX
  FE --> DL -->|/team/division| AL
  AL -->|/team/assign| EX
  EX -->|/team/result| AL
  EX <-->|route| RR
  SL -->|/robotK/map| MM -->|/map| AL
  MM -->|/map_planning| TA
  TA -->|/robotK/map_nav| NV
  TA -->|scan without teammates| SL
  TA -->|/team/pose| AL
  EX --> NV --> SG --> US --> CT
```

Two systems share the robot model, the formation library and the ultrasonic safety node, but run separately:

| | Exploration (`langrobot_mapscale`) | Leader and followers (`langrobot_formation`, `_bringup`) |
|---|---|---|
| Robots | all equal, all with LiDAR | one with LiDAR, six without |
| Position | each robot's own SLAM | leader: SLAM; followers: external positioning |
| Navigation | Nav2 on every robot | Nav2 on the leader only |
| Names | `/robot1` to `/robot7` | `/leader`, `/follower_1` to `/follower_6` |

## 3. Packages

| Package | Responsibility | Depends on |
|---|---|---|
| `langrobot_cli` | the terminal command | formation, mapscale (scripts) |
| `langrobot_depth3d` | pictures of a run become a 3D hall, offline | mapscale (camera geometry) |
| `langrobot_mapscale` | exploration, merging, worlds, offline simulator, scoring | formation (safety, catalogue) |
| `langrobot_formation` | formations, followers, assembly planner, safety | msgs |
| `langrobot_bringup` | launch files and settings of the leader-follower simulation | formation |
| `langrobot_msgs` | messages and services | |
| `ackermann_*` | robot model, controllers, motor driver, voice agent | upstream project |

Inside a package the logic is kept away from ROS: `langrobot_mapscale/*.py` holds pure functions with unit tests, `scripts/*.py` holds nodes that only connect
them to topics. This is why the whole mission can be played offline in a minute.

| Pure module | What it decides |
|---|---|
| `sector_division.py`, `direction.py`, `measure.py` | where the hall is cut, who gets what |
| `alloc.py` | frontiers, their value, claims, when to stop |
| `logic.py` | merging, filtering, coverage |
| `interrobot.py` | reservation and separation |
| `health.py` | which robots can work |
| `assembly_planner.py`, `formation_catalog.py` | shapes, places, paths, schedule |
| `ultrasonic_logic.py` | allowed speed from distances |

## 4. Data flow of one goal

1. LiDAR scan, 10 Hz. `team_awareness` removes teammates.
2. SLAM Toolbox updates `/robotK/map`; the merger publishes `/map`, 1 Hz.
3. The allocator extracts frontiers, drops those that are taken or unreachable, ranks the rest (way, new floor) and sends **one** goal with a number.
4. The explorer asks Nav2 for a path and refuses it if it crosses unknown floor or is too narrow.
5. It asks for the route. The reservation compares place and time with all other routes and grants or denies.
6. Regulated Pure Pursuit follows the path. Its command passes the guard and the ultrasonic node before it reaches the wheels.
7. The explorer reports `SUCCEEDED`, `ABORTED`, `REJECTED`, `BLOCKED` or `CANCELED` with the same number. An old number is ignored.

Coordinate frames: one frame `map`, per robot `robotK/map` (its SLAM), `robotK/odom`, `robotK/base_footprint`. `map` to `robotK/map` is the known start pose
and never changes.

## 5. Safety chain

```mermaid
flowchart LR
  P["1 planning<br/>teammates are obstacles<br/>in the planner's map"] --> R["2 route reservation<br/>0.9 m, 8 s apart"] --> G["3 separation guard<br/>stops at 0.65 m<br/>between centres"] --> U["4 ultrasonic safety<br/>stopping distance,<br/>8 sensors"] --> C["controller<br/>no command for 0.5 s: stop"]
```

Each layer works without the ones before it. Layers 3, 4 and the controller can only slow or stop a robot, never steer it. No single failure in layers 1 and 2 makes the robot
drive into something that layer 4 sees.

- Missing input means stop: sensor older than 0.3 s, LiDAR older than 0.5 s, own position unknown for 2 s, station silent for 10 s.
- Reversing needs all five rear sensors.
- This is ordinary software. **There is no certified safety function and no hardware emergency stop.**

## 6. Failures and edge cases

| Case | What happens | Tested |
|---|---|---|
| robot dies | goal and route released after 8 s, area taken over, body stays an obstacle | Gazebo |
| robot stuck, 5 goals fail in a row | rests 120 s, then tries again | offline |
| robot without its own map (its SLAM takes in no scan) | SLAM started again before the start; not ready, no goals | the case itself in Gazebo (`n7_ware_v2`), the answer with the real SLAM program without Gazebo |
| planner of a robot refuses everything | after 8 goals it rests, others take its work; its refusals do not count against the places | offline |
| robot comes back | told to drop its old goal, gets work | offline |
| leader or its division program fails before dividing | after 8 s (robot silent) or 30 s (only the program silent) a makeshift division becomes final; camera robots share the whole hall | offline |
| station dies | every robot stops, mission over | unit test |
| robot not ready at the start | the others start without it after `start_timeout_s` (60 s) | not tested |
| hall end not visible | that side stays open; one correction later | Gazebo |
| too narrow for a cut | the direction is not used, the reason is in `/team/division` | unit test |
| unreachable frontier | two looks, then given up and listed | Gazebo |
| two robots face each other in an aisle | the higher number makes way | Gazebo |
| planner finds no way around a parked robot | that robot moves | Gazebo |
| late position transforms (computer too slow) | the run is marked invalid | Gazebo |
| the description of the first robot gets lost (Gazebo then waits for ever: 4 of about 70 starts) | seen in the log at once, given up; robot1 is put in 15 s after the start instead of 5 | the case in Gazebo (`n7_fact_dc`), the answer on recorded logs |
| a program inherits the message box of a program that has ended and stays deaf, without an error | every program has a number of its own (`dds_numbers.py`); a lost box or no job in the first 60 s ends the run | shown and corrected in `eval/message_start_test.py`; the case in Gazebo (`n7_fact_dc2`) |
| simulator does not start | given up after 900 s wall, or 90 s after the simulated clock stops arriving; repeated at most twice | the repetition in Gazebo (2026-12-24), the 90 s not yet |
| wrong input in the terminal | one sentence, exit code 2, nothing started | unit test |
| formation does not fit | refused before the start | unit test |
| installed code differs from the source | the run refuses to start | Gazebo |

"Gazebo" means it happened in at least one Gazebo run. "Offline" means the real nodes on the simple simulator.

## 7. Error handling rules

- Input is checked where it enters (terminal, launch file, message) and nowhere twice.
- A node that cannot do its job says so in the log, with what it does instead, and keeps publishing its state.
- Every answer carries the number of its question, so late messages do no harm.
- Every waiting has a time limit.
- Stopping is always the fallback.

## 8. Technology

| Part | Choice | Why |
|---|---|---|
| middleware | ROS 2 Humble, FastRTPS | CycloneDDS ran out of participant numbers with 7 robots |
| simulator | Gazebo Fortress 6 | the version that belongs to Humble |
| position and map | SLAM Toolbox, one per robot | robust with 2-D LiDAR; loop closures accepted only when certain (0.3 m²) |
| path planning | Nav2 Smac Hybrid A*, Dubins curves | respects the turning radius, forward driving |
| path following | Regulated Pure Pursuit (explorers), MPPI (leader of the column) | light enough for seven robots |
| work sharing | frontiers with claims; Hungarian method for places | simple, checkable |
| `wheel_gyro_odometry` | langrobot_mapscale | camera robots: wheels, gyro and the direction of long walls, shared by the team |
| motors | ros2_control, ackermann_steering_controller | the same in simulation and on the robot |

## 9. Swarm: central or decentralised?

| Decentralised (each robot) | Central (one computer) |
|---|---|
| position, own map, path, driving | common map |
| separation guard, ultrasonic safety | goals, division, route reservation |
| stops by itself without the station | start and end |

So this is a **coordinated team**, not a fully decentralised swarm. The central part is a single point of failure. A standby station, or an auction between the robots, would be
the next step.

## 10. Weak points

1. The station (section 9).
2. Start poses must be known to a few centimetres.
3. No loop closure between robots: an error in one map stays.
4. Seven robots at 0.2 x real time: long experiments are slow, few runs per setting.
5. `ackermann_agent` (voice agent, upstream) has fixed paths to `~/ackermann_ws`.
6. The physical robot has no ultrasonic sensors, no emergency stop and an unchecked motor watchdog.

## 11. Decisions

[0001](adr/0001-sensor-profiles-and-two-phase-exploration.md) sensors and phases · [0002](adr/0002-camera-robots-odometry-and-no-hall-division.md) camera robots ·
[0003](adr/0003-leader-chooses-the-direction-of-the-division.md) direction of the division ·
[0004](adr/0004-odometry-of-camera-robots.md) odometry of camera robots ·
[0005](adr/0005-picture-cameras-and-picture-round.md) pictures · [0006](adr/0006-one-front-camera-on-a-mast.md) one camera on a mast ·
[0007](adr/0007-reverse-gear-for-camera-robots.md) reverse gear · [0008](adr/0008-depth-from-single-pictures-then-joining.md) 3D from pictures ·
[0009](adr/0009-fewer-pictures-and-no-areas-for-the-picture-round.md) fewer pictures ·
[0010](adr/0010-positions-from-walls-and-shorter-missions.md) positions from walls · [0011](adr/0011-the-team-measures-the-wall-direction-together.md) common wall direction ·
[0012](adr/0012-one-pass-photos.md) photos in one pass · [0013](adr/0013-one-plan-for-the-team-and-short-stops.md) one plan for the team
