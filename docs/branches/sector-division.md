# Branch `feature/sector-division`

Seven robots drive into an unknown hall, cut it into areas, map them at the same time and stop by themselves when nothing is left. Builds on `feature/formation`.

## What is new

Everything is in the package `src/langrobot_mapscale`:

| Folder | Content |
|---|---|
| `langrobot_mapscale/` | the decisions as plain Python without ROS: cutting, choosing goals, merging, failures |
| `scripts/` | the ROS nodes around them |
| `launch/mapscale.launch.py` | starts a team; every setting has a description |
| `worlds/` | warehouse (`depot.sdf`), factory (`factory_real.sdf`), plant (`factory_plant.sdf`) |
| `eval/` | runs, records, scores and draws a mission |
| `test/` | unit tests |

## How a mission runs

1. The leader drives ahead, robots 6 and 7 reverse, so nobody is boxed in.
2. Every robot reports how far the floor is free. The leader cuts the hall into four bands with two halves each: eight areas for seven robots.
3. The allocator gives each robot goals at the edge of the unknown, inside the robot's own area.
4. The robot plans a path, reserves it and drives. A robot that is finished helps where most is left, at most two helpers per area.
5. The merger lays all maps on one canvas, using the known start places. When nothing is left, the coordinator ends the mission.

## Main nodes

| Node | Task | Main topics |
|---|---|---|
| `division_leader` | measures and cuts the hall | in: `/team/free_extent`; out: `/team/division` |
| `frontier_allocator` | gives goals, notices failed robots | out: `/team/assign`; in: `/team/result` |
| `mapping_explorer` (each robot) | carries out one goal | in: `/team/assign`; out: `/team/result` |
| `route_reservation` | keeps two routes 0.9 m apart within 8 s | |
| `separation_guard` (each robot) | brakes for a teammate, stops at 0.65 m | speed commands |
| `team_awareness` (each robot) | removes teammates from the scan | in: `/robotK/scan`; out: `/robotK/scan_filtered` |
| `map_merger` | one map from seven, once a second | in: `/robotK/map`; out: `/map`, `/map_planning` |
| `team_coordinator` | common start and end | |

## Build and run

Needs Ubuntu 22.04, ROS 2 Humble, Gazebo Fortress, Nav2 and SLAM Toolbox. This branch has no installer; `./install.sh` on `main` installs everything.

```bash
colcon build --base-paths src
```

A mission in the warehouse with Gazebo and RViz open:

```bash
WATCH=1 RECORD=0 TESTS=0 bash src/langrobot_mapscale/eval/division_go.sh my_run 300
```

From a double column in the factory, without windows:

```bash
WORLD=factory_real LAYOUT='formation:double_column:0.8@4,5,0' TESTS=0 bash src/langrobot_mapscale/eval/division_go.sh my_factory_run 900
```

The same nodes without Gazebo, 1 to 5 minutes:

```bash
python3 src/langrobot_mapscale/eval/fastsim.py --world depot --layout assembled_column_08 -n 7 --png map.png
```

Each run gets its own folder under `runs/` and is never overwritten.

## Results

GAZEBO-EXECUTED, seven robots with LiDAR. Single runs while the software changed, so the times are not statistics. Not yet checked in RViz by the owner.

| Run | Hall | Time | Mapped | Checks |
|---|---|---|---|---|
| `n7_rel_r19` | warehouse | 194 s | 99.44 % | 9 of 9 |
| `n7_real_all1` | factory | 660 s | 99.99 % | 9 of 9 after a rule change |
| `n7_fail_f2`, robot 4 switched off | warehouse | 241 s | 99.11 % | 9 of 9 without that robot |

One earlier run (`n7_rel_r11`) had a collision. Its cause was corrected and no later LiDAR run had one. Every run is in
[TEST_RESULTS.md](../TEST_RESULTS.md).

## Limits

- Goals and the common map come from one computer. If it fails, every robot stops.
- The start places must be known exactly: 3 degrees wrong put a wall 20 m away 1 m off.
- The plant (60 x 40 m) has not been run in Gazebo.

More: [sector division](../features/sector-division.md), [map merging](../features/map-merging.md), [worlds](../worlds.md).
