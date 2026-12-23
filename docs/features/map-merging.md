# Map merging: one map from seven

Every robot makes its own map while it drives. The **merger** lays all of them on one canvas and publishes the common map `/map` once a second.
The frontier search, the planners and the final result use this map.

## How it works

```mermaid
flowchart LR
  S1[robot 1 LiDAR] --> F1[teammates removed] --> M1[SLAM Toolbox] --> R1["/robot1/map"]
  S7[robot 7 LiDAR] --> F7[teammates removed] --> M7[SLAM Toolbox] --> R7["/robot7/map"]
  R1 --> G[map_merger]
  R7 --> G
  P[start poses] --> G
  G --> A["/map"]
  G --> B["/map_planning"]
```

1. **Own map.** SLAM Toolbox on each robot matches its LiDAR scans and corrects the wheel odometry. Its map begins where the robot started.
2. **Teammates are removed first.** `team_awareness` deletes the LiDAR points that hit another robot (`/robotK/scan` becomes `/robotK/scan_filtered`).
   Otherwise every passing robot would leave a wall in the map.
3. **Placing.** The start pose of every robot is known. The merger turns and shifts each map by that pose. It does **not** search for matching
   features between maps.
4. **Combining.** Where maps overlap: *occupied* beats *free*, *free* beats *unknown*. A wall seen by one robot stays.
5. **Growing.** The canvas has 5 cm cells and grows with the maps; no hall size is given.
6. **Planning copy.** `/map_planning` is the same map with small unknown gaps closed. Planners use it; scoring uses `/map`.

Code: `src/langrobot_mapscale/scripts/merger.py` (node) and `langrobot_mapscale/logic.py` (`resample_into`, `grow_canvas`, `gap_fill`; tested without ROS).

## Use

It is part of every exploration run:

```bash
./langrobot explore --robots 3 --watch
```

Look at it while it runs, in a second terminal:

```bash
source langrobot.bash && ROS_DOMAIN_ID=77 ros2 topic echo --once --no-arr /map
```

After the run: `collective_map.png` for people, `collective_map.pgm` and `.yaml` for Nav2's `map_server`, `robot_maps/` with each robot's own part.

## Use it with your own robots

The merger needs two things: `/robotK/map` from every robot and the start poses `[x1, y1, yaw1, x2, y2, yaw2, ...]` in metres and radians.

```bash
source langrobot.bash && ros2 run langrobot_mapscale merger.py --ros-args -p n_robots:=2 -p start_poses:="[0.0, 0.0, 0.0, -1.0, 0.0, 0.0]" -p out_dir:=/tmp/merger
```

(This single command was not tried on its own; in every run the launch file starts the node with the same parameters.)

Installation: [install.md](../install.md). Nothing extra is needed.

## Why known start poses?

Matching maps by their features is the usual alternative. It fails in halls with repeating racks and needs overlap between the maps first. Here
the robots start together in a known formation, so their poses are known exactly. The price: on physical robots the start poses must be measured
to a few centimetres and degrees.

## Limits and what happens then

| Situation | Effect |
|---|---|
| start pose wrong by 3 degrees | walls 20 m away are 1 m off; nothing corrects this |
| one robot's SLAM slips | its part of the map is shifted; there is no loop closure between robots. Seen in 2 of 3 `factory.sdf` runs (0.76 m), then the cause was fixed |
| number of start poses does not match the number of robots | the node refuses to start and says why |
| a robot falls silent | its last map stays in the common map |
| no map yet from a robot | the others are merged without it |

## Results (Gazebo, single runs, not yet checked in RViz by the owner)

Warehouse, 7 robots, run `n7_rel_r19`: 99.44 % of the reachable floor mapped, 0.961 agreement of the free area with the true map (1 = identical), largest
position error of a robot 0.25 m.
