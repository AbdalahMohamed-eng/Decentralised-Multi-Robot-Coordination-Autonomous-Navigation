# Branch `feature/depth-camera`

One to seven robots map a hall with a depth camera instead of the LiDAR. The ultrasonic safety sensors stay on. The branch holds everything `main` has, plus the newest
state of the camera feature.

## What is different with a camera

A LiDAR sees 360 degrees and 12 m. The camera sees 87 degrees ahead and 6 m. Three things follow from that:

| Problem | Solution | File in `src/langrobot_mapscale` |
|---|---|---|
| comparing scans does not give a reliable position | wheels and gyro; the direction of long walls corrects the heading, and the distance to walls seen before corrects the place; the robots share both | `langrobot_mapscale/deadreckon.py`, `wallheading.py`, `wallplace.py` |
| the robot must arrive looking the right way | the path planner aims for the heading, and a finish line ends the goal | `langrobot_mapscale/arrival.py`, `curves.py` |
| what stands beside or behind the robot is never seen again, so old marks stayed in the way | the planner uses the common map only; teammates are drawn anew 5 times a second | `launch/mapscale.launch.py`, `scripts/team_awareness.py` |

The team does not cut the hall into areas with cameras: a robot could not measure the hall from its start. All robots share one list of open edges instead.

## Main nodes

| Node | Task | Topics |
|---|---|---|
| `depth_scan` (each robot) | turns the depth picture into a flat scan | out: `/robotK/scan` |
| `wheel_gyro_odometry` (each robot) | position from wheels, gyro and walls | out: `/robotK/odom_filtered`, `/team/wall_direction`, `/team/walls` |
| `team_awareness` (each robot) | removes teammates from the scan, draws where they are now | out: `/robotK/scan_filtered`, `/robotK/team_grid` |

Every other node is the same as with LiDAR, see [sector-division](sector-division.md). The camera's numbers are in `config/sensors.yaml`; they are those of a typical indoor
camera, not of a chosen model.

## Build and run

```bash
./install.sh
```

Two camera robots in the warehouse, with Gazebo and RViz open:

```bash
./langrobot explore --robots 2 --sensor rgbd --time 1500 --watch
```

Seven, starting in a wedge, without windows:

```bash
./langrobot explore --robots 7 --sensor rgbd --formation wedge --distance 1.0 --time 1000
```

The same without Gazebo:

```bash
./langrobot preview --robots 7 --sensor rgbd --formation wedge --distance 1.0
```

Seven cameras need a computer with eight cores. The simulation then runs at about one seventh of real time, so this run can take up to two hours.

## Results

GAZEBO-EXECUTED on 2026-12-23, warehouse, one run each, 9 of 9 checks each. Not yet checked in RViz by the owner.

| Robots | Time | Mapped | Collisions | Largest position error |
|---|---|---|---|---|
| 1 | 1405 s | 98.64 % | 0 | 0.36 m |
| 2 | 831 s | 99.40 % | 0 | 0.39 m |
| 7, wedge | 449 s | 99.21 % | 0 | 0.24 m |

This is not a controlled comparison: the start formations differ, and the run with one robot used an older version of the heading correction. Before them, four
runs with one robot and three with seven were stopped or did not count. They and their causes are in [TEST_RESULTS.md](../TEST_RESULTS.md), sections 5be to 5bk.

## Limits

- Seven camera robots have been run in the factory only with the photos of [`feature/2d-to-3d`](https://github.com/AbdalahMohamed-eng/Decentralised-Multi-Robot-Coordination-Autonomous-Navigation/tree/feature/2d-to-3d), and no camera robot in the plant.
- The last few percent are slow, because a camera sees the gaps between racks only from the front.
- The heading correction needs walls at right angles.
- The place is corrected only at walls that somebody has seen before. On physical robots, wheel slip will add to the error.
- The correction of the place, and the wall direction measured by the whole team, are newer than the results above. They ran in Gazebo with the photos of `feature/2d-to-3d`
  (`n7_fast2`, `n7_fast3`: places wrong by 0.08 and 0.04 m on average, the map turned by 0.2 and 0.06 degrees), not in this branch alone.

Decisions behind this: [ADR 0002](../adr/0002-camera-robots-odometry-and-no-hall-division.md), [ADR 0004](../adr/0004-odometry-of-camera-robots.md),
[ADR 0011](../adr/0011-the-team-measures-the-wall-direction-together.md).
