# ADR 0004: Odometry of camera robots: wheels at the rear axle, gyro, and the walls for the heading

Status: accepted for `sensor:=rgbd` (2026-12-23). Offline replay and unit tests only; **not verified in Gazebo yet**.
Replaces the odometry part of ADR 0002 (robot_localization filter). The rest of ADR 0002 stays: no scan matching, no hall division for cameras.

## Context
The camera sees 87 degrees and 6 m. SLAM Toolbox's scan matcher made its pose worse (ADR 0002), so nothing corrected the odometry. In the runs n4_rgbd_c8
and c9 the robots ended up to 1.2 m and 10 degrees wrong. The recordings of these runs show three causes:

| Cause | Effect |
|---|---|
| the filter smooths the wheel speed: position 0.3 s late, heading not | up to about 0.2 m more, grows with every curve |
| the filter takes `base_footprint` for the point that moves straight ahead; that is the rear axle, 0.13 m behind it (measured in the recordings: 0.128 m) | up to 0.26 m, depends on the heading |
| the gyro's heading drifts | 1 to 10 degrees; the largest part of the rest |

## Decision
1. `deadreckon.py`: the way of the rear axle is added up along the gyro's heading, each at the time of its measurement. No filter, no delay.
2. `wallheading.py`: walls, racks and machines stand at right angles. One straight wall in view corrects the heading (Kalman filter over heading error
   and wall direction). The wall direction is learned at the start, not given.
3. The robots share it on `/team/wall_direction` with its uncertainty; a robot takes over a clearly better value. Without that, a robot that saw its
   first wall late learned its own drift as truth.
4. `odometry:=ekf` brings back the old filter, `wall_heading:=false` switches the walls off. Physical LiDAR robots get part 1, their scan matcher
   does the rest. LiDAR robots in the simulator are unchanged.

## Offline replay (PLANNED, not Gazebo): 8 robots of n4_rgbd_c8 and c9, true ways and recorded heading errors, wheels taken as exact

| | position error, average | largest | heading error, average |
|---|---|---|---|
| recorded (filter) | 0.37 m | 1.15 m | 2.1 deg |
| wheels at the rear axle + gyro | 0.33 m | 1.05 m | 2.1 deg |
| and walls | 0.09 m | 0.45 m | 0.5 deg |
| and shared direction | 0.11 m | 0.52 m | 0.4 deg |

`python3 eval/heading_replay.py <run folders>`. Sharing helps the worst robots and costs the best ones a little.

## Rejected
- Matching the last 2 m of scans against walls seen earlier (point to line, Kalman weighting): better for one robot of c9, worse for three.
- A camera on every side, or a LiDAR: the owner's hardware choice, not decided.

## Limits
- Halls with walls that are not at right angles, or round ones: then only the gyro counts (`wall_heading:=false`).
- The way along the hall is still not corrected; wheel slip and a wrong wheel radius stay in the position.
- The filter's numbers are PROVISIONAL and set on these eight tracks; the replay is therefore no independent test. The Gazebo runs are.
