# ADR 0011: Every robot measures the direction of the walls itself, the team uses the mean

Status: accepted (2026-12-24). Replaces point 3 of the decision of [ADR 0004](0004-odometry-of-camera-robots.md) ("a robot takes over a clearly better value"). Numbers are offline unless they
say Gazebo.

## Context
In the Gazebo run `n7_fast1` the merged map was good in itself but turned as a whole by 1.1 degrees. At 15 m that is 0.3 m, so the coverage check failed (95.63 %, without the turn 99.61 %).
robot1 saw a wall first, 24 s after the start. Its gyro had drifted by 1 to 2 degrees by then, and that went into its measurement. The six others had no value yet and took it over.
In the runs before, the same mechanism gave -0.8 to 0.6 degrees; it was a matter of luck.

## Options
1. Trust only a robot that has driven little. It needs luck too: somebody must see a wall early.
2. Make the simulated gyro better. That hides the problem; a real one drifts as well.
3. **Every robot measures for itself before it listens; all use the same weighted mean.** The errors of seven gyros are independent, so they mostly cancel out.

## Decision
Option 3, in `wallheading.py`. A robot tells the others only what it has measured itself (`/team/wall_direction`), once, with its uncertainty: the drift until then and the walls it saw. One that is
far off the others is left out. A robot that has seen no wall after about 15 m uses the value of the others. After that the direction stays, and walls correct only the robot's heading.

How much a wall counts now depends on its length, its distance and how straight it is. Measured in 19 600 recorded pieces of wall: 1 m of rack end seen from 5 m is 1 to 2 degrees wrong, a wall of 4 m
0.2 degrees. Both had counted nearly the same.

## What the offline tests show
True ways and camera pictures of five recorded runs, made-up gyro errors as in the simulator, 12 samples each:

| | Before | After |
|---|---|---|
| Turn of the whole map, typical (rms) | 0.65 degrees | 0.39 degrees |
| largest of 60 | 1.75 degrees | 0.97 degrees |
| Error of the places in the last third | 0.17 m | 0.14 m |
| the same, without the common turn | 0.10 m | 0.10 m |

## Consequences
- The more robots, the better the direction. One robot alone is as before.
- 1 degree is still possible, just rarer. Better needs a start in sight of a long wall, or a better gyro.
