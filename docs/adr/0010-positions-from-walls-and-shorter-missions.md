# ADR 0010: Camera robots correct their place by walls; two photos from anywhere; no trips for small rests

Status: accepted (2026-12-24). Replaces the photo rule of [ADR 0005](0005-picture-cameras-and-picture-round.md) ("3 pictures, 25 degrees apart") and its end of the picture round, adds to
[ADR 0004](0004-odometry-of-camera-robots.md) and [ADR 0009](0009-fewer-pictures-and-no-areas-for-the-picture-round.md). All numbers here are offline unless they say Gazebo.

## Context
Three complete missions with seven camera robots (Gazebo, 2026-12-24: `n7_pictures_real1`, `real2`, `ware1`) had the same three weaknesses:

| Weakness | Cause, measured in the recordings |
|---|---|
| Positions wrong by 0.3 to 0.4 m at the end | the direction was corrected by the walls, the place by nothing: it is the sum of all wheel turns |
| Missions of 850 to 1100 s although 95 % of the floor was known after 203 to 279 s | the rest was the picture round. The last 117 to 267 s finished 0.1 to 2.4 % of the surfaces |
| 1300 to 4400 photos, and a hole in the floor of the 3D model | the rule was made for programs that compare photos (photogrammetry). A depth camera, and a network that looks at one photo, need no second direction. Nobody asked for the floor |

A fourth one showed up on the way: small rests of unknown floor that no robot can reach, for example a gap of 9 x 0.9 m between a rack and a wall. The last 122 s of `real1` were eleven goals
to that gap.

## Options
**Place.** Scan matching in SLAM Toolbox with a camera of 87 degrees was tried earlier and lost the map (ADR 0002). Marks on the walls would work, but every hall would have to be prepared.
Chosen: walls the robots have already seen. They are there in every hall and the program finds them anyway for the direction.

**Photo rule.** 3414 recorded photos of `real2`, the rule replayed with the map of each moment, then the 3D model with the errors of a real depth camera, compared with the whole hall:

| Photos | Right | Found | |
|---|---|---|---|
| all 3414 | 97 % | 97 % | every 4th pixel |
| 504: two per wall piece, one per floor square | 100 % | 86 % | every 4th pixel |
| **504, the same** | **100 %** | **95 %** | **every 2nd pixel, a point needs 2 photos instead of 3** |
| 645: three per wall piece | 99 % | 94 % | every 2nd pixel, 3 photos |
| 314: one per wall piece | 100 % | 79 % | every 4th pixel, 2 photos |

**Overlap.** Areas for every robot were tried and dropped in ADR 0009. The way driven twice came from the long picture round and from the small rests, so both are cut instead.

## Decision
1. **Place** (`wallplace.py`, `wall_place:=true`). The first look at a wall stores it, with the robot's own uncertainty. Every later look measures the robot's place at right angles to that
   wall. Robots tell each other their walls (`/team/walls`). A correction moves the robot by at most 5 cm per scan, so the driving controller sees no jump.
2. **Photo rule** (`picture_sides:=one_side`): 2 photos of a wall piece from anywhere, 1 of every square metre of open floor, and a photo is saved only when it helps at least 3 of them.
   `three_sides` is the old rule, for photogrammetry.
3. **Worth the way** (`view_per_m:=0.5`): a place in the picture round must bring half a piece per metre.
4. **Small rests**: a frontier up to 1.2 m long is given up for the whole team after two tries within 1.5 m of it, and listed in the report. The owner's rule of 2026-12-22 for given-up frontiers applies.
5. **End** (`view_slow_s:=45`): nothing left to explore and less than 1 % more finished surfaces in 45 s.

## What the offline tests show
Error of the place in the last third of a mission, recorded scans with camera errors: 0.21 to 0.11 m (`real1`), 0.14 to 0.06 m (`real2`), 0.18 to 0.13 m (`ware1`), 0.25 to 0.12 m (`front5`).
What is left is mostly a turn of the whole map, which does not bend it.

Seven robots, wedge, factory, whole missions without Gazebo (one world; 2 starts before, 3 after):

| | Before | After |
|---|---|---|
| Mission | 676 and 720 s | 442, 476 and 539 s |
| Photos | 1151 and 1145 | 467, 499 and 512 |
| Way of all robots | 801 and 907 m | 498, 533 and 642 m |
| Floor crossed by two or more robots | 40 and 44 % | 23, 26 and 31 % |
| Floor known at the end | 98 and 100 % | 98, 98 and 100 % |

## Consequences
- Needs straight walls of at least 1 m that stand at right angles, like the correction of the direction. In a round or empty hall switch it off (`wall_place:=false`).
- Along a wall nothing corrects the place until a wall of the other direction comes into view.
- All robots must start at known places: that is what makes their walls fit together.
- A new object that stands near a stored wall, up to 0.45 m, can pull a robot to it. The limit of 3 standard deviations makes that rare, not impossible.
- Fewer photos leave less to average: with the network instead of the depth camera 504 photos find 77 % of the hall, 3414 photos 93 %. Use `picture_rule:=all` when a run is meant for training.
- The rule for small rests also applies to LiDAR robots with the sector division. Tested offline only for them.
