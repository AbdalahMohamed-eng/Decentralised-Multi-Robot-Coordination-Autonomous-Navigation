# ADR 0007: Camera robots may drive backward

Status: accepted for robots with a camera (2026-12-23). LiDAR robots keep planning forward only.

## Context
In `n7_pictures_front3` more than half of the driving goals were refused. A robot that looks at a rack ends with its nose at it, and in an aisle of 1.8 m a car cannot turn round. The
planner knew forward driving only (Dubins curves) and found no way.

## Options, measured with the real planner on the refused goals of that run
| Option | Goals with a way |
|---|---|
| as it was, forward only | 17 of 73 |
| first back out to a place where a full circle fits | 24 more of the 56 refused ones |
| **the planner may use reverse gear (Reeds-Shepp curves)** | 73 of 76 |

## Decision
- `nav_reverse` (launch argument, `auto`): on for robots with a camera. A metre backward costs the planner as much as two forward.
- The explorer cuts a path into pieces that go only forward or only backward (`legs.py`) and drives them one by one, each with its own finish line. The path follower steers at a
  point ahead and would take the short cut where the path turns back.
- A robot that ends more than 0.30 m or 30 degrees beside the end of a piece plans again, at most twice per goal.
- A goal without room for a turning circle is allowed and costs 3 m more.

## Safety
The camera does not see backward. The path stays on floor that is known to be free, teammates are avoided by their reported positions, and the ultrasonic supervisor allows
0.25 m/s backward, only while all five rear sensors work. None of these limits was changed.

## Consequences
- `n7_pictures_front5` (Gazebo, one run): 141 goals reached, 29 refused by the planner, 26 blocked by a teammate, 4 aborted. 181 of 1057 m were driven backward.
- **Two of its three near-collisions happened while driving backward** (0.06 and 0.09 m from a rack): the supervisor stops at about 0.08 m. The positions were up to 0.4 m wrong in
  that run; whether the gaps grow with the corrected positions has to be shown.
- Only one planner of this kind may run per process: it keeps its motion tables in static variables, and a second one with other settings changes the first.
