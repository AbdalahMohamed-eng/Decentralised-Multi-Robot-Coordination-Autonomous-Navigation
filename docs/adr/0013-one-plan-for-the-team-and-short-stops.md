# ADR 0013: One plan for the whole team, and short stops

Status: accepted (2026-12-25). Adds to [ADR 0012](0012-one-pass-photos.md); its preference for the own floor stays. All numbers are offline (kinematic model, real nodes) unless they say Gazebo.

## Context
Until now every free robot took the place that was cheapest for itself at that second. Nobody asked whether a teammate would drive past the same place a little later.
The recorded Gazebo runs show two losses:

| Loss | Gazebo runs `n7_fast3`, `n7_ware2`, `n7_ware_v1`, `n7_ware_v2` |
|---|---|
| Standing at a goal: 3 s of waiting, then planning and reserving | about 6.5 s per goal, 90 to 122 s per robot and mission |
| Way that a joint plan over the same places saves (replay) | 80 to 129 m of 333 to 551 m; floor driven by two robots 14 to 20 % -> 8 to 12 % |

Zero overlap is not a useful target: all robots start in one place, share the aisles, and scans must overlap to join the maps. About 8 to 12 % is what a good plan can reach here.

## Options
1. **Fixed areas per robot.** Tried and dropped (ADR 0009): robots that are done stand still.
2. **Auctions between robots.** Needs no station, but gives longer ways than one joint plan, and here the merged map is made at the station anyway.
3. **One plan at the station, made again whenever a robot is free.**
4. **A learned policy.** The literature search found no result for a team of car-like robots, and its decisions cannot be checked.

## Decision
Option 3 (`tours.py`, `joint_tours`), and with it:
1. **Tours.** All places still to be done, for exploring or for photos, are given out as one tour per robot. Robots that are still driving take part from their goal on. The cost is the way of all robots
   plus the longest single way, because that one ends the mission. Only the first place of a tour is given out, so a tour is a forecast, never a promise.
2. **No goal is also an answer.** A robot whose tour is empty waits, because a teammate comes past there. After 15 s it is given one as before, in case that teammate is stuck.
3. **Short stops** (`quick_goals`). A robot asks for its next goal 1 s after an arrival instead of 3 s. Frontiers it can see from there are left out for 4 s, until the map shows them.
4. **An empty plan ends the photo round.** When all robots stand and no place is worth its way for anybody, although the planner has seen a map with everything in it, the round is over
   (`not worth the way`). Before, one robot after the other took a place of 1 m after 15 s, and the others stood.
5. All of it is on for camera teams with `strategy:=sector_division` and off for everything else, so earlier results of the other modes stay comparable.

If the station fails the robots stop, as before. The four safety layers are unchanged and do not depend on the plan.

## What the tests show
Seven robots with the camera, four starts each (factory, double column, and warehouse, V; two seeds), means:

| | Fixes only, long stops | Joint tours, long stops | Fixes, short stops and audit fixes, no tours | All (chosen) |
|---|---|---|---|---|
| Mission | 419 s | 420 s | 366 s | **332 s** |
| Way of all robots | 441 m | 420 m | 450 m | **387 m** |
| Floor driven by two or more robots | 23.3 % | 20.5 % | 20.1 % | **15.0 %** |
| Photos | 223 | 224 | 233 | 225 |
| Outline with a photo | 86.7 % | 90.0 % | 85.7 % | 89.6 % |

The table is without point 4, which came last: with it 324 s, 384 m, 14.8 %, 225 photos and the same outline. In six missions it saved 27 s once and 6 s once, and the others took 0 to 3 s longer.

No contact in any mission. The short stops bring the time, the tours the way and the overlap. The number of photos does not change: it depends on the surfaces, not on the order.

## Consequences
- Four missions per variant are few, and the kinematic model has no computing time and no SLAM errors. The Gazebo run decides.
- Shorter stops give the gyro less rest to find its bias: with the gyro alone the heading error after 400 s grows from 1.6 to 2.4 degrees (simulation of the gyro). In the recorded runs the walls hold it at
  0.1 to 0.95 degrees. In a hall without straight walls set `quick_goals:=false`.
- A second thread that takes in messages while the allocator computes was built and measured with real ROS at real speed (40 s, no Gazebo): answers became slower, 0.25 s instead of 0.16 s on average.
  It was taken out again. One decision takes 0.4 s on average, 0.9 s at most.
- The allocator is a large node. Splitting it is planned with tests that hold its present behaviour, not together with a change of behaviour.
