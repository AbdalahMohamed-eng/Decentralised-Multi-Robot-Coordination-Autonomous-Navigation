# ADR 0005: Picture cameras to the sides, and a picture round after the exploration

Status: accepted for `pictures:=true` (2026-12-23). Point 2 (two side cameras) is superseded by [ADR 0006](0006-one-front-camera-on-a-mast.md) of the same day.

## Context
The owner develops a model that turns 2D pictures into 3D and needs pictures from seven robots in the factory. The exploration was not made for that: it ends when the
floor is known, the depth camera sits 12 cm above the floor and looks ahead, and the steel in the factory had one plain colour.

## Decision
1. The robots go on steering with the depth camera. The picture cameras are extra and change nothing the robots drive by.
2. Two picture cameras per robot: 0.35 m high, upright (61 degrees wide, 87 high), 15 degrees up, 45 degrees to the left and right.
3. A piece of outline (25 cm) is finished with 3 pictures from directions 25 degrees apart. `view_planner.py` offers places for what is missing, the allocator gives
   them to robots without exploration work, and the mission ends when none is left.
4. The planner offers only places a car can leave again: with a full turn, or straight on along an aisle.
5. The steel in `factory_real` gets worn paint. The world file and all 133 mesh shapes stay identical, so runs before and after are comparable.

## Numbers (PLANNED, offline missions, 7 robots, factory, one mission each)

| Picture cameras | Finished pieces, of those possible | Mission | Way of the team |
|---|---|---|---|
| straight ahead, first version of the planner | 65 % (stopped at 678 s, no more progress) | - | - |
| one, 45 degrees left | 95 % | 624 s | 804 m |
| two, left and right | **98 %** | 580 s | 649 m |
| two, without the picture round | 74 % | 495 s | 474 m |

Why to the side: a shelf passed at 1.5 m is seen from 14 to 65 degrees by a side camera, but never better than 59 degrees by one that looks ahead.
Why 0.35 m: `depth_scan` checks for obstacles up to 0.40 m, so a mast of this height never touches something the robot has not looked for.
From 1.5 m away the cameras see 2.8 m high; from 2.4 m away the top of the racks (4.3 m).

## Rejected
- Raising or tilting the depth camera itself: it would lose the floor and low obstacles right in front of the robot.
- Turning the robot in front of every shelf: a car needs a circle of 1.2 m, and the aisles are too narrow for that in many places.
- Plain steel with more pictures: more pictures of nothing do not help.
- A new, fourth world with textures: the owner keeps three worlds.

## Limits
- 3 pictures and 25 degrees are PROVISIONAL. They come from geometry, not from the owner's model, which does not exist yet.
- Heights are not planned, only checked after the run (`report.json`, `racks_seen_by_height`).
- Fourteen picture cameras cost computing time in the simulator; how much is measured in the first complete run.
