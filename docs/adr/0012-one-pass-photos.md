# ADR 0012: Photograph while exploring; go back only for what has no photo at all

Status: accepted (2026-12-25). Changes the photo rule of [ADR 0010](0010-positions-from-walls-and-shorter-missions.md) (points 2 and 3 of its decision). All numbers are offline unless they say Gazebo.

## Context
The owner wants the hall explored in less time, with fewer photos, and without robots driving over the same floor. Four Gazebo runs (2026-12-24 and 25) show where the overlap comes from:

| Gazebo run | Floor driven by two or more robots | of it: second drive in the photo round | while exploring | Photos |
|---|---|---|---|---|
| `n7_pictures_ware1` (older photo rule) | 47.8 % | 28.4 | 14.9 | 1329 |
| `n7_fast1` | 24.6 % | 13.5 | 7.9 | 453 |
| `n7_fast2` | 24.5 % | 10.3 | 11.9 | 466 |
| `n7_fast3` | 29.9 % | 19.2 | 9.6 | 499 |

The team drives the hall twice: once to explore, once for photos. In `n7_fast3` 56 of the 100 photos of the second drive showed only surfaces that had a photo already.

## Options
1. **Areas for every robot** that nobody else may enter. Tried and dropped in [ADR 0009](0009-fewer-pictures-and-no-areas-for-the-picture-round.md): robots that are done stand still, the mission gets longer.
2. **No photo round.** Then 2 to 8 % of the surfaces have no photo, mostly behind racks.
3. **One photo per surface everywhere.** The second one costs nothing when a robot passes anyway, and it lets the 3D program check the first.
4. **Send robots only for the first photo, take the second in passing.**

## Decision
Option 4, and two rules that belong to it:
1. **A trip only for surfaces without any photo** (`views.Rule.trip`). Passing robots still save a second one. `three_sides` stays as it was.
2. **Wait for the best view** (`views.BestView`, `picture_hold_s:=2.0`). A useful photo is kept in memory and replaced by the next one while that shows at least 80 % of the same missing
   pieces and no fewer in total. It is saved before something goes out of sight, after 2 s, or when the robot stands.
3. **Every robot prefers its own floor** (`view_taken_cost`, `taken_cost`: 1.0 for camera teams): on the way to a photo place or an unknown area a metre over floor that only teammates
   drove over counts double. A preference, no border. Teams with LiDAR stay as they were.
4. **The 3D program keeps what one photo sees and none contradicts** (`lone: true`), otherwise surfaces with one photo would be missing.

## What the tests show
**Wait for the best view**, replayed on the drives of the Gazebo runs (same drive, only the rule changes). The replay of the old rule gives 501 photos for `n7_fast3`; 499 were saved in the run.

| Drive | Photos before | after | Outline with a photo, before | after |
|---|---|---|---|---|
| `n7_fast1` | 453 | 336 | 92.6 % | 92.1 % |
| `n7_fast2` | 466 | 355 | 95.3 % | 95.9 % |
| `n7_fast3` | 501 | 371 | 97.8 % | 97.3 % |
| `n7_pictures_ware1` | 479 | 378 | 56.8 % (*) | 56.4 % (*) |

(*) The map of that run has double walls; the outer lines can never be seen.

**3D model** from the photos of `n7_fast3` with the errors of a real camera, right / found within 10 cm: all 499 photos 98.9 / 99.1 %; without the 56 photos of rule 1: 98.8 / 98.9 %; the same without rule 4: 98.9 / 98.3 %.

**Whole missions**, kinematic model, seven robots with the camera, the same starts; four in the warehouse (diamond), one in the factory (wedge); mean of the five:

| | Before (7babda8) | All rules | Better in |
|---|---|---|---|
| Mission | 482 s | 426 s | 4 of 5 |
| Way of all robots | 525 m | 418 m | 4 of 5 |
| Floor driven by two or more robots | 31.0 % | 22.0 % | 4 of 5 |
| Photos | 367 | 267 | 5 of 5 |

Of these, rules 1 and 2 and the own floor for photo places bring most of the photos and the time, the own floor for exploring most of the overlap (four missions without and with it: 27.2 and
21.4 %, 432 and 430 s). A stronger preference (`view_taken_cost:=3`) brought nothing more. Overlap cannot become zero: all robots start in one corner and share the aisles.

## Consequences
- Fewer surfaces have two photos (about 75 to 85 %, was about 85 to 90 %). A single bad photo of such a place is not corrected by a second one. Photogrammetry needs `picture_sides:=three_sides`.
- "Finished surfaces" now means: at least one photo. Percentages of earlier runs (two photos) cannot be compared with it; `views.json` also has `full`, the number with two.
- A photo stays in memory for up to 2 s; when the recorder dies, at most one photo per robot is lost.
