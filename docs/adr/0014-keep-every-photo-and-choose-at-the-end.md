# ADR 0014: Keep every photo, choose the few that are enough after the drive

Status: accepted (2026-12-26). Replaces the photo rule of [ADR 0009](0009-fewer-pictures-and-no-areas-for-the-picture-round.md) as the standard and adds to
[ADR 0012](0012-one-pass-photos.md) and [ADR 0013](0013-one-plan-for-the-team-and-short-stops.md). All numbers are offline unless they say Gazebo.

## Context
`n7_fact_dc3` (Gazebo, factory, 2026-12-26) was fast and took few photos, but:

| What was not good | Cause |
|---|---|
| Walls between 3.5 and 5 m: 85 % found instead of 95 % | The robot decided on the spot whether a photo is worth keeping, with the flat map. The map does not know height. All places the cameras passed show 96 % of these walls |
| 1 m2 of floor without a photo | robot7 had passed at 34 s and shown 70 % of it; the photo was not kept |
| 32 of 56 photo trips, 89 m, showed almost nothing that nobody had passed | the same |
| Overlap 20.2 % | half of it photo trips; six goals (95 m) went to robots that had waited 15 s, most of them planned for a teammate |
| The team stood at the end | nobody had a job, but the round ended only when it was "too slow" (30 s) |

## Options
1. **Count height on the spot.** A 3D map of the team, sent by radio all the time. Tried on the recorded drive: 266 photos show 93.6 % of the hall instead of 93.9 %. Little gain: nobody knows on the way what comes later.
2. **Keep every photo and use them all.** More than 1000 photos do not fit into the memory at full detail: the 3D model gets worse (78 % found instead of 92 % with a choice from the same photos).
3. **Keep every photo on the robot and choose the smallest set after the drive.**

## Decision
Option 3.
1. **On the robot** every photo of the drive is kept (`picture_rule:=all`), one per 0.3 m or 15 degrees, about 150 KB with its depth. The team hears only where it was taken.
2. **The photo round counts all of them.** Robots drive only to what nobody has passed, and a place must add 8 pieces (2 m of outline) instead of 4.
3. **After the drive** `langrobot_depth3d/choose.py` takes the photo that adds the most 25 cm cubes of surface, then the next one, until none adds 6. It needs only the measured depth and the places the robots
   believed in, nothing that a real robot does not have.
4. **The round ends when nobody has had a goal for 6 s**, the list of places knows what was seen last, and every robot was asked for the gaps.
5. **A robot in a narrow aisle takes at most one step past the end of what is known.** Offline one took six, through the open hall, and the team waited 151 s.
6. **A waiting robot leaves a place to the teammate that is on its way there.** Until now it took any place after 15 s (ADR 0013, point 2). Now only when that teammate has stood still for 15 s,
   or when nobody in the team has finished a place for 90 s.

`picture_rule:=needed` still gives the old rule, with its old limit.

## What the tests show
Seven robots, real nodes, kinematic model, places up to 0.1 m wrong. Six starts for each column: factory, double column, and warehouse, V; three seeds each. Means:

| | Before | Points 1 to 5 | **All (chosen)** |
|---|---|---|---|
| Mission | 328 s | 269 s | **273 s** |
| Way of all robots | 392 m | 311 m | **277 m** |
| Floor driven by two or more robots | 15.3 % | 11.9 % | **9.4 %** |
| Photo trips | 31 | 4 | **3** |
| Photos used for the 3D model | 225 | | **138** |
| Squares of floor without a photo | 8.7 | | **2.3** |
| True hall on these photos: factory, warehouse | 92.5, 95.7 % | | **92.6, 96.8 %** |
| ... walls between 3.5 and 5 m | 83, 86 % | | **84, 92 %** |

No contact in any mission.

**Point 6 on ten starts** (four more seeds, added because the time after six was 4 s longer, which decides nothing): time 280 -> 273 s (difference -6 +- 10 s), way 320 -> 279 m, floor driven by two or more 14.0 -> 9.9 %,
less in 9 of 10. In the factory it saves time in all five starts (-27 +- 7 s), in the warehouse it costs some (+14 +- 15 s): there the exploration ends earlier, but looks into gaps between the pallets follow one by one.

## Consequences
- The robots save about four times as many photos as before (930 per mission); the number that is *used* is smaller than before. On a real robot only the chosen ones need to be copied from its disk; copying them automatically is not built yet.
- The choice needs the measured depth. With colour photos alone all photos are used, as before.
- **High walls in the factory are not solved** (84 %, goal 90 %). The planner counts a wall as photographed from 0.6 to 4 m away; the camera sees a wall of 5 m up to its top only from about 4.5 m. No robot is sent
  back for a top that nobody saw. That needs a rule of its own and extra trips.
- The simulator has no computing time and only constant errors of the places, and ten missions are few. A Gazebo run decides.
