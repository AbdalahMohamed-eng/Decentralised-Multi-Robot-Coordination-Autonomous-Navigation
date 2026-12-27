# Pictures for a 2D-to-3D model

Camera robots map a hall and take colour pictures on the way. After the run you have a data set to develop and judge a model that turns 2D pictures into 3D.

> **State: see [Results](#results).**

## Why the pictures alone are not enough to drive

A colour picture has no distances. Until the model exists, the robots steer by the depth of the same camera.

## The three problems and their solutions

| Problem | Solution |
|---|---|
| The robots stop when the floor map is complete, but not every object was photographed enough | **Picture round**: robots with nothing left to explore drive to places where pictures are missing. The mission ends after that |
| A camera 12 cm above the floor sees the upper shelves only from far away | **The camera sits on a short mast**: 35 cm high, tilted 15 degrees up. It is the one front camera of the robot: it steers and takes the pictures |
| Steel of one plain colour gives a model nothing to hold on to | **Worn paint** in the factory: scratches, chips, rust, grease, labels. No shape changed |

The reasons and the numbers are in [ADR 0005](../adr/0005-picture-cameras-and-picture-round.md), [ADR 0006](../adr/0006-one-front-camera-on-a-mast.md),
[ADR 0009](../adr/0009-fewer-pictures-and-no-areas-for-the-picture-round.md), [ADR 0010](../adr/0010-positions-from-walls-and-shorter-missions.md) and
[ADR 0012](../adr/0012-one-pass-photos.md).

## When is a surface finished?

The outline of everything on the map is cut into pieces of 25 cm, the open floor into squares of 1 m. What each needs depends on `picture_sides`:

| | A piece of wall, rack or machine | A square of open floor | For |
|---|---|---|---|
| **`one_side`** (standard) | 2 photos from anywhere. **A robot is sent only for the first one**; the second is taken when a robot passes anyway | 1 photo from 1.6 to 3.5 m | a depth camera, or a network that looks at one photo: every pixel has a distance of its own |
| `three_sides` | 3 photos, directions at least 25 degrees apart | not asked for | programs that compare photos with each other (photogrammetry) |

A photo counts from at most 4 m away and not flatter than 65 degrees. A piece that no reachable place can finish is not asked for.

**Narrow aisles.** Behind a rack that stands 0.8 to 1.2 m from a wall a robot can drive, but not turn. Such an aisle is offered as a drive-through: in at one end, straight along the wall, out
at the other, with photos on the way. One drive is enough, and never two robots at the same time.

1. **It may be unknown inside.** From outside the camera sees a few metres into it. The robot gets a goal as far in as the map shows, looks, and gets the next one, until it is out. When a goal does not work it goes on in hops of 2 m on the middle line, but at most one hop past the end of what is known.
   (In `n7_fast2` the rule still wanted every metre known before the start. 0.6 m in the middle stayed unknown, so nobody was sent.)
2. **First goal in the aisle, second at its end.** With the end alone the planner takes the wide aisle beside it.
3. **Somebody stands in front of it:** that robot makes way, the drive starts again 15 s later, and it counts as half a try. After a drive that did not get in, the next robot lines up in
   front of the aisle first.
4. **Nobody looks into it again and again from outside:** one look from each end is enough, because a robot will drive through. While it does, nobody else is sent to its ends. What is still
   unknown in the aisle when it has been driven or given up, stays unknown.
5. **Only metres driven inside count.** The far end becomes a goal when the whole way is known. A robot that gets there round the outside has not been through, and the next one is sent.
6. A dead end is never offered: the robot could not turn.
7. **Seeing 1 m into it is enough** when nobody knows what comes after that.
8. **The aisle is free again** when its robot fails, or gets no next goal for 45 s, or when no path leads to the next goal and the newest map shows no other one. Until 2026-12-26 the robot got the same goal three times,
   15 s apart; in `n7_ware_v3` that closed an aisle for 41 s, and a teammate had to drive 21 m round the racks instead of 10 m through it.

**A square of floor** without a photo counts like two pieces of wall, so four of them are worth a short trip (two with the old rule).

**The tops of the outer walls.** The camera is 0.35 m above the floor and looks 15 degrees up: it sees a wall up to 5 m only from 4.5 m away. So every piece of an outer wall also needs one photo from 4.5 to 6 m
(farther away the measured depth is not used any more). The planner works these distances out from the camera and from `wall_height_m` (standard 5 m; enter the height of the real hall, 0 switches it off). Most tops
are photographed in passing; a robot drives only for 2 m of wall or more that are still missing, and for 4 m or more while the team still explores, because
teammates will pass there anyway. Offline this brought the high walls of the factory from 84 to 91 % and cost about 20 s. What stands inside the hall is not covered: the flat map does not say how high it is. In RViz these
points float 1.2 m above the others.

**Gaps between things.** Some small places are given up although nobody has looked into them, because every look went past them (`n7_ware2` and `n7_ware_v1`: 1.3 m2 between the pallets).
When a robot has nothing left to explore it looks into such a gap once, before it takes photos: from a place that has most of the unknown floor in view, turned to its middle. Then it creeps on
0.7 m, because the map takes in a new picture only after 0.5 m of way. Not beside a narrow aisle (one robot drives through) and not farther than 20 m.
When nobody explores any more, every robot that has been free for 2 s is asked, also when all photo places that are left belong to teammates: the nearest one first, one of the others in turn.

**Looks that find nothing.** In six Gazebo runs 20 looks into gaps were expected to find 344 m2 of floor and found 3.7 m2: the expected number also counts what
is unknown outside the walls and inside the racks. So when nobody explores any more, the allocator counts only the unknown floor right behind the gap, inside the hall and up
to 3 m deep (`alloc.HiddenFloor`). With 4 m2 or more a robot goes there. With less it goes only when it is finished before the last other job, so that the mission
does not get longer. A rest of up to 2.5 m that has been looked at once is then given up as well. What stays unknown this way are pieces of about 0.25 m2 between things.

**A job that turns out too far.** The allocator counts the way on its own map, but the robot drives what its own path planner finds, with its turning circle and round teammates in the way. In `n7_ware_v3` 10 m were
counted and 21 m driven, 54 s. So with every look into a gap and every photo place the robot is told the longest way it is worth (counted + 5 m). It plans first, and when its way is longer it gives the job back before it
moves and says how long the way is. For a minute the allocator counts this way for this robot, and a nearer teammate can have the job. A robot that is asked again because nobody else is near goes.

**A photo that a teammate has taken meanwhile.** While a robot drives to a photo place, the photo planner counts every 3 s what this photo still adds to those taken by now (`views.still_adds`). When it adds nothing in two lists in a
row, the allocator calls the robot back and gives it other work. In four recorded Gazebo runs 8 of 94 trips went on like that for 2 to 22 s. A robot in a narrow aisle drives through all the same.

**The last trips.** As long as teammates are at work, a photo trip costs no time. At the end it does: in `n7_ware_v3` everything was done after 275 s and one robot drove another 19 s for 2 m of wall. So when nobody
explores any more, the team only makes trips that end before the last other job, or that bring enough for the time by which the mission becomes longer: 1 % of all pieces per 30 s, all robots together, the same limit that ends
the round. Looks into gaps count as other work, not as exploring, so the last places are offered while they still go on. What is left out stays without its photo from far enough away, mostly tops of walls.

**The end.** When the photo round is over, small rests of unknown floor (up to 1.2 m) that somebody has already looked at are given up. In `n7_fast2` the robots drove to them for another 226 s.
Drives to last photo places are called off then, also when unknown space is left that no robot can go to, like the inside of a rack seen between its beams. And the mission ends when no robot can do
anything more: as soon as every robot was asked, or when nobody has had a goal for 6 s and nobody takes what is left.

## Which photos are saved?

**Every photo that a robot takes in passing**: one every 0.3 m or 15 degrees (`picture_rule:=all`, standard since 2026-12-26). They stay on the robot's own disk, about 150 KB each with their depth, 30 to 50 MB per
robot and mission. All robots tell each other where they took one, so no robot drives to something that a teammate has already shown.

**The few that are enough are chosen after the drive** ([2D to 3D](2d-to-3d.md#which-photos-are-used)). Then the whole hall is known, also its height. Until 2026-12-26 the robots decided on the spot, with the flat map: it knows
that a wall is there, but not that its upper part is missing on the photo. So they threw away good photos and drove back for others ([ADR 0014](../adr/0014-keep-every-photo-and-choose-at-the-end.md)).

**The old rule** is still there with `picture_rule:=needed`: a photo is saved only when it helps at least 3 pieces or squares that are not finished yet, photos of other robots count too, and without a map
for 30 s everything is saved. It waits for the best view: a useful photo is kept in memory and replaced by the next one as long as that shows at least 80 % of the same missing pieces and no fewer in total.
It is saved just before something goes out of sight, after 2 s at the latest (`picture_hold_s`), or when the robot stands.

**A trip only for more than a small rest.** A place must add 8 pieces (2 m of outline, or four squares of floor), with the old rule 4.

Taking photos costs no time by itself: the robot does not stop for them. What costs time is driving to missing places. So a robot drives there only when the place brings at least half a piece per
metre of way (`view_per_m`).

**The robot with the shortest way drives.** When a teammate can be there on a way at least 3 m shorter, the place is left to it, also when it first finishes its present goal. A robot that stands near
but looks away needs a detour of about 5 m, because a car cannot turn on the spot; that counts too. After 10 s without the teammate the robot takes the place itself. Until 25 December the robot
that had waited longest was sent, once 26 m to a corner where a teammate stood 3 m away.

**Every robot stays on its own floor.** On the way to a photo place a metre over floor that only teammates have driven over counts double (`view_taken_cost`). In four Gazebo runs 42 to 64 % of the
floor driven by two robots was driven the second time on such ways. It is a preference, not a border: areas that nobody else may enter were tried and made the mission longer
([ADR 0009](../adr/0009-fewer-pictures-and-no-areas-for-the-picture-round.md)).

Why these numbers: [ADR 0010](../adr/0010-positions-from-walls-and-shorter-missions.md), [ADR 0012](../adr/0012-one-pass-photos.md) and [ADR 0014](../adr/0014-keep-every-photo-and-choose-at-the-end.md).

## How it works

```mermaid
flowchart LR
  G[front camera, colour] --> R[picture_recorder<br/>saves every photo] --> D[(pictures)]
  R -->|/team/pictures| V[view_planner<br/>what is missing, from where?]
  M[/map_planning/] --> V
  M --> R
  V -->|/team/views| A[frontier_allocator] -->|/team/assign, kind view| E[mapping_explorer]
  D --> S[pictures_dataset.py<br/>after the run]
  D --> C[choose.py<br/>which photos are enough]
```

- The pictures have a bridge and a process of their own. If they fail, the robots go on.
- Without `view_planner` the mission ends as before.
- The round ends when nothing is left, when every robot was asked and none can reach a place that is worth the way, when nobody has had a goal for 6 s although the list of places is up to date, when 30 s (`view_slow_s`) or 21 goals of a team of seven bring less than 1 % more, or 900 s
  after the last exploration goal.
- A robot that already stands at the right place but looks elsewhere cannot turn on the spot. It drives 1.6 to 3 m away and comes back straight.

## Use

```bash
./langrobot explore --robots 7 --sensor d455 --pictures --world factory --formation wedge --distance 1.0
```

In RViz the display "Pictures" shows green points on finished pieces and orange points where pictures are missing.

## What you get

In the run folder, under `pictures/`:

| File | Content |
|---|---|
| `transforms.json` | every picture with its true camera position (nerfstudio format) |
| `transforms_estimated.json` | the same with the position the robot believed in |
| `robotK/front/color/` | the pictures, 640 x 400 pixels |
| `.../depth/` | the right answer: exact distance per pixel, 16 bit, millimetres |
| `.../mask/` | where another robot is in the picture; leave these pixels out |
| `split.json` | which pictures are for training and which for testing, from different parts of the hall |
| `reference.ply` | the hall as coloured 3D points: what a model should find |
| `floor.png` | the floor from above, merged from all robots |
| `views.png`, `report.json` | which objects are finished, and checks of the data |

**Do not train with the test pictures.** A model that estimates depth from one picture uses `split.json`: its test pictures come from a part of the hall it has never seen.
A model of this one hall from many pictures uses the lists in `transforms.json`.

## Results

GAZEBO-EXECUTED on 2026-12-24 (`n7_pictures_real1` and `n7_pictures_real2`): seven robots, factory, the steering camera with the errors of a real one, two runs, 9 of 9 checks each.
Not yet checked in RViz by the owner.

| | real1 | real2 |
|---|---|---|
| Mission, ended by itself | 1105 s | 911 s |
| Floor mapped; 95 % after | 99.96 %; 243 s | 99.89 %; 279 s |
| Pictures | 4400 | 3414 |
| Surfaces with enough pictures from enough sides, of those that can be reached | 94 % | 93 % |
| Racks seen by at least 3 pictures: up to 1 m, 2.1 m, 3.2 m, above | 86, 90, 78, 48 % | 87, 87, 77, 51 % |
| How well two pictures fit together: at the true positions, at those the robots believed in | 2 mm, 7 cm | 2 mm, 4 cm |
| Collisions / near-collisions | 0 / 1 | 0 / 0 |

Between the two runs a rule was added that ends a backward drive near an obstacle. It never had to act in the second run.

The run before them (`n7_pictures_front5`, a camera without errors) had 3 near-collisions, double walls and 10 m2 of floor behind the walls. The causes are corrected; details in
[TEST_RESULTS.md](../TEST_RESULTS.md), sections 5bp to 5bt.

**Warehouse, with the camera of the real robot and the rule for fewer pictures** (`n7_pictures_ware1`, GAZEBO-EXECUTED on 2026-12-24, one run, 9 of 9 checks, not yet checked in RViz
by the owner): ended by itself after 906 s, 99.96 % of the floor mapped, 1329 pictures, 92 % of the reachable surfaces finished, no collision, **4 near-collisions**. Causes and numbers:
[TEST_RESULTS.md](../TEST_RESULTS.md), section 5bw.

**Factory again, with the rule for few photos, places from walls and the shorter end** (`n7_fast1`, wedge, GAZEBO-EXECUTED on 2026-12-24, one run, not yet checked in RViz by the owner): 516 s,
454 photos, 595 m of way, no collision, 2 near-collisions. **8 of 9 checks: coverage 95.63 % instead of 98 %**, because the whole map is turned by 1.1 degrees; without the turn it is 99.6 %.
Cause and numbers: [TEST_RESULTS.md](../TEST_RESULTS.md), section 5bx.

**The same mission with the corrected direction of the map** (`n7_fast2`, GAZEBO-EXECUTED on 2026-12-24, one run, 9 of 9 checks, not yet checked in RViz by the owner): 98.79 % of the floor mapped,
453 photos, 671 m, no collision, 1 near-collision. The map is straight (0.2 degrees). **Two things were not good:** 738 s instead of 516 s, because the robots kept driving to small rests, and
4 m of wall behind the last rack are still without a photo: [TEST_RESULTS.md](../TEST_RESULTS.md), section 5by.

**With both corrected** (`n7_fast3`, GAZEBO-EXECUTED on 2026-12-25, one run, 9 of 9 checks, not yet checked in RViz by the owner): 565 s, 99.86 % of the floor mapped, 499 photos, 665 m, no collision,
1 near-collision. A robot drove behind the last rack for the first time, and the wall there is complete. Still open: overlap 31 % instead of 25 %, most of it in the photo round, and 35 s for one useless last
drive. Numbers: [TEST_RESULTS.md](../TEST_RESULTS.md), section 5bz.

**With one plan for the whole team** (`n7_fact_dc3`, double column, GAZEBO-EXECUTED on 2026-12-26, one run, 9 of 9 checks, not yet checked in RViz by the owner): 385 s, 99.95 % of the floor mapped,
**265 photos**, 521 m, 20.2 % of the driven floor used by two or more robots (29.9 % before), no collision and no near-collision. The start formation differs from the run before, so not all of it is the
work of the new code. The price is the upper part of the hall: fewer photos show it. Numbers: [TEST_RESULTS.md](../TEST_RESULTS.md), section 5ck.

**The same start with every photo kept, the waiting rule and the wall tops** (`n7_fact_dc4`, GAZEBO-EXECUTED on 2026-12-26, one run, 9 of 9 checks, not yet checked in RViz by the owner): **312 s**, 99.77 % of the floor
mapped, 392 m, **10.6 % of the driven floor used by two or more robots**, no collision and no near-collision. 1190 photos kept, 284 of them used: the 3D model has 94 % of the high walls (85 % before) and no hole in the floor.
About 20 s at the end went into one useless last look. Numbers: [TEST_RESULTS.md](../TEST_RESULTS.md), section 5cn.

## Limits

- The direction of the map comes from the start: each robot measures the walls once with its own gyro, the team takes the mean. A turn of the whole map of some tenths of a degree remains.
- Within the map the robots' places are wrong by 0.04 to 0.08 m on average (0.15 to 0.2 m before the walls corrected them).
- Gazebo pictures are cleaner than real ones: no blur, no noise, no changing light. A model trained only on them will not simply work on real pictures.
- The camera mast has no body in the simulation. On a robot it must be light, stiff and measured exactly.
- The camera of the factory runs is a typical one (`rgbd_mast`). The real robot gets an Intel RealSense D455: `--sensor d455`, numbers of its data sheet, run once in the warehouse and three times in the factory
  ([camera guide](../hardware/CAMERA.md)).
- The exact depth exists only in the simulation.
