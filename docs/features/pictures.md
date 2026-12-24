# Pictures for a 2D-to-3D model

Camera robots map a hall and take colour pictures on the way. After the run you have a data set to develop and judge a model that turns 2D pictures into 3D.

> **State: see [Results](#results).**

## Why the pictures alone are not enough to drive

A colour picture has no distances. Until the model exists, the robots steer by the depth of the same camera.

## The three problems and their solutions

| Problem | Solution |
|---|---|
| The robots stop when the floor map is complete, but not every object was seen from enough sides | **Picture round**: robots with nothing left to explore drive to places where pictures are missing. The mission ends after that |
| A camera 12 cm above the floor sees the upper shelves only from far away | **The camera sits on a short mast**: 35 cm high, tilted 15 degrees up. It is the one front camera of the robot: it steers and takes the pictures |
| Steel of one plain colour gives a model nothing to hold on to | **Worn paint** in the factory: scratches, chips, rust, grease, labels. No shape changed |

The reasons and the numbers are in [ADR 0005](../adr/0005-picture-cameras-and-picture-round.md), [ADR 0006](../adr/0006-one-front-camera-on-a-mast.md) and
[ADR 0009](../adr/0009-fewer-pictures-and-no-areas-for-the-picture-round.md).

## When is an object finished?

The outline of everything on the map is cut into pieces of 25 cm. A piece is finished when **at least 3 pictures** show it, from directions **at least 25 degrees apart**,
from at most 4 m away and not flatter than 65 degrees. A piece that no reachable place can finish, for example behind a rack, is not asked for.

## Which pictures are saved?

Every 0.3 m or 15 degrees the robot looks at its camera picture. It saves it **only when it shows a piece of outline that is not finished yet**, from a direction that is
new for this piece. Pictures of other robots count too. Without a map for 30 s it saves every picture, so nothing is lost when the connection fails.

`picture_rule:=all` saves every picture, as before 2026-12-24. That gives about three times as many.

## How it works

```mermaid
flowchart LR
  G[front camera, colour] --> R[picture_recorder<br/>saves what is still needed] --> D[(pictures)]
  R -->|/team/pictures| V[view_planner<br/>what is missing, from where?]
  M[/map_planning/] --> V
  M --> R
  V -->|/team/views| A[frontier_allocator] -->|/team/assign, kind view| E[mapping_explorer]
  D --> S[pictures_dataset.py<br/>after the run]
```

- The pictures have a bridge and a process of their own. If they fail, the robots go on.
- Without `view_planner` the mission ends as before.
- The round ends when nothing is left, when for 30 s nobody can reach what is left, when 21 goals of a team of seven bring less than 1 % more, or 900 s after the last
  exploration goal.
- A robot that already stands at the right place but looks elsewhere cannot turn on the spot. It drives 1.6 to 3 m away and comes back straight.

## Use

```bash
./langrobot explore --robots 7 --sensor rgbd --pictures --world factory --formation double_column --distance 1.0 --time 1500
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

## Limits

- The end of the round comes late: in the warehouse the last 206 s brought only 3 % of the surfaces.
- Open floor is not asked for. In the warehouse 7 m2 of it are missing in the 3D model.
- The robots' positions drift by 0.15 m on average. That causes double walls in the map and most of the near-collisions.

- Gazebo pictures are cleaner than real ones: no blur, no noise, no changing light. A model trained only on them will not simply work on real pictures.
- The camera mast has no body in the simulation. On a robot it must be light, stiff and measured exactly.
- The camera of the factory runs is a typical one (`rgbd_mast`). The real robot gets an Intel RealSense D455: `--sensor d455`, numbers of its data sheet, run once in the warehouse
  ([camera guide](../hardware/CAMERA.md)).
- The exact depth exists only in the simulation.
