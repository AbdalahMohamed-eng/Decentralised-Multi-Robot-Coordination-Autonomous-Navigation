# ADR 0008: 3D from pictures: a depth network per picture, then joining

Status: accepted (2026-12-24). Offline; nothing of it steers a robot.

## Context
The robot has one camera, in front. After a mission the colour pictures and the camera's positions are there. The owner wants a model that turns the 2D pictures into 3D and will use it on
physical robots. Available for training and running: a laptop without a usable graphics card.

## Options
| Option | For | Against |
|---|---|---|
| **A. A network guesses the depth of one picture; the positions join the pictures** | works with one picture; runs in 0.17 s on the processor; pretrained networks exist; errors of one picture can be corrected by the others | the network must know the kind of scene; thin things are blurred |
| B. Classic photogrammetry (points found again in several pictures, then triangulated) | exact, no training | plain walls and steel give no points; a robot that drives straight ahead sees everything from nearly the same direction |
| C. One model per hall (NeRF, Gaussian splatting) | beautiful pictures | new training for every hall, a graphics card, no direct surface |
| D. Several pictures into one network | best accuracy in the literature | large networks, far too slow here |

## Decision
Option A, with **Depth Anything V2 Small (metric, indoor)**, 24.8 million numbers. Its authors put the small model
under Apache-2.0 and the larger ones under a non-commercial licence; the page of the metric version names none, so ask before selling anything with it. The decoder and the last 4 of 12 encoder layers were trained further on 1910
pictures of `n7_pictures_front5`.

The joining (`cloud.py`, `places.py`) needs no network and no ROS:
1. the robots' positions are a few decimetres wrong. Pieces of 2.5 m of each robot's way are moved, all at the same time, until the surfaces that several of them saw lie on top of
   each other (least squares, distance of a point to the plane it belongs to). The depth that the camera measured decides, if it was saved; otherwise the network's;
2. each picture gets one correction factor, so that it fits the others;
3. every pixel up to 5 m away becomes a point at the camera's position;
4. a point stays when at least 3 other pictures agree and fewer than half of them look through it.

The settings were chosen on 404 pictures that are in neither the training nor the test.

## Tried and dropped
- Correcting the factor of a picture by the height of the floor in it: no connection (correlation -0.03).
- Leaving out pixels at edges: no better.
- Correcting the positions without looking at the side a surface was seen from: front and back of a thin rack were laid on top of each other, and half of the hall was 0.4 m off.

## Consequences
- The same program joins measured depth (`--source sensor`). On a robot with a depth camera that is the better hall; the network matters where there is only colour.
- PyTorch stays outside ROS, in a Python of its own; the network's files are not in the repository.
- The result is only as good as the positions, see the numbers in [2D pictures to 3D](../features/2d-to-3d.md).
- **A new hall or a real camera needs new pictures and new training.** Nothing here shows that it works there.
