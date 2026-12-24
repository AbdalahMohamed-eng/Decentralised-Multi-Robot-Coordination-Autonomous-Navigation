# ADR 0006: One camera in front, on a short mast, steers and takes the pictures

Status: accepted for `--pictures` (2026-12-23). Supersedes point 2 of [ADR 0005](0005-picture-cameras-and-picture-round.md) (two side cameras).

## Context
The owner's robot has **one** camera, in front. The pictures for the 2D-to-3D model must come from that camera, and its depth may later come from the model. At the usual
place, 0.12 m above the floor and level, it sees a rack 2 m away only up to 1.3 m.

## Options
| Option | For | Against |
|---|---|---|
| leave it at 0.12 m, level | nothing changes | upper shelves are missing |
| two extra side cameras (ADR 0005) | most sides in the shortest time | the robot has one camera |
| **one camera, 0.35 m high, 15 degrees up** | one camera for everything; sees a rack 2 m away up to 2.4 m, 4 m away to the top | close to the robot it misses low things |
| the same, turned upright | sees higher | only 61 degrees wide: too narrow to steer by |

## Decision
Profile `rgbd_mast` in `config/sensors.yaml`; `./langrobot explore --pictures` uses it. The profile `rgbd` stays as it was, so the earlier camera runs can be repeated.
- The scan for steering is calculated for the tilted view: for every direction and picture row the pixel that looks there (`depthscan._scan_tilted`). A level camera
  gives the same scan as before.
- What the camera cannot see stays "unknown"; it is never taken for free.

## Consequences
- Offline mission (PLANNED, 7 robots, factory): 96 % of the possible surfaces finished in 666 s, 838 m, no contact. Without the picture round 48 %. With position errors of
  10 cm and 5 % refused goals 93 % in 774 s. Two side cameras: 98 % in 580 s.
- Closer than 0.9 m it does not see what is lower than 0.10 m. There only the ultrasonic sensors help. Nothing in the factory is lower than 0.9 m; a real hall is different.
- The aisles between the racks are 1.8 m wide. From their middle the camera sees the shelves well up to about 2.5 m, higher ones only from the wide aisle and the ends.
- The mast has no body in the simulation. On the robot it must be stiff, and its height and angle must be measured.
