# Documentation

| Question | Document |
|---|---|
| How do I install it? | [install.md](install.md) |
| How do I use it? | [features/terminal.md](features/terminal.md) |
| What is in each branch, and how do I start it? | [branches/](branches/README.md) |
| How is the whole system built? | [system-design.md](system-design.md) |
| Which worlds are there? | [worlds.md](worlds.md) |
| What does each node do, on which topics, with which settings? | [reference/nodes.md](reference/nodes.md), [ROS_TOPICS.md](ROS_TOPICS.md) |
| How do I test it, and what counts as proof? | [features/testing.md](features/testing.md) |
| Which decisions were made, and why? | [adr/](adr) |
| How should seven robots explore together, and what was wrong in the code? | [research/team-exploration-2026-12-25/report.md](research/team-exploration-2026-12-25/report.md), with its notes and the code audit |
| Every result with its evidence | [TEST_RESULTS.md](TEST_RESULTS.md) (kept as written at the time; folder names in it are the old ones) |

## Features

- [Sector division](features/sector-division.md): the team divides a hall and maps it
- [Pictures](features/pictures.md): colour pictures for a 2D-to-3D model, as few as needed
- [2D pictures to 3D](features/2d-to-3d.md): a neural network and the camera positions make a 3D model of the hall
- [The models behind the 3D hall](features/models.md): the network, its training and its errors, and the geometry programs
- [Direction choice](features/direction-choice.md): the leader decides between a vertical and a horizontal division
- [Map merging](features/map-merging.md): one map from seven
- [Formations](features/formations.md): scattered robots drive into a shape
- [Leader and followers](features/leader-followers.md): followers without LiDAR
- [Physical robots](hardware/LANGROBOT_REAL_ROBOT_READINESS.md): what is still missing
- [The camera on a real robot](hardware/CAMERA.md): mount, check, start, 3D

## Detailed documents

Formations: [catalogue](formations/FORMATION_CATALOG.md), [feasibility](formations/FORMATION_FEASIBILITY.md),
[transitions](formations/FORMATION_TRANSITIONS.md), [limits](formations/KNOWN_LIMITATIONS.md), [assembly design](formation/DESIGN.md),
[assembly runs](formation/GAZEBO_RUNS.md). Leader and followers: [architecture](LEADER_FOLLOWER_ARCHITECTURE.md),
[simulation guide](SIMULATION_GUIDE.md). Literature: [related work](research/RELATED_WORK.md). Scores: [METRICS.md](../src/langrobot_mapscale/METRICS.md).
