# Branch `feature/2d-to-3d`

One to seven robots take photos of a hall while they map it, and the photos become a 3D model of the hall. The branch builds on
[`feature/depth-camera`](depth-camera.md) and also holds the camera of the real robot (Intel RealSense D455).

![3D model of the factory from 3414 photos](../images/factory_3d_from_photos.jpg)

## How it works

1. **Take photos.** The robots map the hall first. Then they drive to walls, racks and machines that were not photographed from enough sides. A robot saves a photo only
   when it shows something that is still missing.
2. **Distances.** A neural network (Depth Anything V2 Small, trained further with our photos) says how far away every pixel is. A depth camera can do the same without a network.
3. **Join.** The program corrects the positions of the cameras, lays all photos on top of each other and removes points that other photos contradict.

| Part | Where |
|---|---|
| which surfaces need a photo, which photo is worth saving | `src/langrobot_mapscale/langrobot_mapscale/views.py`, `pictures.py` |
| saving photos during a run (each robot) | `src/langrobot_mapscale/scripts/picture_recorder.py` |
| network, training, joining, scoring | `src/langrobot_depth3d` |
| start and stop of the camera programs on a real robot | `src/langrobot_mapscale/launch`, guide [CAMERA.md](../hardware/CAMERA.md) |

## Build and run

```bash
./install.sh
```

Seven robots take photos in the factory:

```bash
./langrobot explore --robots 7 --sensor rgbd --pictures --world factory --name my_photos
```

Make the 3D model with the distances of the depth camera; this needs nothing else:

```bash
./langrobot to-3d my_photos --source sensor
```

The same with the network:

```bash
./langrobot to-3d my_photos
```

**The network is not in this repository.** It needs 2 GB of software and our trained numbers (`weights.pt`, 100 MB): see
[Set up the network](../features/2d-to-3d.md#set-up-the-network-on-another-computer).

## Results

Photos: GAZEBO-EXECUTED on 2026-12-24, seven robots, two runs in the factory (one near-collision) and one in the warehouse (four), 9 of 9 checks each, no collisions. Not yet checked in RViz by the owner.
The 3D models were calculated afterwards from these photos. "Right": the point is at most 10 cm from the true hall. "Found": this much of the hall has a point at most 10 cm away.

| Photos | Distances from | Right | Found |
|---|---|---|---|
| second run, all 3414 | network; it had learned most of this hall | 82 % | 93 % |
| second run, all 3414 | depth camera with the errors of a real one | 97 % | 97 % |
| second run, 683 from a part it had not learned | network | 67 % | 77 % |
| the same 683 | depth camera with the errors of a real one | 97 % | 92 % |
| warehouse, all 1329 | depth camera with the errors of a real one | 86 % | 90 % |
| warehouse, all 1329, a hall it has never seen | network | 59 % | 73 % |

So the depth camera is the better source on the real robot. The network matters for robots that have only a colour camera.

## Limits

- Everything is simulation. No real camera has been used yet.
- The network was trained in one hall. In another one it loses shelves and other thin things.
- The warehouse run is the only one with the rule for fewer photos. It had no collision, but 4 near-collisions, and its last part was slow ([TEST_RESULTS](../TEST_RESULTS.md), 5bw).
- The robots do not use the 3D model for driving.

Guides: [photos](../features/pictures.md), [2D to 3D](../features/2d-to-3d.md), [the camera on a real robot](../hardware/CAMERA.md). Decisions: ADR
[0005](../adr/0005-picture-cameras-and-picture-round.md) to [0009](../adr/0009-fewer-pictures-and-no-areas-for-the-picture-round.md).
