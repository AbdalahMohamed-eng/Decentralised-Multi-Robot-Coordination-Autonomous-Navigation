# Branch `feature/2d-to-3d`

One to seven robots take photos of a hall while they map it, and the photos become a 3D model of the hall. The branch builds on
[`feature/depth-camera`](depth-camera.md) and also holds the camera of the real robot (Intel RealSense D455).

![3D model of the factory from 499 photos](../images/factory_3d_fast3.jpg)

*Run `n7_fast3`: seven robots, 565 s of simulated time, 499 photos, depth camera with the errors of a real one.*

## How it works

1. **Take photos.** The robots map the hall first. Then they drive to walls, racks and machines that were not photographed from enough sides. A robot saves a photo only
   when it shows something that is still missing.
2. **Distances.** A neural network (Depth Anything V2 Small, trained further with our photos) says how far away every pixel is. A depth camera can do the same without a network.
3. **Join.** The program corrects the positions of the cameras, lays all photos on top of each other and removes points that other photos contradict.

The models behind steps 2 and 3, how the network was trained and how to use it later: **[The models behind the 3D hall](../features/models.md)**.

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
./langrobot to-3d my_photos
```

The same with the network, from the colour photos alone:

```bash
./langrobot to-3d my_photos --source model
```

**The network is not in this repository.** It needs 2 GB of software and our trained numbers (`weights.pt`, 100 MB): see
[Set up the network](../features/2d-to-3d.md#set-up-the-network-on-another-computer).

## Results

**The newest version** (`n7_fast3`, GAZEBO-EXECUTED on 2026-12-25, one run, seven robots with the camera of the real robot, start as a wedge, factory): 565 s, 9 of 9 checks, 99.86 % of the
floor mapped, 499 photos, no collision, one near-collision. Of the 3D model 99 % are right and 95 % of the hall is found. Not yet checked in RViz by the owner. Still open: 31 % of the floor was
driven through by two or more robots, and the last 53 s after the photo round brought nothing. Numbers: [TEST_RESULTS.md](../TEST_RESULTS.md), section 5bz.

The table holds the older runs with every photo saved: GAZEBO-EXECUTED on 2026-12-24, seven robots, two runs in the factory (one near-collision) and one in the warehouse (four), 9 of 9 checks
each, no collisions. Not yet checked in RViz by the owner.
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

## Everything in this branch

The branch contains all of [`feature/depth-camera`](depth-camera.md) (mapping with a camera instead of a LiDAR, sector division, formations, the command `./langrobot`). On top of it:

### Taking photos

| Part | What it does | Where |
|---|---|---|
| Photo recorder | one program per robot: saves photo, depth and position; brings the picture of a real lens into one common shape; stops before the disk is full | `scripts/picture_recorder.py`, `pictures.py`, `calibration.py` |
| Photo rule | which surface still needs a photo, and is this photo worth saving? | `views.py` |
| View planner | from the merged map: which places show what is missing? | `scripts/view_planner.py` |
| Picture round | the allocator gives these places to robots that have nothing left to explore, and ends the round | `scripts/allocator.py`, `alloc.py` |
| Data set | after the run: positions, masks of other robots, true depth, lists for training and test, checks | `eval/pictures_dataset.py` |

### From photos to 3D

| Part | What it does | Where (`src/langrobot_depth3d`) |
|---|---|---|
| Network | distance of every pixel from one photo | `network.py` |
| Training and test | trains the network further, measures it on photos it never saw | `train.py`, `dataset.py`, `evaluate.py` |
| Position correction | moves the robots' ways until the walls that several robots saw lie on top of each other | `places.py` |
| Choice | which photos are enough to show everything | `choose.py` |
| Joining | many photos become one cloud of points | `cloud.py` |
| Command | `./langrobot to-3d` | `convert.py` |

### Driving with a front camera

| Part | What it does | Where |
|---|---|---|
| Camera on a mast | one camera steers and takes the photos, 35 cm high, 15 degrees up | `config/sensors.yaml` (`rgbd_mast`, `d455_mast`) |
| Reverse gear | a robot that cannot turn on the spot drives out of dead ends backwards | `legs.py`, `scripts/explorer.py` |
| Direction and place | wheels, gyro and the walls in view | `wallheading.py`, `wallplace.py`, `scripts/wheel_gyro_odometry.py` |
| Errors of a real camera | the simulated depth gets the noise, holes and edges of a D455 | `camera_noise.py`, `scripts/depth_scan.py` |

### For the real robot

| Part | What it does | Where |
|---|---|---|
| Intel RealSense D455 | profile with the numbers of its data sheet | `config/sensors.yaml` |
| Camera driver | start options for the topics of the driver: `camera_info`, `depth_topic`, `color_topic`, `color_depth_topic` | `launch/mapscale.launch.py` |
| Check before driving | measures height, tilt and roll of the mounted camera from the floor it sees | `eval/camera_check.py`, guide [CAMERA.md](../hardware/CAMERA.md) |
| Seven robots on one computer | fewer network participants, settings for the messages | `scripts/static_frames.py`, `config/dds_one_computer.xml` |

### New settings of the launch file

| Setting | Standard | Meaning |
|---|---|---|
| `pictures` | false | take photos |
| `picture_rule` | all | `all`: every photo taken in passing, the few that are enough are chosen after the drive; `needed`: the robot decides on the spot |
| `picture_sides` | one_side | what a surface needs: see [Pictures](../features/pictures.md) |
| `picture_step_m`, `picture_turn_deg` | 0.3, 15 | how often a robot looks at its camera picture |
| `picture_depth` | auto | save the depth beside every photo; auto: only in the simulation |
| `view_round`, `view_time_s` | true, 900 | drive to missing places after the exploration, at most so many seconds |
| `view_per_m`, `view_slow_s` | 0.75, 30 | a place must be worth its way; the mission ends when it becomes slow |
| `wall_heading`, `wall_place` | true | walls correct the direction and the place |
| `camera_noise` | false | errors of a real depth camera in the simulation |
| `nav_reverse` | auto | allow driving backwards |

`./langrobot explore` sets them for you. The number of robots, the formation, its distance, the hall and the camera are options of the command:

```bash
./langrobot explore --robots 5 --formation column --distance 1.0 --world warehouse --sensor d455 --pictures
```

### Tests and decisions

- Offline tests (no simulator): 54 for the 3D part, over 100 for photos, cameras and driving. Start all with `./langrobot test`.
- Every run with its numbers, also the failed ones: [TEST_RESULTS](../TEST_RESULTS.md), sections 5bl to 5bx.
- Why it is built this way: ADR [0005](../adr/0005-picture-cameras-and-picture-round.md) photos and picture round, [0006](../adr/0006-one-front-camera-on-a-mast.md) one camera on a mast,
  [0007](../adr/0007-reverse-gear-for-camera-robots.md) reverse gear, [0008](../adr/0008-depth-from-single-pictures-then-joining.md) depth from single photos,
  [0009](../adr/0009-fewer-pictures-and-no-areas-for-the-picture-round.md) fewer photos, [0010](../adr/0010-positions-from-walls-and-shorter-missions.md) positions from walls, shorter missions,
  [0011](../adr/0011-the-team-measures-the-wall-direction-together.md) the direction of the map.

## Limits

- Everything is simulation. No real camera has been used yet.
- The network was trained in one hall. In another one it loses shelves and other thin things.
- The robots do not use the 3D model for driving.
- Positions are wrong by some centimetres to a few decimetres; the joining repairs most of it afterwards, not all.
Guides: [photos](../features/pictures.md), [2D to 3D](../features/2d-to-3d.md), [the models](../features/models.md), [the camera on a real robot](../hardware/CAMERA.md).
