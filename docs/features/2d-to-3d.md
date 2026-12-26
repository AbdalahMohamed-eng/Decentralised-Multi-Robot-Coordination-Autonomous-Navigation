# From 2D pictures to a 3D hall

A neural network looks at one colour picture and says how far away every pixel is. With the camera's position, many pictures become one 3D model of the hall. The pictures come from a
[run with pictures](pictures.md).

> **State: offline.** Pictures from Gazebo only: trained once on one run, tested on two runs in the same hall. The robots do not use it for driving. It was never tried with a real camera; for that see
> [The camera on a real robot](../hardware/CAMERA.md).

![3D model of the factory from 3414 photos, distances from the network](../images/factory_3d_from_photos.jpg)

*Run `n7_pictures_real2`, distances from the network. The gap at the front right: no robot took photos there.*

## Use

```bash
./langrobot to-3d my_photos
```

This uses the distances that the depth camera measured (the standard since 2026-12-26: it is the exact source). The neural network, with the colour photos alone, is the way for robots without a depth camera:

```bash
./langrobot to-3d my_photos --source model
```

The run is given by its name (in the folder `runs`) or by its folder. The result is in `<run>/hall_3d/`:

| File | Content |
|---|---|
| `hall.ply` | the hall as coloured points; opens in MeshLab, CloudCompare or Blender |
| `hall.png` | a picture of it from above |
| `photos.txt` | the photos that were used |
| `report.json` | settings, version of the network and, for a run of the simulation, how exact it is |

| Option | Meaning |
|---|---|
| `--source model` | use the neural network and the colour photos alone, not the depth camera |
| `--every 4` | only every fourth picture: faster, less complete |
| `--map off` | network: do not use the 2D map of the run. Without this option the map corrects the distances when `collective_map.yaml` is in the run folder |

### Which photos are used

The robots keep every photo they take in passing, about 1000 in a mission. The program first chooses the few that are enough (`choose.py`):

1. The hall is cut into cubes of 25 cm. From the measured depth it knows which cubes every photo shows, also high up on the walls.
2. A cube counts when at least two photos show it. What only one shows is often an error of the depth.
3. It takes the photo that adds the most cubes, then the next one, until no photo adds 6 cubes any more. So nothing larger than that is left out, wherever it is.

It needs only the depth and the places the robots believed in, so it works the same on real robots; there the depth must be saved (`picture_depth:=true`). For runs in which the robots chose on the spot, all their
photos are used. The converter can be told what to do with `--photos chosen` or `--photos all` (see "To repeat it" below).

OFFLINE, recorded photos of `n7_pictures_real2` (Gazebo) with the errors of a real camera, against the whole hall:

| Photos | Right | Found | Walls between 3.5 and 5 m found |
|---|---|---|---|
| 300, chosen on the spot by the old rule | 97.3 % | 95.0 % | 82 % |
| **340, chosen after the drive from 3414** | **94.7 %** | **98.5 %** | **98 %** |
| only the first 300 s of the drive, all 1053 | 99.2 % | 78.4 % | 27 % |
| only the first 300 s, 227 chosen from them | 96.5 % | 91.7 % | 83 % |

More photos are not better: with 1000 and more the program has to take fewer points of each, or they would not fit into the memory. A few points are less exact than before (94.7 instead of 97.3 %),
because photos from farther away show the high walls. In a mission of 300 s the choice takes about 160 photos in the factory and 115 in the warehouse (offline).

**With the 2D map** (`upright.py`, 2026-12-25). The network knows the floor well and the things on it badly. The map says where they stand, and they stand upright: every pixel above
the floor goes to the nearest thing on the map in its direction, or gets no distance. 251 pictures of `n7_ware2`, right / found within 10 cm: 69 / 54 % -> 78.5 / 79 %. The network is
no replacement for the depth camera (98 / 97 %), and the map itself comes from the depth camera or a LiDAR. Not tried in the factory. Things that hang are missing.

**High walls.** From measured depth, what is higher than 2 m is used up to 7 m away, the rest up to 5 m (`far_m`, `low_far_m`, `high_m`).

The distances of every picture are kept, so a second time is faster. On the laptop 4400 pictures, all used, take about 15 minutes with `--source sensor` and 45 minutes with the network.

## How it works

```mermaid
flowchart LR
  P[colour picture] --> N[neural network<br/>distance of every pixel] --> S[pictures correct<br/>each other's scale]
  T[position of the camera] --> M[lay on top of each other<br/>what several robots saw] --> S --> C[drop points that other<br/>pictures contradict] --> H[(3D hall)]
```

1. **The network** gives metres for every pixel of one picture.
2. **Positions.** A robot is never exactly where it believes to be. The program moves pieces of 2.5 m of every robot's way until walls and machines that several robots saw lie on top
   of each other. It uses the depth of the depth camera for this, if it was saved with the pictures, otherwise the network's.
3. **Scale.** It may take a whole picture for a few percent nearer or farther than it is. Each picture gets one factor, so that it fits the others.
4. **Check.** A point stays when at least three other pictures see it at the same place and fewer than half of them look through it.
5. Points are collected in cubes of 5 cm, as fine as the floor map.

### The network

| | |
|---|---|
| Task | monocular metric depth estimation: one picture in, metres out |
| Network | Depth Anything V2 Small, indoor, 24.8 million numbers. **Not our invention**; we trained it further |
| Encoder | DINOv2, a vision transformer with 12 layers; the picture is cut into 360 squares of 14 x 14 pixels |
| Decoder | DPT head: joins the results of layers 3, 6, 9 and 12 into a full picture |
| What learned | the decoder and the last 4 encoder layers, about 40 % of the numbers |
| Loss | SILog, lambda 0.5: it counts the error relative to the distance |

All details, the training and the sources: [The models behind the 3D hall](models.md). Why this one: [ADR 0008](../adr/0008-depth-from-single-pictures-then-joining.md).

![Photo, true distance, network before and after training](../images/photo_to_distance.jpg)

*Three photos of the test part. Red is near, blue is far, black has no measured distance.*

## How good is it?

Pictures of `n7_pictures_front5`, all from the simulation:

| | Number | Taken where |
|---|---|---|
| Training | 1910 | camera at x below 22.5 m (the hall is 30 m long) |
| Check during training | 120 | the same part |
| Choice of the settings for joining | 404 | the strip between the two parts |
| **Test** | 632 | camera at x above 24 m: no training picture was taken there |

**One picture** (test, 2026-12-24, 150 minutes of training on the laptop's processor):

| | Before training | After |
|---|---|---|
| Mean error of the distance | 176 % | **9.5 %** |
| Typical error to an obstacle | 2.39 m | **0.11 m** |
| One obstacle direction in ten is worse than | 3.74 m | 0.40 m |
| Time per picture | 0.17 s | 0.17 s |

The same network on a new run (`n7_pictures_real1`, 880 pictures from the same untrained part of the hall): mean error 9.2 %, typical error closer than 3 m 0.06 m.
On a second new run (`n7_pictures_real2`, 683 pictures): 10.0 % and 0.07 m.

**The hall joined from the test pictures** of `n7_pictures_real1`, only the 880 from the untrained part:

| Distances from | Places of the cameras | Right | Found | Both together |
|---|---|---|---|---|
| **network** | **corrected with the measured depth** (standard) | **67 %** | **82 %** | **74 %** |
| network | the same, but the depth has the errors of a real camera | 67 % | 82 % | 74 % |
| network | corrected with the network alone, no depth camera needed | 69 % | 82 % | 75 % |
| network | as the robots believed | 64 % | 77 % | 70 % |
| depth camera with the errors of a real one | corrected with the measured depth | 95 % | 94 % | 95 % |
| depth camera without errors | corrected with the measured depth | 100 % | 95 % | 97 % |

**The floor far away.** The camera is 0.35 m above the floor and looks almost along it: 4.5 m away two rows of pixels are 17 cm apart on the ground. Between two rows the program fills the floor
where the row in the middle was measured too and confirms a flat surface (`fill_m`); at an edge nothing is filled. Thin floor cells in `n7_fast3`: 8 instead of 51 of 7122, with the same photos.

On `n7_pictures_real2` (683 pictures) the same two standard ways give: network 67 % right, 77 % found; depth camera with the errors of a real one 97 % right, 92 % found.

Nine of ten points of the network lie at most 20 cm from the true hall. The correction brings the error of the camera places from 0.13 m to 0.06 m; 0.01 m when the
hall as a whole may be shifted, which nobody can know without a fixed point.

**The whole hall**, all 4400 pictures: with the depth camera 99.7 % right and 98 % found, with the network 79 % right and 94 % found. The network had learned three quarters of
this hall, so the second pair of numbers is too good for a new hall. `n7_pictures_real2`, all 3414 pictures, network: 82 % right and 93 % found, with the same caution; one
piece of wall behind the last rack is missing, no robot took pictures there.

With the depth camera and the errors of a real one, all 3414 pictures of `n7_pictures_real2` give 97 % right and 97 % found (2026-12-24, with the correction that finds the error of every
camera; 79 and 78 % before it).

**Only 499 pictures** (`n7_fast3`, seven robots in 565 s, depth camera with the errors of a real one, GAZEBO-EXECUTED on 2026-12-25, one run): **99 % right and 95 % found**.

![Factory in 3D from 499 pictures](../images/factory_3d_fast3.jpg)

**Only 265 pictures** (`n7_fact_dc3`, seven robots in 385 s, same camera errors, GAZEBO-EXECUTED on 2026-12-26, one run): 98 % right and 96 % found. With the same converter the 499 pictures above give 96 and
98 %. What is missing is high up: of the walls between 3.5 and 5 m 85 % are found instead of 95 % ([TEST_RESULTS.md](../TEST_RESULTS.md), section 5ck).

**Every photo kept, 284 of 1190 chosen after the drive** (`n7_fact_dc4`, seven robots in 312 s, same camera errors, GAZEBO-EXECUTED on 2026-12-26, one run): 97 % right and 98 % found, 94 % of the walls between 3.5 and 5 m,
no hole in the floor. With 191 photos (`choose: min_gain: 20` in `depth3d.yaml`): 98 % right, 97 % found, 89 % of the high walls ([TEST_RESULTS.md](../TEST_RESULTS.md), section 5cn).

![Factory in 3D from 265 pictures](../images/factory_3d_dc3.jpg)

In the run before it (`n7_fast2`, 453 pictures: 93 % right, 91 % found) no robot had driven behind the last rack, and 4 m of the wall were missing
([TEST_RESULTS.md](../TEST_RESULTS.md), sections 5by and 5bz):

![Right wall of the factory: n7_fast2 above, n7_fast3 below](../images/right_wall_before_after.jpg)

**A hall the network has never seen** (warehouse, `n7_pictures_ware1`, all 1329 pictures):

![Warehouse in 3D: depth camera above, network below](../images/warehouse_3d_both.jpg)

| Distances from | Right | Found |
|---|---|---|
| depth camera with the errors of a real one | 86 % | 90 % |
| network | 59 % | 73 % |

One picture is 18 % wrong on average, twice as much as in the factory. Walls, gates and floor are good, the shelves with their barrels are mostly lost. When the hall as a whole may be
shifted, the depth camera reaches 100 % right and 96 % found.

To repeat it, with `--source`, `--places` and `--camera-errors` as in the table (every result folder holds a `report.json` with the settings and the commit):

```bash
PYTHONPATH=src/langrobot_depth3d:src/langrobot_mapscale ~/LangRobot_2d3d/env/bin/python -m langrobot_depth3d.convert <run folder> --list test
```

"Right": points of the result that lie at most 10 cm from the true hall. "Found": points of the true hall that have a result at most 10 cm away.

**The value of the check during training (2.3 %) is not the result.** Those pictures come from the part of the hall the network learned.

## Train with your own pictures

The network has to see the kind of hall and the camera it will be used with. You need pictures with depth: from the simulation always, from a real robot with
`picture_depth:=true`.

```bash
PYTHONPATH=src/langrobot_depth3d:src/langrobot_mapscale ~/LangRobot_2d3d/env/bin/python -m langrobot_depth3d.train ~/first_real_run --hours 2.5 --out ~/LangRobot_2d3d/weights_real.pt
```

Then write the new file into `src/langrobot_depth3d/config/depth3d.yaml` (`weights`). To judge it, take pictures in **another** hall or another part of it and never train with them:

```bash
PYTHONPATH=src/langrobot_depth3d:src/langrobot_mapscale ~/LangRobot_2d3d/env/bin/python -m langrobot_depth3d.evaluate ~/second_real_run --list all --out ~/second_real_run/network.json
```

Keep the laptop on its charger, and start no simulation at the same time: both need the whole processor.

## Set up the network on another computer

It lives outside this repository (2 GB), in a Python of its own. ROS stays as it is.

```bash
python3 -m venv ~/LangRobot_2d3d/env
```

```bash
~/LangRobot_2d3d/env/bin/pip install torch==2.14.1 --index-url https://download.pytorch.org/whl/cpu
```

```bash
~/LangRobot_2d3d/env/bin/pip install transformers==5.20.2 opencv-python-headless==5.1.0.95 scipy==1.15.3 pyyaml==6.0.5
```

Then put two things into `~/LangRobot_2d3d`: the folder `model` with the files of `depth-anything/Depth-Anything-V2-Metric-Indoor-Small-hf` from Hugging Face, and our trained
numbers, `weights.pt` (100 MB, sha256 begins with `14a71750cd20`). **`weights.pt` exists only on the laptop where it was trained: keep a copy.**

## Limits

- **Not for driving.** The robots keep the depth camera and the ultrasonic sensors.
- Trained in one hall. In another one it is twice as wrong until it has seen pictures of it; the same must be expected of the real camera.
- Racks, the robot cage and other thin parts are blurred. Glass and mirrors do not exist in the simulation.
- The result is only as good as the positions of the robots.
- With a depth camera on the robot, `--source sensor` gives the better hall. The network matters for robots that have only a colour camera.
