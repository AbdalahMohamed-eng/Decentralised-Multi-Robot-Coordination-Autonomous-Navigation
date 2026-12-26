# The models behind the 3D hall

This page explains every model in this feature: what it does, where it comes from, how it was trained, how good it is and how to use it later.
How to run it: [2D to 3D](2d-to-3d.md). How the photos are taken: [Pictures](pictures.md).

> **State: offline.** The photos come from Gazebo, the models ran after the missions. No real camera has been used yet.

## In one minute

"Model" means two things here:

| | Is it a neural network? | Who made it? | Where is it? |
|---|---|---|---|
| **Depth network**: one colour photo in, a distance for every pixel out | yes | Depth Anything V2 Small, published by its authors. **We trained it further with our photos** | the file `weights.pt` on your computer |
| **Geometry programs**: camera, positions, joining the photos, choosing photos | no, plain mathematics | written for this project | this repository |

- The network runs on your own computer, without internet and without an account. It is a file, not a service.
- You can use it later, copy it to a robot and train it further with real photos.
- A robot with a depth camera does **not need** the network: the camera measures the distances, and it does so better.

```mermaid
flowchart LR
  A[colour photo] --> N[depth network]
  D[depth camera] --> S{distances}
  N --> S
  S --> J[joining]
  P[positions of the robots] --> K[position correction] --> J
  J --> H[(3D hall)]
```

## 1. The depth network

### What it does

It looks at **one** colour photo and gives the distance of every pixel in metres. A person does the same with one eye closed: a door that looks small is far away, a floor that comes nearer
is at the bottom of the picture. The network has learned such signs from millions of photos. The name of the task is *monocular metric depth estimation*.

### How it is built

| Part | What it does | Numbers in it |
|---|---|---|
| Input | the photo, made smaller to 336 x 210 pixels, cut into 24 x 15 = 360 squares of 14 pixels | |
| Encoder: DINOv2, a *vision transformer* | 12 layers. In every layer each square looks at all others (6 attention heads, 384 values per square) | 22,056,576 |
| Neck: DPT | takes the results of layers 3, 6, 9 and 12 and builds a picture from coarse to fine | 2,700,768 |
| Head | turns it into one value per pixel, 0 to 20 m | 27,745 |
| **Together** | | **24,785,089** |

### Where it comes from

- `depth-anything/Depth-Anything-V2-Metric-Indoor-Small-hf` on Hugging Face. Its card says that it was fine-tuned for indoor distances with Hypersim, a collection of computer-made rooms.
- The base network learned from about 600,000 computer-made pictures with exact distances and 62 million real photos without them.
- There are bigger sisters (97.5 and 335.3 million numbers). We took the small one: it needs 0.17 s per photo on the laptop's processor.
- The authors publish the small network under Apache-2.0. The page of the metric version names no licence: **ask or check before you use it in a product.**

### Why we trained it further

The published network does not know our camera or a factory. On the test photos every distance came out **2.7 times too long**. Not only the scale was wrong:

| Mean error of the distance, lower is better | Factory, part it never saw (632 photos) | Warehouse, a hall it never saw (419 photos) |
|---|---|---|
| published network, as it is | 176 % | 100 % |
| published, corrected by one factor for all photos | 31 % | 34 % |
| published, best possible factor for every single photo | 19 % | 19 % |
| **trained further by us, as it is** | **9.5 %** | **18 %** |
| trained further, best factor for every photo | 7.4 % | 15 % |

So the training gave real knowledge about these halls, not just a better scale. In a new hall about half of the gain is left.

### How it was trained

| | |
|---|---|
| Photos | 1910 for training, 120 to check during the training, 632 for the test; from run `n7_pictures_front5`. The test photos come from a part of the hall that is in no training photo |
| True distances | the simulated depth camera beside every photo |
| What learns | neck, head and the last 4 of 12 encoder layers: 9,830,209 numbers, 40 %. The early layers know edges and shapes already; with few photos they would only forget |
| Loss | SILog, lambda 0.5: counts the error relative to the distance, 10 cm at 1 m weighs as much as 1 m at 10 m |
| Steps | AdamW, 4 photos at a time, step size 0.0001 for neck and head, 0.00001 for the encoder, growing over the first 100 steps and then falling to 5 % |
| Changes to the photos | brightness, contrast, colour, blur, noise, mirror image: so it does not learn one lamp by heart |
| Pixels that count | up to 10 m |
| Time | 15 rounds, 150 minutes on a laptop processor (Intel i5-1135G7, no graphics card) |

![Error during the training](../images/training_curve.png)

The gap between the two lines is why the test matters: on photos from the part it learned the network looks four times better than it is.

The training stopped once in round 12 because the battery was empty. It went on from the saved round 11, with a new optimiser.

### Where it is wrong

Median error by distance. "Too far" and "too near" say in which direction.

| Distance | Factory (test) | Warehouse |
|---|---|---|
| below 1 m | 22 %, too far | 38 %, too far |
| 1 to 5 m | 3 % | 7 to 9 % |
| 5 to 6 m | 4 % | 13 %, too near |
| 6 to 8 m | 3 % | 24 %, too near |
| 8 to 10 m | 3 % | 36 %, too near |

- **It is most wrong where a robot needs it most: closer than 1 m.** That is one reason why it must not steer.
- In a hall it does not know it guesses far things too near. The program therefore uses only points up to 5 m.
- Thin things (shelf posts, cage bars) are blurred into the background.

## 2. The model of the camera

The camera is an **Intel RealSense D455**: colour and depth in one housing, 87 degrees wide, on a mast 35 cm above the floor, tilted 15 degrees up.

| Model | What it says | File |
|---|---|---|
| Lens | which direction belongs to which pixel, with the bending of the lens; every photo is brought into one common shape | `calibration.py` |
| Errors of the depth | a stereo camera measures by comparing two pictures, so the error grows with the square of the distance: `z² x 0.1 px / (f x 0.095 m)`, 0.9 % at 4 m. Plus up to 1 % wrong scale per camera, 2 % holes, wrong edges, nothing closer than 0.35 m | `camera_noise.py` |

The error values are **estimates from the data sheet and the geometry, not measured on your camera**. Measure them when you have it: [CAMERA.md](../hardware/CAMERA.md).

## 3. The models of the position

A photo is only useful when you know where it was taken. Without a laser scanner a robot counts its wheels and drifts 0.3 to 0.4 m in a mission.

| When | Model | File |
|---|---|---|
| while driving: direction | walls in a hall stand at right angles, so every wall in view shows the direction | `wallheading.py` |
| while driving: place | the first look at a wall stores it; every later look, also by another robot, measures how far the robot has drifted. A Kalman filter weighs both | `wallplace.py` |
| after the mission | the way of every robot is cut into pieces of 2.5 m. They are moved until the walls that several robots saw lie on top of each other (least squares). Each camera gets a scale factor of its own | `places.py` |

## 4. The model that joins the photos

`cloud.py`. Every pixel becomes a point in the hall. Then:

1. With the network, every photo gets one factor so that it fits the others. Depth camera: not needed.
2. A point stays only when enough other photos see it at the same place, and when few of them look through it.
3. The points are collected in cubes of 5 cm.

## 5. The rule that chooses the photos

`views.py`. The robots cut all walls and objects on the map into pieces of 25 cm and the open floor into squares of 1 m. The rule `one_side`:

- a wall piece needs 2 photos from any side, a floor square needs 1;
- a photo is saved only when it helps at least 3 pieces;
- a robot drives to a place only when that is worth the way;
- an aisle that is too narrow to stop and turn in is driven through once.

The reasons and the numbers: [ADR 0010](../adr/0010-positions-from-walls-and-shorter-missions.md).

## Use the network later

**Turn a recorded run into a 3D hall:**

```bash
./langrobot to-3d my_photos --source model
```

**In your own Python program**, started with `PYTHONPATH=src/langrobot_depth3d:src/langrobot_mapscale ~/LangRobot_2d3d/env/bin/python`. `rgb` is a colour picture as
an array of height x width x 3, `metres` an array of height x width:

```python
import os
from langrobot_depth3d.network import DepthNetwork
folder = os.path.expanduser('~/LangRobot_2d3d/')
network = DepthNetwork(folder + 'model', folder + 'weights.pt', (336, 210))
metres = network(rgb)
```

**Train it further with photos of the real robot:** [Train with your own pictures](2d-to-3d.md#train-with-your-own-pictures).

**Keep a copy of `weights.pt`** (100 MB, sha256 begins with `14a71750cd20`). It is not on GitHub and exists only on the laptop where it was trained.

## What we did and what we did not do

- We did **not invent** the network and did not train it from zero. In a report say: "Depth Anything V2 Small, fine-tuned on our own simulated photos".
- Our own work: the photos, the training and its test, the camera error model, both position corrections, the joining, the photo rule, and the measurements on this page.

## Sources

- L. Yang et al., *Depth Anything V2*, 2024, [arXiv:2406.09414](https://arxiv.org/abs/2406.09414)
- L. Yang et al., *Depth Anything*, 2024, [arXiv:2401.10891](https://arxiv.org/abs/2401.10891)
- M. Oquab et al., *DINOv2*, 2023, [arXiv:2304.07193](https://arxiv.org/abs/2304.07193)
- R. Ranftl, A. Bochkovskiy, V. Koltun, *Vision Transformers for Dense Prediction* (DPT), 2021, [arXiv:2103.13413](https://arxiv.org/abs/2103.13413)
- D. Eigen, C. Puhrsch, R. Fergus, *Depth Map Prediction from a Single Image* (SILog loss), 2014, [arXiv:1406.2283](https://arxiv.org/abs/1406.2283)
- M. Roberts et al., *Hypersim*, 2020, [arXiv:2011.02523](https://arxiv.org/abs/2011.02523)
