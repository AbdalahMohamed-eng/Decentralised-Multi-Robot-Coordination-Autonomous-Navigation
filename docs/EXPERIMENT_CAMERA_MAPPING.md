# Experiment: camera (RGB-D) mapping replaces LiDAR, 1 / 2 / 7 robots

**Status: design only. NOT RUN.** Decisions taken with the developer on 2026-12-18: sensor = RGB-D depth
camera; the existing ultrasonic safety layer stays; world = the same warehouse; everything else as in
`EXPERIMENT_MAPPING_1_2_7.md`.

## 1. Question
How much mapping performance (coverage, time, map accuracy) is lost or gained when each robot maps with an
RGB-D camera instead of a 360° LiDAR, and does the team-size scaling (1 → 2 → 7) change?

## 2. Design (change as little as possible)
Only the *scan source* changes. The depth image is converted to a `sensor_msgs/LaserScan` on the same
topic name the LiDAR used (`/<robot>/scan`), so SLAM Toolbox, map merge, exploration, Nav2 and the metrics
are untouched. (Check `depthimage_to_laserscan` is installable for Humble; otherwise a ~60-line own node.)

| Setting | Value (to confirm on the machine) |
|---|---|
| Sensor | Gazebo `rgbd_camera`, 640×480 → reduce to 320×240 if RTF suffers; 10 Hz; horizontal FOV ≈ 80°; range ≈ 0.3–6 m; depth noise model on |
| Frames | fix the optical-frame mismatch found in the audit (finding #9) before anything else |
| LiDAR | removed from the robot in this configuration |
| Safety | ultrasonic layer unchanged |

## 3. Configurations (same 3 team sizes, same start slots, world, stop rule, ≥5 seeds)

| ID | Sensor |
|---|---|
| L360 | 2D LiDAR, 360° (existing results) |
| L80 | **control:** the same LiDAR clipped to the camera's FOV and range |
| RGBD | RGB-D camera → scan |

L80 is essential. Without it, any difference between L360 and RGBD mixes *field of view* with *sensor
quality*, and the thesis cannot say which one matters. Expect most of the loss to come from FOV.

## 4. Compute check first
Seven rendered depth cameras on a machine already at ~98 % CPU with 7 LiDARs may not run. Measure real-time
factor with 1, 2, 4, 7 cameras before any experiment; reduce resolution/rate until RTF is acceptable and
**record those settings in the run manifest**.

## 5. Metrics
Same script as the LiDAR runs (coverage, time-to-X %, IoU, path length, overlap, collisions, CPU/RAM),
plus: fraction of scan returns invalid (depth holes), and time lost to rotating in place to look around
(narrow FOV makes robots spin).

## 6. Acceptance (needs Gazebo + RViz evidence)
Camera image and depth visible in RViz per robot; scan topic ~10 Hz from depth; one robot maps the
warehouse; then 2; then 7; each with a run manifest. All rows start as NOT RUN.

## 7. Relation to the semantic-factory study (found 2026-12-18)
Branches `feat/semantic-factory` / `feat/semantic-offline` already contain a camera-based *semantic* mapping
study (object detections associated into a semantic map, frozen metrics spec, synthetic harness, nothing run in
Gazebo). This document is the *occupancy* counterpart (camera instead of LiDAR for the grid map). Both need
the same depth-camera sensor work and the same exploration trajectories; plan them together and do not fork the
sensor setup.

## 8. Open point
"Same experiment with a camera" assumes occupancy mapping. A semantic/object map (what the camera adds
beyond LiDAR, and the natural link to the VLA part) is a separate experiment, not this one.
