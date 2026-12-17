# Semantic mapping — realistic factory, camera layer, 1 / 2 / 7 robots

> **STATUS: SKELETON. NO RESULTS.**
>
> **No ROS 2, no Gazebo and no GPU exists in the container that produced this repository state, so nothing here was run and
> nothing here is a result.** The factory world has never been loaded in Gazebo, no robot has driven in it, no camera image has
> been rendered, no detector or depth model has been run (none was installed), and no exploration stack was present.
>
> What *was* executed in that container, as build checks of the harness only: the world generator, the inventory derivation,
> and the evaluator's unit tests on **synthetic** maps built from the inventory (see `MANIFEST.json`). Those exercise code
> paths; they say nothing about any detector, depth source, robot or configuration. Every table below is empty on purpose.
>
> The study itself runs on the machine that has ROS 2 and Gazebo, after the divided-exploration stack lands. See `INTERFACE.md`
> for what that stack must supply, `METRICS.md` for the frozen metrics, `WORLD.md` for the world.

Section order follows the brief. Each section is intentionally empty.

## 1. Factory layout and dimensions

_Empty._

## 2. Detector and depth model

### 2.1 Detector chosen (one line of justification)

_Empty._

### 2.2 Monocular depth model chosen (one line of justification)

_Empty._

### 2.3 Benchmark of two candidates, if one was run (separate result, not part of the study)

_Empty._

## 3. Configurations

_Empty._ (1, 2, 7 camera-equipped robots; same factory, start poses, exploration method and stop condition as the LiDAR study;
**every multi-camera configuration is simulation-only and must be labelled so.**)

## 4. Result tables

Per configuration and per depth source: detection precision and recall per class, mAP, semantic mIoU, 3D localisation error (m)
and orientation error (deg), association (correct merges / splits / wrong merges), latency and sustained rate, object-list coverage.

### 4.1 One camera-equipped robot

_Empty._

### 4.2 Two camera-equipped robots (simulation-only)

_Empty._

### 4.3 Seven camera-equipped robots (simulation-only)

_Empty._

## 5. The two depth sources side by side

_Empty._ (simulated metric depth vs monocular depth up to scale; **scale error and localisation error reported separately** for each.)

## 6. Cross-robot association

### 6.1 The rule

_Empty._

### 6.2 Correct merges, splits, wrong merges

_Empty._

### 6.3 Examples

_Empty._

## 7. What the single-camera case can and cannot deliver

_Empty._

## 8. What is simulation-only

_Empty._

## 9. Compute: latency and sustained detection rate

_Empty._ (stated fixed rate; rate actually sustained; latency per frame; any configuration that could not sustain it, stated as such.)

## 10. Object-list coverage

_Empty._

## 11. Metrics not computed, with reasons

_Empty._

## 12. Acceptance: zero collisions

_Empty._

## 13. Retries (as logged in the manifest)

_Empty._

## 14. Deviations

_Empty._ Harness-stage deviations are already recorded in `WORLD.md` ("Deviations from the brief") and `METRICS.md` §9–10;
copy them here when the study is reported.

## 15. Uncommitted work

_Empty._

## 16. The single most important thing left

_Empty._
