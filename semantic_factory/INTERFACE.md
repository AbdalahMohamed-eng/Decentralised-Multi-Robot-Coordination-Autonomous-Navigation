# INTERFACE — what the semantic study needs from the LiDAR divided-exploration study

The semantic layer is built **on top of** the exploration stack and must not change it. For the 1 / 2 / 7-robot results to be
comparable with the LiDAR study, the five items below must be supplied. **Every item is REQUIRED and UNKNOWN until supplied.**

Status of this repository at the time of writing: `docs/CODEBASE_AUDIT.md` lists cooperative exploration as not implemented,
`docs/TEST_RESULTS.md` says nothing has run in Gazebo, and the exploration work is in another session whose results are not in
this repo. So none of the five is available from here. The "hint" column is what the docs happen to say; **a hint is not a
supplied value** — it comes from a *static* audit of the upstream `ackermann_robot` that was never run, and may not describe the
robot or world used in the LiDAR study.

| # | Item | Status |
|---|---|---|
| 1 | Start poses | **REQUIRED — UNKNOWN** |
| 2 | Stop-condition definition | **REQUIRED — UNKNOWN** |
| 3 | Exploration configuration | **REQUIRED — UNKNOWN** |
| 4 | Robot footprint | **REQUIRED — UNKNOWN** (partial hint) |
| 5 | R4 camera intrinsics and mounting transform | **REQUIRED — UNKNOWN** (partial hint for the simulated camera only) |

---

## 1. Start poses — REQUIRED, UNKNOWN

**Needed:** for each of R1…R7, `(x, y, yaw)` in the world frame of `worlds/factory.sdf` (origin SW floor corner, x east,
y north, metres, radians), plus which robots are active in the 1-robot and 2-robot configurations (the brief says "same start
poses": the 1- and 2-robot runs must use a subset of the 7-robot poses, so the subset must be named, and R4 must be in it for
any configuration that is to be compared with the hardware).

**Why:** exploration trajectories, and therefore which objects are ever seen, depend on where each robot starts.
**Constraint to check:** the LiDAR study's start poses were chosen for *its* world. They must be re-specified inside the free
space of the factory (all key points of the factory are connected for clearance radius ≤ 0.70 m, see `WORLD.md`); reusing the
old numbers in a different world is not "the same start poses".
**Format:** a YAML/JSON list `{robot, x, y, yaw_rad}`, committed, and the sha256 recorded in the run manifest.
**Hint in repo:** none.

## 2. Stop-condition definition — REQUIRED, UNKNOWN

**Needed:** the exact predicate that ends a run, as a testable definition: the quantity (e.g. fraction of known-free area
explored, frontier count, time), its threshold, the sampling period, any hold time, **how "stuck / no reachable frontier" is
detected**, and a hard wall-clock/sim-time cap.
**Why:** "same stop condition as the LiDAR study" cannot be honoured without it, and the semantic result depends on it
(objects are only found if the robots go near them).
**Caution:** a coverage-percentage rule is **world-dependent** — its denominator (reachable free area) differs between the
LiDAR study's world and `factory.sdf`. State whether the new world re-derives the denominator the same way, and from what
(for example the occupancy grid the exploration stack itself produces, never the ground-truth inventory).
**Hint in repo:** none.

## 3. Exploration configuration — REQUIRED, UNKNOWN

**Needed (all of it, as files plus the commit hash of the stack):**
- exploration method: frontier definition, frontier scoring, and — for *divided* exploration — the partitioning / task-allocation rule and its parameters;
- inter-robot communication assumptions (shared map or not, rate, latency, range, drop model);
- SLAM configuration (slam_toolbox or other: params file, map resolution, map-merge method) and Nav2 configuration (planner, controller, costmap, behaviour tree);
- per-robot namespaces, frame names, TF tree and odometry source (`/robotN/…`), and the clock/real-time-factor used;
- random seeds, number of repeated runs per configuration, and the commit hash of the stack that "works with zero contacts";
- how contacts are counted (which Gazebo contact sensor/topic, on which links) — the acceptance condition is zero contacts and it must be measured the same way here.

**Why:** the brief fixes "same exploration method" across 1/2/7 robots and against the LiDAR study; any silent difference confounds the comparison.
**Hint in repo:** `docs/CODEBASE_AUDIT.md` and `docs/ROS_TOPICS.md` describe the *formation* prototype, not exploration. The audit notes that the upstream robot's TF frames and topics are global (un-namespaced) and that its Nav2 params hard-code `/scan`, `/odom`, `base_link`, so per-robot namespacing for 7 robots is not done there.

## 4. Robot footprint — REQUIRED, UNKNOWN (partial hint)

**Needed:** the footprint polygon in `base_link`, wheelbase, track, maximum steering angle, minimum turning radius, the Nav2
`robot_radius`/`footprint` and inflation values actually used, and the collision geometry used for contact counting.
**Why:** `WORLD.md` sizes the 3.0 m rack aisles on an assumed robot; the zero-contact claim and the connectivity check
(clearance radius ≤ 0.70 m) depend on the real footprint.
**Hint in repo (unverified, static audit):** wheelbase 0.23529 m; rear track 0.18179 m; chassis collision box ≈ 0.34 m long;
steering limit ±0.3733 rad (21.4°); minimum turning radius ≈ 0.60 m (MPPI `min_turning_r` 0.65); costmap `robot_radius` 0.16 m;
`base_footprint` offset −0.13 m from `base_link`. Width, height and the polygon are not given.

## 5. R4 camera intrinsics and mounting transform — REQUIRED, UNKNOWN (partial hint, simulated camera only)

R4 is the only robot that physically carries a camera. **Needed for R4 (hardware):**
- intrinsics `fx, fy, cx, cy`, image width × height, the distortion model and coefficients, and the calibration date/method;
- mounting transform `base_link → camera_optical_frame` as `(x, y, z, roll, pitch, yaw)` or a quaternion, with the optical-frame
  convention (z forward, x right, y down) stated, and the camera height above the floor;
- frame rate and exposure/auto-exposure behaviour, and what "R4" is in the 7-robot numbering.

**Needed for the simulated cameras (R1…R7):** the same values, plus a **simulated depth sensor** (type, resolution, FOV,
near/far range, noise model, mounting) — the study's depth source #1.
**Why:** back-projection to 3D is `X = T_map←base · T_base←cam · (z · K⁻¹ [u v 1]ᵀ)`; every term is needed, and the
simulated cameras must match R4 or "R4-equivalent" claims are void.
**Hint in repo (unverified, static audit; simulated camera only, not R4's calibration):** RGB only, 1920 × 1080 @ 20 Hz,
horizontal FOV 80°, mounted at (0.23, 0, 0.10) from `base_link`; **no depth stream exists** in the upstream model; the
sensor's `optical_frame_id` is `camera_link_optical` whereas the URDF frame is `camera_optical_frame` — TF lookups for
image-based work fail until that is fixed. 1920 × 1080 at 20 Hz × 7 robots is also far too heavy for per-frame detection
(`WORLD.md`, `REPORT.md` §compute). **Hardware R4 intrinsics: no hint at all.**

---

## What the semantic layer will hand back (not an input, listed so both sides agree)

`METRICS.md` §8: `semantic_map/1` — records, raw per-frame world-frame detections with robot id and camera position, optional
`depth_est_m`/`depth_ref_m` (**ranges along the viewing ray, not z-depths**; the real detector must log both — metrics-spec/1.1, amendment A1, not yet owner-approved), and a `frame_log` of every scheduled detection tick. All runs are labelled
`simulation_only: true` unless they are the single R4 hardware run.

## Isolation rule (hard)

No ground-truth object pose or identity may reach detection or association code: not `worlds/factory_inventory.json`, not the SDF's
model names or poses, not `semantic_eval/`. The camera must see only rendered pixels, and the simulated depth sensor only its own
ray-cast. The evaluator alone reads the inventory. The `depth_ref_m` field is the *sensor's* depth, logged for evaluation and never
fed to the monocular pipeline.
