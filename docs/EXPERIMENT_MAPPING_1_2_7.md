# Experiment: LiDAR mapping with 1 / 2 / 7 robots (then camera)

**Status: protocol document. The implementation lives in the developer's `mapping_dev` and is not yet
in this repo (see `docs/CONSOLIDATION_PLAN.md`).** See `CLAUDE.md` §1 for what counts as verified.

## 1. Question

Does adding robots let the team build one merged global map of the same environment faster, and how
do the gains scale from 1 → 2 → 7 robots (and what does coordination add over just having more robots)?

## 2. What is held constant (do not vary)

| Item | Setting |
|---|---|
| World | one fixed SDF (recommended: the `warehouse.sdf` already used; copy it into this repo so it is versioned and loads offline). Record its SHA-256 |
| Robot | the same Ackermann robot, same URDF, 2D LiDAR (360 samples, 0.15–12 m, 10 Hz — as in the baseline) |
| Start slots | robot *i* starts at the same slot whatever the team size: 1 robot uses slot 0, 2 use slots 0–1, 7 use slots 0–6 |
| Task | explore the whole reachable area |
| Stop condition | merged-map coverage ≥ 95 % of reachable free cells (ground truth from the SDF-derived grid) **or** 1500 s sim time, whichever first. Same for every run |
| Speed limits | identical Nav2 params (`vx_max` 0.4 m/s) |
| Clock | `use_sim_time:=true`; report sim-time and real-time factor (RTF) |
| Repetitions | ≥ 5 per configuration, different random seeds for noise only |

## 3. Configurations

| ID | Robots | Exploration | Map |
|---|---|---|---|
| C1 | 1 (= baseline B0 stack: LiDAR + own SLAM Toolbox + Nav2) | frontier | its own map |
| C2 | 2 | frontier, coordinated | merged |
| C7 | 7 | frontier, coordinated | merged |
| C7u (ablation) | 7 | frontier, **uncoordinated** (each takes nearest frontier) | merged |

C7u separates "more sensors" from "smarter coordination". The leader–follower column (B1) is **not**
an exploration mode: followers trail the leader, so it is a lower bound for coverage per robot, and may be
added as a reference row C7-col if you want.

## 4. Merged map (the single global map)

Recommended first approach: each robot runs its own SLAM Toolbox in its namespace (`/<r>/map`);
a merge node fuses them into `/merged_map`. Spawn poses are known in Gazebo, so the maps can be aligned
with known initial transforms (`merge_maps` rule: unknown yields to known; FREE vs OCC → OCC).
Limits to state in the thesis: this ignores inter-robot loop closure, so it will look better than a
real deployment with drift. `multirobot_map_merge` (m-explore) is an alternative; check its Humble
availability before depending on it.

## 5. Compute reality check (do this before C7)

Seven robots means seven `gpu_lidar` sensors, seven SLAM Toolbox instances and seven Nav2 stacks on one
machine (B1 currently runs one of each). Measure RTF at 1, 2, 3, 5, 7 robots first. If RTF < ~0.5 results
are still valid in sim time but runs take long; headless Gazebo (`-s`) and a lighter Nav2 are the levers.
The baseline camera is 1920×1080 @ 20 Hz and RGB only (audit §4) — reduce it before any 7-robot camera run.

## 6. Metrics (one script, same for all configs)

| Metric | Definition |
|---|---|
| Time to 50 / 80 / 95 % coverage | sim seconds from first motion; coverage = known-FREE ∩ reachable-truth / reachable-truth |
| Total / per-robot distance | integrated from `/<r>/odom` |
| Speed-up | T95(C1) / T95(Cn) and efficiency = speed-up / n |
| Map accuracy | occupied-cell precision/recall (or IoU) against ground truth |
| Collisions / near-misses | min inter-robot distance; Gazebo contact events |
| Communication | bytes/s on shared topics (`ros2 topic bw`) |
| Overlap | fraction of cells scanned by more than one robot |

Report mean ± std over repetitions. A single run is an anecdote.

## 7. Camera variant

Same protocol, same worlds and start slots; only the sensor and the map type change. Decide what "camera
map" means before building it, because it determines the sensor: (a) RGB-D / depth-derived occupancy,
(b) semantic/object map (e.g. objects detected and placed on the merged map), or (c) visual coverage
(area seen by the camera FOV). The current simulated camera has no depth and has a frame-id mismatch
(audit findings #9, #10), so a sensor fix is the first task.

## 8. Acceptance checklist (fill in with real evidence)

| # | Check | Evidence required | Status |
|---|---|---|---|
| 1 | B0 single robot still launches and maps | launch log + RViz screenshot | NOT RUN |
| 2 | 1 / 2 / 7 robots spawn with unique namespaces | `ros2 node list`, `ros2 topic list` | NOT RUN |
| 3 | Each robot's LiDAR publishes (10 Hz) | `ros2 topic hz /<r>/scan` | NOT RUN |
| 4 | Per-robot maps in RViz | screenshot | NOT RUN |
| 5 | One `/merged_map` in RViz, consistent with truth | screenshot + accuracy number | NOT RUN |
| 6 | Same stop condition fires in all configs | log line with sim time | NOT RUN |
| 7 | ≥5 repetitions per config with metrics CSV | CSV + script version | NOT RUN |
| 8 | RTF recorded per team size | `gz stats` output | NOT RUN |

## 9. What already exists (found in `~/ackermann_ws`, 2026-12-18)

The pipeline this protocol describes is already built and has been run on the developer's machine:
`mapping_dev/` (coordinator, map merge, metrics, recorder, `run_experiment.sh`, rack worlds) and
`validation_logs/20261218/comparison.md`. Figures below are copied from that file; they are the
developer's measurements, not re-verified here, and the repo does not yet contain their raw evidence.

| Baseline (no guard) | 1 robot | 2 robots | 7 robots |
|---|---|---|---|
| Final coverage | 57.9 % (plateau) | 94.46 % (time limit) | 93.74 % (plateau) |
| Time to 50 % (sim s) | 338 | 113 | 71 |
| Time to 75 % (sim s) | not reached | 498 | 466 |
| Overlap ratio | 0.0 | 0.43 | 0.91 |
| CPU mean (% of 8 cores) | 38.9 | 58.3 | 97.9 |
| Wall / sim ratio | 1.0 | 1.03 | 6.92 |

Reading: 7 robots reach 50 % about 1.6x faster than 2, but 75 % barely sooner, with 91 % of team
effort overlapping and the machine saturated. Whether that is a coordination limit or a compute limit
must be separated (run 7 robots on a machine with headroom, or cap each robot's scan rate).

## 10. Next steps

1. Consolidate `mapping_dev` into this repo (`docs/CONSOLIDATION_PLAN.md`); do not re-implement it.
2. Camera variant: `docs/EXPERIMENT_CAMERA_MAPPING.md`.
3. Formation assembly experiment: `docs/EXPERIMENT_FORMATION_ASSEMBLY.md`.
