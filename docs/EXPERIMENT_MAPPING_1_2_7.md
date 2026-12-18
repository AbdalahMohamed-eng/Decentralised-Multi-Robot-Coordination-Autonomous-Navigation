# Experiment: LiDAR mapping with 1 / 2 / 7 robots (then camera)

**Status: protocol + ROS-free core written. NOT RUN in Gazebo. The ROS nodes that wrap the core do not
exist yet.** See `CLAUDE.md` §1 for what counts as verified.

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

## 9. Offline expectation (NOT Gazebo)

`src/langrobot_exploration/langrobot_exploration/offline_sim.py` — point robots, perfect shared map each
second, no SLAM drift, no Ackermann limits, one deterministic run per row, 30 × 15 m world, 0.4 m/s.
Data: `docs/test_data/offline_exploration_sim.json`.

| Config | Time to 95 % | Total distance |
|---|---|---|
| 1 robot | 162 s | 63 m |
| 2 robots (coordinated) | 132 s | 104 m |
| 7 robots (coordinated) | 79 s | 209 m |
| 7 robots (uncoordinated) | 76 s | 208 m |

Reading it carefully: 7 robots are about 2× faster than 1, not 7× (doorways and a shared start cluster
limit parallelism, and robots re-explore). In this toy world my simple separation rule did **not** beat the
uncoordinated baseline, so a coordination gain is not demonstrated and needs a better allocator (e.g.
CBBA-style) and a harder world to show up. These are single deterministic runs; treat the ordering
1 > 2 > 7 as the only expectation worth testing in Gazebo.

## 10. Next implementation steps (each needs Gazebo + RViz evidence)

1. `multi_robot_sim.launch.py`: N robots, each with LiDAR + SLAM Toolbox + Nav2 in its namespace.
2. `map_merge_node` wrapping `grid_core.merge_maps` → `/merged_map`.
3. `frontier_explorer` node per robot wrapping `frontier_clusters` + `choose_frontiers`, sending `navigate_to_pose`.
4. `coverage_logger` node: ground-truth grid from the SDF, writes the metrics CSV.
5. `run_experiment.sh`: loops configs × seeds, same stop condition.
