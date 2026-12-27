# LangRobot formation — test results

Date: 2026-11-25. Machine: Ubuntu 22.04.5, ROS 2 Humble, Gazebo Sim Fortress 6.18, i7 (8 threads),
16 GB, Intel Iris Xe. Branch `feature/langrobot-formation` (local, **not pushed**).

Three kinds of evidence are kept separate below:

1. **Gazebo tests**: the real simulation (Gazebo Sim + ros2_control + SLAM Toolbox + Nav2), measured
   against **Gazebo ground truth** (the true model poses).
2. **Development findings**: failures seen in earlier Gazebo runs and the fixes they led to.
3. **Offline Python tests**: the control law with an ideal kinematic model. **Not** simulation.

## 1. Final acceptance run (Gazebo, one continuous session)

Command: `ros2 launch langrobot_bringup formation_sim.launch.py` (Gazebo GUI + RViz2, defaults:
column, spacing 0.8 m, `follower_localization:=external`). The tests below ran back to back in one
session. Metrics: `~/.ros/langrobot_metrics/20261125_162619/{metrics.csv,summary.json}`.
Real-time factor ≈ 0.5 (GUI + RViz).

Collision checks use ground truth, not odometry:
* **robot–robot:** oriented 0.34 × 0.20 m footprints overlap (separating-axis test), sampled at 2 Hz;
* **robot–static:** the SLAM map has an occupied cell inside a robot's true footprint. Clearance is
  computed to the nearest occupied cell, so it is approximate (5 cm cells, SLAM error).

| Test | What was done | Nav2 result | Followers | Pass |
|---|---|---|---|---|
| **A** initial formation | spawn leader at (0,0), 6 followers at x = −0.8 … −4.8 | — | all HOLD on slot; ground-truth gaps 0.800 m; no overlap | ✅ |
| **B** straight | goal (4, 0, 0) | SUCCEEDED, 3.82 m, 0.18 m from goal | all 6 drove 3.8 m, HOLD on slot; gaps 0.74–0.80 m | ✅ |
| **C** left turn | goal (5, 3, +90°) | SUCCEEDED, 3.36 m | column followed the arc; max cross-track 0.10 m | ✅ |
| C2 second left | goal (1.5, 3.5, 180°) | SUCCEEDED, 4.00 m | column followed | ✅ |
| **D** right turn | goal (−3.5, 6.5, +90°) (west → north) | SUCCEEDED, 6.06 m | column followed; leader passed the pillar at (−0.35, 4.72), min static clearance 0.27 m (leader) / 0.215 m (followers) | ✅ |
| **E** multiple goals | 3 sequential goals: (−5.5, 3, −90°), (−4, −1, 0), (0.5, −1.5, 0) | 3 × SUCCEEDED, 13.9 m | column followed all three | ✅ |
| **F** stop & resume | goal (4, −1.5, 0), cancelled after 6 s; wait 12 s; same goal again | CANCELED after 0.96 m; then SUCCEEDED | 1 s after the cancel all 6 were HOLD on their slots (along error −0.06…−0.08 m); unchanged 12 s later; resumed and followed | ✅ |
| **G** comm failure | during a goal to (5, 3, +90°), `publish_enabled=false` on the leader state publisher for ≈5 s wall | SUCCEEDED (the leader is unaffected) | all 6 → COMM_LOST, commanded v = 0.00, within one 0.1 s sample of the 0.5 s (sim) timeout. Leader kept driving; on restore all 6 resumed and closed the gap | ✅ |
| **H** obstacle | 0.5 m box spawned at (1.5, 3.5) on the straight line; goal (−2.5, 3.5, 180°) | SUCCEEDED, 8.31 m | leader detoured (passed the box at y ≈ 4.15; box edge y = 3.75); the 6 followers drove the same detour; no contacts | ✅ |
| RViz goal | `PoseStamped` on `/leader/goal_pose` (what RViz **2D Goal Pose** publishes) to (−5, 3, 180°) | "Goal succeeded" (bt_navigator log) | column followed | ✅ |

**Whole run (385 s sim, leader travelled 50.67 m):**

| Metric (ground truth unless noted) | Value |
|---|---|
| Robot–robot footprint overlaps | **0** |
| Robot–static-obstacle contacts | **0** |
| Minimum centre distance between any two robots | 0.593 m (follower_5–follower_6); spawn spacing 0.8 m, robot length 0.34 m |
| Minimum static clearance (footprint to occupied map cell) | leader 0.265 m, followers 0.215–0.227 m |
| Along-track error, all tracking samples except G catch-up (controller side) | mean 0.076 m, max 0.61 m |
| Cross-track error, same samples | mean 0.017 m, **max 0.114 m** |
| Along-track error during G catch-up (25 s after restore) | mean 0.45 m, max 1.42 m (expected: followers were stopped while the leader drove) |
| Follower localization error (estimate vs ground truth) | max 0.040–0.051 m |
| Minimum controller-side gap to robot ahead | 0.578 m (stop threshold 0.5 m, never triggered) |

Per follower (summary.json, tracking/holding samples incl. G catch-up):

| | along mean | along max | cross mean | cross max | loc. err max |
|---|---|---|---|---|---|
| follower_1 | 0.087 | 1.346 | 0.013 | 0.097 | 0.040 |
| follower_2 | 0.104 | 1.404 | 0.013 | 0.104 | 0.046 |
| follower_3 | 0.108 | 1.418 | 0.015 | 0.100 | 0.047 |
| follower_4 | 0.105 | 1.354 | 0.026 | 0.114 | 0.051 |
| follower_5 | 0.103 | 1.333 | 0.020 | 0.102 | 0.042 |
| follower_6 | 0.098 | 1.323 | 0.018 | 0.114 | 0.049 |

### Communication verification (Gazebo, `ros2` CLI + probe node)

* `/langrobot/leader_state`: 1 publisher (`leader_state_publisher`), 8 subscribers (6 follower
  controllers, metrics_logger, formation_visualizer). `LeaderState` 20 Hz, `LeaderTrajectory` 10 Hz,
  6 × `FollowerState` 20 Hz each (headless run, RTF ≈ 1.0).
* 0 sequence gaps in 200 consecutive leader messages; leader-state age on receipt 0.03–0.05 s.
* Every follower reported status HOLD with along error 0.000 m before the first goal. That shows each
  follower controller actually received both the state and the trajectory, not just a subscription.
* All 14 controllers active (`ros2 control list_controllers` per `/<ns>/controller_manager`).
* `/leader/scan` 10 Hz (sim); ~7.4 Hz wall with GUI. The teammate filter masks ~32 beams per scan
  (the followers).
* RViz subscribes to `/map`, `/leader/scan`, `/leader/plan`, both costmaps, the driven path, the formation
  markers, the goal topics and all 7 `robot_description`s, each with a live publisher.

## 2. Development findings (earlier Gazebo runs) and fixes

These failures were found in Gazebo, root-caused and fixed. They are listed because they define the
safety limits of the design.

| Run | Finding (evidence) | Root cause | Fix |
|---|---|---|---|
| f1 | `ackermann_controller` failed to load on 3 robots: "parameter '' has invalid type" | 3 robots spawned at once; concurrent controller loading in one gz_ros2_control process | strictly serial bring-up (robot *i+1* after robot *i*'s controllers are active) |
| f1 | Nav2 MPPI "No critics defined" | Humble `navigation_launch.py` does not namespace its nodes; params keyed `leader:` never matched | own `leader_nav.launch.py` with `namespace=leader` and no `/tf→tf` remap |
| f2 | after a 90° turn, follower odometry was 0.17–0.19 m off ground truth (≈0.02 m for the robot that did not turn) | controller integrates the rear axle but publishes `base_footprint` (0.13 m ahead): error 2·0.13·sin(Δψ/2) | analytic correction (`odom_reference_offset`); absorbed by map→odom in `external` mode |
| f2 | lag up to 0.98 m in turns | curvature slowdown (0.28 m/s) below leader speed (0.35 m/s) | slowdown gain 0.5 → 0.25; lag now ≤ 0.6 m |
| f3 (`odom` mode) | **follower_5 / follower_6 footprints overlapped** (ground truth, TEST E). follower_5's estimate was 0.79 m behind follower_6 while the true distance was 0.35 m | wheel-odometry drift (slip in turns): 0.04–0.25 m over ~30 m; the gap check uses estimated poses | default `follower_localization:=external` (simulated positioning, noise σ 2 cm); `odom` mode kept and documented as unsafe for long runs |
| f4 | static "contact" at spawn for follower_1 | SLAM started while followers spawned; the filter passed scans unfiltered before the `map` frame and follower poses existed | SLAM, filter and Nav2 start after all robots are up; the filter holds scans until all follower poses are known and uses `leader/odom` until `map` exists |
| f4 | real-time factor 0.46; Python nodes at ~50 % CPU each | 9 Python TF listeners deserialising ~500 `/tf` msgs/s; `dynamic_pose/info` carries 75 poses at 40 Hz | followers and sim_positioning read `/<ns>/odom` plus a small `map_to_odom` topic; ground truth from a per-robot Gazebo OdometryPublisher at 20 Hz |
| f7 | **leader drove into follower_6** (TEST D/E; 489 overlap samples; SLAM then lost 0.26 m / 0.76 rad) | the LiDAR plane passes over the 0.155 m chassis: Nav2 only saw a 7 cm cylinder per follower | follower footprints published as `/leader/teammates_cloud` and added to both costmaps |
| f8 | TEST D ABORTED: leader overshot the final right turn; Smac then searched 25–30 s and found no path; the leader stopped boxed in by its column (**no collision**, the f7 fix held) | goal (−3.5, 6.0, 90°) left no room to finish the turn after the diagonal approach; no planning-time bound | Smac `max_planning_time 5 s`; D goal moved to (−3.5, 6.5) |

## 3. Offline Python tests (no ROS, no Gazebo)

`cd src/ackermann_robot/langrobot_formation && python3 -m pytest -p no:launch_testing test` → **10 passed**:
geometry (arc length, projection with signed lateral error, offset point, curvature), hold at slot,
gap stop, no reversing, steering limit, and closed-loop left/right 180° turns (R = 0.9 m) with an ideal
bicycle model: cross-track < 0.12 m, along-track < 0.35 m, settles within 0.1 m. These tests check the
control law only.

## Not tested / limitations

* Moving obstacles, or obstacles appearing after the leader passed: followers have no sensors and would
  not see them.
* `double_column` layout: implemented and configurable, but **not tested in Gazebo**.
* The `odom` localization mode is not collision-free over long runs (finding f3).
* Goals that force the leader to loop back over its own 4.8 m column can be infeasible. Nav2 aborts and
  the robots stop.
* Real hardware: not tested.

## 4. Overlap reduction, n=2 functional check (feat/overlap-reduction, uncommitted, 2026-12-19)

Label: **GAZEBO-EXECUTED, functional check only, NOT a measurement.** Not isolated in a network namespace, RViz
running, and another session's CPU-bound job used 6 of 8 cores (load 6.3 at start). **The RViz check by the owner is
still pending:** the gate in CLAUDE.md §1 is not passed until that is done.

* Command: `langrobot_mapscale/eval/rviz_check.sh ~/ackermann_ws/validation_logs/20261219/overlap_check/n2_c4_rviz 2 900 claim_radius:=6.0 gain_weight:=0.25 gain_discount:=true release_stale_claims:=true stale_ticks:=3`
  (ROS_DOMAIN_ID 77, use_sim_time true, Gazebo server only, RViz `rviz/overlap.rviz`).
* Evidence: run folder above: `evidence.txt` (node list, `ros2 param get /frontier_allocator`, topic rates, TF),
  `allocation.jsonl`, `allocator.json`, `claims_check.json`, `metrics.json`, `manifest.json`, `rviz_end.png`.
* Parameters read back from the running node: claim_radius 6.0, gain_weight 0.25, gain_discount True,
  release_stale_claims True, stale_ticks 3, use_sim_time True.
* Topic rates in wall time: /team/pose 5.4 Hz, /robotN/scan_filtered 3.0–3.2 Hz (5 Hz in sim time), /clock 60 Hz.
  `/team/claim_markers`: one publisher (frontier_allocator), one subscriber (rviz2).
* Stop: TIME_LIMIT at 900 sim s; 1245.7 s wall.
* Claim separation (`eval/check_claims.py`): 54 grants checked against the other live claim, minimum distance 6.01 m,
  **0 violations** of claim_radius 6.0.
* Discounted gain: 21 of 103 grants had a gain below the undiscounted one.
* Stale release: **0 events in 900 s, so it is NOT verified in Gazebo.** Claims ended SUCCEEDED 70, REJECTED 12,
  DECLINED 19, BLOCKED 1. Claim gains were recomputed every tick (visible in the marker labels).
* Safety (score.py, ground truth): 0 collisions, 0 near-collisions, 0 robot contacts.
* Allocator working tick: mean 2424 ms, p95 7749 ms, max 10324 ms over 517 ticks (CPU contention, see above).
  With release_stale_claims the frontier map is extracted on every tick that has a live claim, not only when a
  robot is idle.
* Shutdown issue found: SIGINT to `ros2 launch` left Gazebo and RViz running. Fixed in `rviz_check.sh` (the launch
  runs in its own process group and is stopped as a group).

### 4b. Re-run after the stale-check cost fix (same command, folder `.../overlap_check/n2_c4_rviz_cropfix`)

Same label and the same conditions (external CPU load: load average 6.8 at start). Owner RViz check still pending.

* Fix: the stale check computes each claim's gain on a crop around the claim (gain disc + 2 cells) instead of
  extracting the frontier map. Regression test `test_claim_gain_on_a_crop_equals_the_whole_grid_gain` fails with a
  0- or 1-cell margin and passes with 2. Offline timing on recorded 7-robot maps, 7 live claims: stale-only tick
  964 ms before, 18 ms after (mean of 8 maps).
* Stop: TIME_LIMIT at 900 sim s; 940.7 s wall (the first run took 1245.7 s).
* Frontier extractions: 129 (in the first run every tick with a live claim did one).
* Allocator working tick: mean 772 ms, p95 4560 ms, max 12524 ms over 549 ticks. The remaining long ticks are
  extraction + ranking when a robot is idle, the same code path as the campaign.
* Claim separation: 58 grants checked, minimum 6.16 m, **0 violations**.
* Discounted gain: 27 of 94 grants had a gain below the undiscounted one.
* Stale release: **0 events again, so it is still NOT verified in Gazebo.** Claims ended SUCCEEDED 52, REJECTED 29,
  ABORTED 7, BLOCKED 2, DECLINED 2.
* Safety: 0 collisions, 1 near-collision (score.py definition), 0 robot contacts.
* Shutdown fix verified: no Gazebo, RViz or launch process was left after the script ended.

## 5. Gap-closure Phase 2 functional checks (feat/spec-gap-closure, uncommitted, 2026-12-19)

Label: GAZEBO-EXECUTED, FUNCTIONAL CHECKS with RViz on the desktop (not isolated, not measurements; another
session's CPU load ran at the same time, load 10-47). Owner's RViz check: PENDING. Logs:
`validation_logs/20261219/phase2/` (`sequence.log`, one folder per run with manifest.json, meta.txt, evidence.txt,
launch.log, metrics.json, rviz_*.png).

Unit tests: 46 passed (`python3 -m pytest -q test/`), colcon build OK, install tree = worktree (PLANNED/offline).

| Run | Command (eval/) | Result |
|---|---|---|
| g1 factory defaults n=2, 300 s | `rviz_check.sh .../g1_factory_default_n2 2 300` | PASS: live params = defaults (merger start_poses = campaign row, canvas (-20,-20) 1400x1200, stop_rule plateau, spawn_pose per robot); /team/allocator_status ~1 Hz; 33 goals SUCCEEDED; coverage 60.06 % at 301 s; wall/sim 1.05; 0 collisions; all new metrics filled |
| g2 warehouse spread n=2, completion, bandwidth, 900 s | `BANDWIDTH=1 rviz_check.sh ... 2 900 world:=warehouse layout:=spread stop_rule:=completion` | FAIL (exploration): params correct (spread poses, canvas (-19,-19) 1000x800, stop_rule completion); 0 goals SUCCEEDED (6 "no Nav2 path", 6 "path through unknown"); robots idle 97 %; coverage 7.82 %; completion never fired (frontiers still offered), plateau would have fired at 228 s; bandwidth recorded (/map 566 kB/s) |
| g3 warehouse spread n=7, 150 s | `rviz_check.sh ... 7 150 world:=warehouse layout:=spread` | FAIL (exploration): 0 goals SUCCEEDED, 53 "no Nav2 path"; coverage 20.62 %; wall/sim 9.37 under external load; 0 collisions; allocator tick mean 12.9 s |
| drive-through 1 | `drive_through.sh .../drive_through warehouse` | FAIL (test design): goal 8-9 m ahead "Goal pose is out of costmap!" |
| drive-through 2 (legs) | `drive_through.sh .../drive_through_2 warehouse` | FAIL: known passable line ends 0.2 m (rack_door) / 0.65 m (corridor) ahead of a robot that has not moved; passages NOT driven: NOT VERIFIED |

Open diagnosis (not confirmed): the per-robot Nav2 config generated at launch plans with `allow_unknown: False` on
the merged /map; with 360 beams (1 deg) rays are > 1 cell apart beyond ~3 m, so in the open warehouse known free space is
striped and goals between rays are not connected (g2 robot1 goal: unknown, connected only after a 25 cm closing);
g2 robot2's goal was connected yet its Nav2 path was rejected by the explorer's unknown check. In drive-through,
explorer:=false also skips the 2 m start-up drive, so the robot stays in its own unseen footprint.

### 5b. Warehouse planning diagnosis D0-D4 (2026-12-19, uncommitted)

GAZEBO-EXECUTED functional checks (not measurements; machine load 5-15 at the starts). Logs:
`validation_logs/20261219/phase2_diag/`. Note: the `rc=` values in both `sequence.log` files come from a wrapper bug
(`$?` read after `$(date)`): use the exit codes in each run's meta.txt.

| Run | Change (one variable) | Result |
|---|---|---|
| D0 `rviz_check.sh d0_warehouse_row_n2 2 300 world:=warehouse layout:=row_default` | world only, vs g1 | 27 goals SUCCEEDED, 8 no Nav2 path, 1 too narrow; coverage 25.85 % of 1067 m^2 at 301 s; wall/sim 1.09; 0 collisions. The world itself is explorable from the campaign row |
| D1 `drive_through.sh d1_drive_through warehouse` | straight 2 m first leg (FollowPath, no planner) | first leg SUCCEEDED at both passages; rack_door: next leg (5.25 m) no Nav2 path; corridor: known passable line ends 0.35 m ahead. Passages NOT driven through: NOT VERIFIED |
| D2 `rviz_check.sh d2_... 2 300 world:=warehouse layout:=spread nav_allow_unknown:=true` | planner allow_unknown true (generated robot1_nav2.yaml checked) | 0 "no Nav2 path", but all 12 goals REJECTED by explorer path_is_safe ("too narrow or through unknown"); coverage 7.84 %; PLATEAU at 232 s |

PLANNED/offline (recorded maps, no Gazebo):
- D3 (g2 robot2, the 6 first-bad poses logged by the explorer; the full Nav2 paths were not recorded): 5 of 6 poses are
  known FREE with clearance 0.05-0.11 m, limited each time by an UNKNOWN cell 1-2 cells away; no occupied cell within
  0.3 m. With unknown not counted against clearance: 0.80-1.25 m, all pass 0.28 m. path_is_safe rejects robot2, not
  Nav2. The unknown near the first poses is a wedge starting at the robot (1 cell wide there, ~9 cells at 1.3 m);
  the true map has returns 4.5-8.8 m away in that sector, so it is not "no return within 12 m": cause UNCONFIRMED.
- D4 (two read-only captures during D2): /robot1/global_costmap/costmap is on the /map grid (0.05 m, 880 x 660, origin
  -16,-16, frame map): the static layer resizes to the map (src/navigation2 static_layer.cpp:191-206), so the 0.1 m
  setting is not used and there is no resampling. Unknown share: /map 94.2 %, costmap 89.5 % (obstacle-layer
  raytracing clears cells); every cell known in /map is known in the costmap. /map is published cropped to the known
  area, which explains "Goal pose is out of costmap" in the first drive-through.
- Gap-fill prototype (fill unknown between free cells, gap <= 3 cells, never within 2 cells of occupied), g2 maps:
  robot1's rejected goal becomes free and connected (known free 53.9 -> 88.1 m^2); robot2: 3 of 6 poses pass
  (clearance 0.45 m), the 3 wedge poses do not (0.18-0.25 m); 0 cells filled within 0.10 m of occupied; 17.6 ms CPU per
  620 x 860 map.
- Batched line of sight (applied, approved): `test/test_alloc_los.py` identical rankings on two recorded maps and 20000
  rays; offline 7-robot tick (n7 campaign map, t+600 s) rank 44.67 -> 3.73 s CPU (12x), extract 0.89 s unchanged. Load
  8-10 during the benchmark: NOT a timing measurement. The Gazebo n=7 tick time is NOT MEASURED.
- CompletionStop bug (found in g2, fixed): it needed an allocator report <= 2.5 s old on 30 consecutive 1 Hz checks;
  the warehouse allocator tick took 4.5 s, so it could never fire. It now counts allocator reports. Regression test
  `test_completion_stop_counts_allocator_reports_not_coordinator_ticks` fails before, passes after. NOT re-run in Gazebo.
- separation_guard.py uses layouts.robot_index (approved): `test_guard_yield_order_with_robot_index_equals_the_old_7_name_list`.
  NOT re-run in Gazebo.
- Unit tests: 51 passed; colcon build OK; install tree = worktree.

### 5c. Unknown wedge ahead of the robot: cause (2026-12-19, GAZEBO-EXECUTED bag + offline analysis, uncommitted)
Run: `validation_logs/20261219/wedge/w1_warehouse_spread_n2_bag` (n=2, warehouse spread, 120 s; rosbag `bag/` of
/robot2/scan, /robot2/scan_filtered, /team/pose, /robot2/map, /tf, /tf_static; load1 6.6 at start). Exit 2 was caused
by me: rviz_check.sh was edited while this run executed, bash then failed at the shutdown step and the launch kept
running until stopped by hand at 16:15 (noted in meta.txt; record.py files contain post-limit data, the bag does not).
- Hard-coded poses: NO. team_awareness.py has no START_POSES; spawn_pose is a required launch parameter, teammates come
  from /team/pose. Filters set removed returns to +inf.
- Teammate filters removed 0 rays in all 1046 paired scans (/robot2/scan vs /robot2/scan_filtered). Not the cause.
- LiDAR is mounted at yaw pi (sensors.xacro lidar_joint). With the mount, scan minus ray cast on the true map:
  median -0.018 m, p5 -0.36, p95 +0.30 (43 scans): the sensor is consistent with the world.
- Straight ahead of robot 2 (base angle -6..+4 deg) every scan is +inf (open corridor, no return within 12 m).
- slam_toolbox 2.6.10 (installed): laser_utils.hpp scanToReadings copies ranges unchanged; MaximumRange = scan
  range_max (12 m), RangeThreshold = max_laser_range (10 m). Karto.h OccupancyGrid::AddScan: `rangeReading >= maxRange`
  -> ignored, no ray trace. Readings in [10, 12) are traced to 10 m as free without an endpoint.
- Unknown share of cells 0.4-2.0 m from robot 2, by world angle (heading 90 deg): 68-106 deg 0.69-1.00 (wedge),
  most other angles 0.00-0.25. A robot driving straight along an open corridor never ray-traces the cone ahead of it.
- Cause: no-return (+inf) rays are dropped by Karto. NOT FIXED (not a hard-coded-pose bug; owner asked to be asked).

### 5d. /map_planning (launch argument planning_map, default false; uncommitted)
- logic.gap_fill: unknown cells in a run of <= 3 non-free cells between two free cells along a row, column or
  diagonal become free; never within 2 cells (0.10 m) of an occupied cell; occupied, uncertain and free never change.
- merger.py publishes /map_planning at the full canvas size (not cropped) when planning_map is true; /map unchanged.
- Nav2 global costmap static_layer.map_topic, explorer map_topic (path_is_safe grid) and allocator reachability /
  path cost (alloc.extract plan_grid) use it; frontiers, gain, open unknown and scoring stay on /map.
- Tests (test/test_planning_map.py, 7): fills 1-3 cell gaps, not 4; not one-sided; never next to an obstacle; never
  changes occupied/uncertain; random-map invariants; extract keeps frontiers and gain; window lattice. 58 passed total.
- CPU (offline, loaded machine, NOT a timing measurement): 53 ms per call on the 1000x800 warehouse canvas.
- py-spy profile NOT RUN: pip is not installed (`python3 -m pip` -> No module named pip).

### 5e. Re-runs after the runner fix and /map_planning (GAZEBO-EXECUTED functional checks, 2026-12-19, uncommitted)
Folder `validation_logs/20261219/phase2_rerun/`, runner `eval/sequence.sh` (exit status captured before anything
else; tested with exit 1/0/7). Machine loaded by another session's assembly_plan_spread (6 workers, ~45 % each) and
load1 8.5-10.3 at each start: manifests say timing_usable false; no timing number from these runs.
| run | config | coverage | goals S/R/A | collisions | min gap |
|---|---|---|---|---|---|
| g1 (earlier) | factory default n2 300 s | 60.06 % | 33/3 (+1 blocked) | 0 | 0.271 m |
| r1 | same, planning_map false (evidence: merger/allocator false, map_topic /map) | 59.42 % | 31/7/1 | 0 | 0.111 m |
| g2 (earlier) | warehouse spread n2, 900 s | 7.82 % | 0/12/0 | 0 | 0.887 m |
| r2 | warehouse spread n2 300 s, planning_map true (evidence: map_topic /map_planning on both) | 27.75 % | 16/14/6 | 0 | 0.114 m |
- r1 vs g1: same parameters; not bit-identical (Gazebo sensor noise unseeded, different load). One run each: no claim
  beyond "functionally consistent".
- r2: 6 ABORTED = RPP "detected collision ahead" (local costmap, raw scan); 5 of them robot2, same frontier
  (centroid 16.94, 7.63) re-assigned 5 times. Ultrasonic supervisor stop robot1 at t=329.45 s ("free 0.11 m <=
  stopping distance"). /map_planning publish incl. gap fill: mean 229 ms, max 420 ms (loaded machine).
- r3 drive-through, planning_map true: rack_door FAILED, corridor FAILED. After the 2 m straight leg the known passable
  line ends 0.02 m / 0.00 m ahead; rviz_end.png shows the unknown no-return cone straight ahead (section 5c).
  static_layer.map_topic param query returned "Node not found" (evidence gap; generated config checked offline).
- Rack door Dubins check (offline, true map, R 0.8 m, robot radius 0.2 m): straight, 90 deg turns from the aisle
  both ways, exits both ways and a 0.6 m S-bend from the cross aisle all keep >= 0.70 m clearance. No world change.

### 5f. no_return_as_free: NOT ADDED (owner's condition 1 fails); abort black-list; abort analysis (2026-12-19, offline)
- Karto (installed /opt/ros/humble/include/karto_sdk/Karto.h, slam_toolbox 2.6.10): LocalizedRangeScan::Update puts
  readings outside [min range, RangeThreshold] only into m_UnfilteredPointReadings; GetPointReadings(wantFiltered =
  false) returns that unfiltered set by default. GridIndexLookup::ComputeOffsets (query scan of the scan matcher)
  calls GetPointReadings() (unfiltered) and drops only NaN/inf readings (INVALID_SCAN). Mapper.cpp at tag 2.6.10
  (verbatim fetch): ScanMatcher::AddScan -> FindValidPoints -> GetPointReadings() (unfiltered) fills the
  correlation grid. So a finite reading beyond 10 m ENTERS scan matching; +inf does not. A no-return ray replaced
  by a finite range would be matched as a phantom hit. Parameter not implemented, re-runs (2)-(4) not run.
- abort_blacklists_frontier (allocator + launch argument, default false; manifest allocation_launch): after ABORTED,
  the frontier key is excluded for that robot until its next SUCCEEDED (same lifetime as the goal-area black-list;
  there is no time-based timeout in the code). test/test_abort_blacklist.py (robot2's r2 goals): 4 passed with the
  fix; the same test with the key black-list disabled: 2 failed. Full suite 62 passed. NOT run in Gazebo.
- r2 aborts (5 robot2 + 1 robot1, not 6 robot2). Planned paths were NOT logged (evidence gap); approximation:
  straight segment true pose -> goal (reserved path lengths 2.1-3.1 m vs straight 1.46-3.13 m), filled cells =
  unknown in the /map snapshot <= t_start but free after logic.gap_fill.
  | robot / id | moved | line within 0.2 m of filled cells | filled cell -> true obstacle (min) | robot -> true obstacle |
  |---|---|---|---|---|
  | robot1 29 | 0.74 m | 4/78 | 0.47 m | 1.10 m |
  | robot2 26 | 0.63 m | 102/118 | 0.59 m | 0.65 m |
  | robot2 28 | 0.01 m | 49/59 | 0.20 m | 0.35 m |
  | robot2 31 | 0.00 m | 86/126 | 1.16 m | 0.35 m |
  | robot2 33 | 0.00 m | 0/93 | - | 0.35 m |
  | robot2 35 | 0.00 m | 0/75 | - | 0.35 m |
  After id 26 robot2 stood at (16.37, 4.87), heading 33 deg, 0.35 m from a true obstacle at bearing 90 deg, and
  never moved in the next four aborts. The data point to a robot left close to an obstacle, not to filled cells
  next to obstacles; no larger gap-fill margin is proposed on this evidence.

### 5g. Truly unknown environment: audit, growing canvas, clear_no_return (2026-12-19, uncommitted)
Offline (ROS-free unit tests, 72 passed): test/test_runtime_priors.py (no runtime node opens a world file, imports
eval/stage1 code, reads layouts.load/poses, opens a file for reading, or names /eval/ or /model/*/ground_truth; the
launch file passes no world information to a runtime node; regression: the old per-world canvas parameter is caught);
growing canvas (crop always inside, never shrinks, /map identical cell for cell to the old fixed canvas);
clear_no_return (stops at 10 m, never marks or passes an occupied cell, skips filter-removed and finite rays, clips at
the canvas edge).
GAZEBO-EXECUTED functional checks, folder `validation_logs/20261219/unknown_env/`, all with abort_blacklists_frontier
true (evidence.txt: param True). Load1 at start 0.89 / 10.4 / 13.4 / 11.4 (the previous run's tail; no other
session busy): timing_usable false except u1; no timing number from these runs.
| run | config | coverage | goals S/R/A | collisions | min gap | canvas |
|---|---|---|---|---|---|---|
| u1 | factory default n2 300 s | 61.65 % | 31/5/1 | 0 | 0.100 m | (-2,-2) 640x480 grown |
| u2 | warehouse spread n2 300 s, planning_map | 12.08 % | 0/27/0 | 0 | 0.887 m | (-16,-16) 880x680 |
| u4 | same + clear_no_return | 34.70 % | 32/0/0 (+1 cut off) | 0 | 0.531 m | (-16,-16) 880x680 |
| r2 (earlier) | warehouse spread n2 300 s, planning_map, fixed canvas | 27.75 % | 16/14/6 | 0 | 0.114 m | (-19,-19) 1000x800 |
- u1 vs g1 (60.06 %, 33 S) / r1 (59.42 %, 31 S): consistent. Min gap 0.100 m vs 0.111 m (r1), 0.271 m (g1).
- u2 vs r2: same settings except the growing canvas and the abort black-list (never triggered: no ABORTED). /map
  around robot1 identical to r2 at t = 60 and 70 s (unknown share 0.26 / 0.50 in both). All 27 rejections are the
  explorer's path_is_safe; robot2 had 6 rejections, its goal-area black-list (cleared only on success) then left
  no candidate (48 x no_work). CAUSE NOT ESTABLISHED: one run each; run-to-run variation vs. the canvas change
  cannot be told apart.
- u4: merger.json clear_no_return: 155,344 rays used, 1,269 scans skipped (no raw/filtered pair or no TF at the
  stamp; about 40 % of scans), 81,781 cells cleared at the end. Merger publish mean 150.7 ms, planning part mean
  177.5 ms (loaded machine). Merger at ~52 % of a core during u4 (ps).
- u3 drive-through (planning_map + clear_no_return): rack_door and corridor both FAILED on one criterion only:
  ended 0.295 m from the goal (> 0.25 m). Passed through: closest to centre 0.007 / 0.031 m, min clearance
  0.70 / 0.75 m; 11 legs, all SUCCEEDED; after the final leg the robot stopped 0.295 m short and the next nine
  final legs returned SUCCEEDED in 0.0 s. The track is the SLAM pose (TF map -> base_footprint), not ground truth.
  Hypothesis, NOT verified (planned paths not stored): the Smac path ends short of the goal and the controller's
  0.25 m goal check is against the path end. Evidence gap: the param queries in meta.txt ran before the nodes were
  up ("Node not found"; the ROS 2 daemon still listed the previous run's action server); merger.json confirms
  planning_map true and clear_no_return on.

### 5h. Close-out changes and runs (2026-12-19, uncommitted)
Offline: blacklist_expiry_s (alloc.GoalAreaBlacklist; regression test with robot2's u2 sequence: 7 passed with the
fix, the same test with expiry 0: 1 failed); diagnostic_fixed_canvas (diagnostic only, default empty, command line
only; runtime-priors test exception asserted); clear_no_return pairing by nearest raw stamp within half the measured
scan period, TF at the stamp or the latest transform within 0.1 s, skip reasons counted; drive-through logs per leg
the path end, its distance to the target, and the final pose to the path end. 76 tests passed.
Nav2 (workspace build 3c3db59d): controller_server.cpp:455 `end_pose_ = path.poses.back()`; isGoalReached()
:589-607 compares the robot pose with end_pose_ (not the requested goal). Smac Hybrid `tolerance` is not set in
leader_nav2_params.yaml: default 0.25 m (smac_planner_hybrid.cpp:83).
GAZEBO-EXECUTED, folder `validation_logs/20261219/closeout/` (warehouse spread n2 300 s unless stated):
| run | config | coverage | goals S/R/A/other | collisions | min gap |
|---|---|---|---|---|---|
| v1_grow | planning_map + abort black-list (as u2), growing canvas | 30.82 % | 21/13/0 | 0 | 0.476 m |
| v2_grow | same | 29.39 % | 28/7/0/1 cut off | 0 | 0.441 m |
| f1_fixed, f2_fixed | same + fixed canvas | NOT RUN: manifest.py argparse read "-19,..." as an option (exit 2); fixed, re-run as f1b/f2b | | | |
| b1_factory_best | factory n2 300 s, planning_map + clear_no_return + abort black-list + expiry 120 s | 56.49 % | 26/8/3/1 blocked, 1 cut off | 0 | 0.103 m |
| b2_warehouse_best | same settings | 35.53 % | 31/0/0/1 cut off | 0 | 0.268 m |
- clear_no_return skips: b1 14 of 3299 scans (9 before the first merge, 5 no TF); b2 576 of 3300 (10 before the
  first merge, 566 no TF within 0.1 s, about 17 %). Before the change (u4): 1269 skipped, about 40 %.
- b3 drive-through (planning_map + clear_no_return), result FAILED on the unchanged criterion only: rack_door ended
  0.287 m, corridor 0.283 m from the goal (> 0.25 m); crossed 0.008 / 0.027 m from the centre, min clearance
  0.70 / 0.75 m. Every leg: path end 0.050 / 0.056 m from the target, final pose 0.23-0.24 m from the path end.
  Owner's alternative criterion (logged, not used): ok for both. Evidence now complete (static_layer.map_topic
  /map_planning, merger planning_map and clear_no_return true).
| f1b_fixed | planning_map + abort black-list, DIAGNOSTIC fixed canvas (-19,-19) 1000x800 | 22.05 % | 11/11/0/1 cut off | 0 | 0.372 m |
| f2b_fixed | same | 31.96 % | 27/5/0 | 0 | 0.233 m |
- Growing vs fixed canvas, warehouse spread n2 300 s, planning_map on: growing 12.08 (u2), 30.82, 29.39 %; fixed
  22.05, 31.96 % (and r2 27.75 %, fixed canvas, without the abort black-list). The ranges overlap; u2 is the low
  end of the run-to-run spread, not an effect of the canvas. 3 and 2 (+1) runs: no significance claimed.
  Load1 at f2b start 20.4 (previous run's tail): no timing number from these runs.

### 5i. Phase 2 final checks, warehouse only (2026-12-19, uncommitted at run time)
Owner change of plan: factory dropped from the Phase 2 criteria. Factory runs already made before the change
(`validation_logs/20261219/closeout2/` d1, d2, c1; c2 finished on its own after the runner was stopped) are kept and
not used. Best settings for every check: planning_map, clear_no_return, abort_blacklists_frontier,
blacklist_expiry_s 120, boot_mode scan_limited, warehouse.sdf, spread layout, 300 s.
Code changes before the checks (offline tests: 88 passed, ruff/flake8 clean):
- drive-through verdict = crossed + clearance >= 0.5 m + end within 0.25 m of the last planned path end
  (check_worlds.drive_through_verdict); distance to the requested goal logged; a too-short leg waits up to
  5 x 2 s for the map before "no progress" (phase2_final/drive_through: rack_door failed at 0.6 s after leg 1).
- boot_mode scan_limited (logic.free_along / creep_length, explorer); reverse fallback for a skipped forward nudge
  uses the rear part of the same first scan, same margin and 0.5 m rule, through the ultrasonic supervisor.
- clear_no_return: scans wait (up to 2 s of newer scans) for the TF of their stamp; fallback odom -> lidar at the
  stamp + latest map -> odom, refused when that correction is older than 0.5 s (added after n7, see below).
- alloc.find_frontiers: one-pass replacement of the per-component full-grid scan; identical output on all 264
  saved warehouse maps (n1, n2, b2, u4 coverage snapshots); find_frontiers mean 2.660 s -> 0.013 s (max 5.457 ->
  0.024 s). Tick fixture (extract + rank, n=2 maps, 7 spread starts): old 3.0-5.3 s, new 0.25-0.74 s (indicative,
  measured beside another job). test_fast_frontiers.py (fixture test/fixtures/warehouse_n2_maps.npz).
GAZEBO-EXECUTED, `validation_logs/20261219/phase2_final/` (load1 at start in sequence.log):
| run | load1 | coverage | goals (S/R/A) | collisions | idle share | longest IDLE wait | tick mean | wall/sim | verdict |
|---|---|---|---|---|---|---|---|---|---|
| n1_warehouse_best (old extractor) | 5.75 | 30.63 % | 23/0/0 | 0 | 0.44 | 3.5 s | 1.03 s | 1.01 | pass |
| n2_warehouse_best (old extractor) | 6.44 | 34.94 % | 33/0/0 | 0 | 0.65-0.67 | 14.0 s | 7.99 s | 1.08 | FAIL (idle) |
| n2b_warehouse_best_fastfrontiers | 1.41 | 45.29 % | 36/4/1 | 0 | 0.35-0.44 | 3.5 s | 1.01 s | 1.06 | pass |
| drive_through (old leg logic) | 15.47 | rack_door FAILED (no progress 0.6 s after leg 1), corridor PASSED | | | | | | | FAIL |
| drive_through_b | 8.53 | rack_door PASSED (0.70 m, 0.245 m to path end, 0.306 m to goal); corridor PASSED (0.75 m, 0.242 m, 0.298 m) | | | | | | | pass |
| n1b_warehouse_best_final (final code) | 1.84 | 31.47 % | 24/0/0 | 0 | 0.39 | 2.0 s | 0.35 s | 1.01 | pass |
| n7_warehouse_best | 1.49 (timing counts) | 37.02 % | 1/167/66 | 0 (2 near) | 0.51-0.70 | 5.5 s | 5.43 s wall | 8.39 | FAIL (goals) |
- clear_no_return scans skipped: n2 69.5 % (no TF at arrival) -> n2b 0.6 % (0 no TF). n7 0.1 %, but 10299 of
  10814 poses used a map -> odom correction with mean age 22.6 s (max 117.5 s): wrong; capped at 0.5 s since.
- n7 failure: 167 REJECTED "no Nav2 path" and 66 ABORTED ("Controller patience exceeded" after "Unable to transform
  robot pose": map -> robotK/odom latest 37.9 s when 42.1 s was requested, robot4). SLAM fell behind the simulation;
  Nav2 accepts 0.5 s (transform_tolerance). Load 47-61 on 8 threads during the run; Python nodes (all instances,
  % of one core): team_awareness 121, record 46, merger 38, explorer 30, allocator 27, separation_guard 16; rviz2
  53 and ign gazebo 48 (ps snapshot). Allocator: extract 0.67 s mean; tick 5.43 s wall = about 0.65 s sim.
  Wall time 2524.6 s for 301 sim s. Not run with the age cap.

## 5j. n=7 map->odom lag fix, step 1 (headless + Gazebo real_time_factor 0.1) — GAZEBO-EXECUTED, PARTIAL, FAIL (2026-12-19)
Run: validation_logs/20261219/n7_fix/s1_n7_headless_rtf0.1 (HEADLESS=1, real_time_factor:=0.1, best settings, n=7,
warehouse spread, 300 s limit). Started 21:18:19 at load 0.92; stopped by hand at 21:32 at the owner's request to finish
early, at sim t 71 s (team start 14 s). physics.txt confirms real_time_factor 0.1 accepted.
- map->odom lag (tf_lag.py): every robot max 9.9 s, p95 8.9-9.5 s, mean 4.0-5.4 s, 89-97 % of samples over 0.5 s. Pass rule (all < 0.5 s): FAIL.
- Load 61-89 during the run; wall/sim about 12 (about 14 min wall for 57 s sim).
- Goals: 27 REJECTED, 10 ABORTED, 0 SUCCEEDED.
Conclusion: slowing Gazebo does not reduce the lag; the nodes run at wall rate (slam TF at 50 Hz wall, TF listeners in
every node). Step 2 (lighter SLAM config generated at launch) is needed: values to be PROPOSED, not applied. Phase 2 NOT closed.

## 5k. Step 2 (light SLAM) and sector exploration (Phase 3 D1-D6) — CODE ONLY, NOT RUN IN GAZEBO (2026-12-19)
Offline: colcon build OK; unit tests 99 passed (test_sectors.py 11); flake8 E/F/W/B clean on new files (ruff not
installed; eval/tables.py has 2 older findings). Nothing below has run in Gazebo or been checked in RViz.
- Step 2: slam_profile:=light (config/slam_light.yaml, merged into slam.yaml at launch; default unchanged):
  transform_publish_period 0.02 -> 0.1, minimum_time_interval 0.2 -> 0.5, throttle_scans 1 -> 2. Nav2 transform
  tolerance unchanged. Owner approved applying it ("do both", 2026-12-19). Not yet run: n=7 lag still FAIL (5j).
- Start layout "formation": owner changed circle -> column. Catalogue circle r=1.2 and column at 0.8 m are refused by
  check_layout (start-up drives < 0.6 m apart); column at spacing 2.7 m passes with no problems (place_formation.py,
  centre (10.5, 9.0), heading 0, start clearance >= 1.78 m, 7.2 m free ahead). A column has no lateral slots: n=7 side
  sectors come from the Hungarian tie-break (robot1 FRONT, robot4 FRONT-LEFT, robot7 LEFT, robot5 BACK-LEFT, robot6
  BACK-RIGHT, robot2 RIGHT, robot3 FRONT-RIGHT); n=2 robot1 FRONT, robot2 BACK.
- strategy:=sector (allocator + sector_leader.py), rviz/sector.rviz, video_bag + eval/make_video.sh, SAVE_MAPS=1 map
  save at run end, eval/sector_report.py: written, not run.
- Known open items: done sectors never reopen; docs/ROS_TOPICS.md does not exist (topics documented in the package
  README Nodes table); ffmpeg not installed (make_video falls back to OpenCV mp4v).

## 5l. n=7 map->odom lag fix, step 2 (light SLAM) — GAZEBO-EXECUTED, headless (not checked in RViz) (2026-12-19)
Run: validation_logs/20261219/n7_fix/s2b_n7_headless_rtf0.1_slamlight. Same command as 5j plus slam_profile:=light
(the only change). Started 21:45 at load 1.52; finished 22:39, rc=0, sim 301 s, wall/sim 10.12 (Gazebo paced at
real_time_factor 0.1). Load during the run 3-62.
- An earlier attempt (s2_n7_headless_rtf0.1_slamlight) is INVALID: the overrides were written beside ros__parameters
  and not applied (launch bug, fixed with layouts.merge_ros_params + test/test_slam_profile.py); stopped by hand.
- map->odom lag (tf_lag.py): every robot 1511 samples, max -0.1 s, 0 % over 0.5 s. PASS. Merger pose source
  map_at_stamp 10812, odom_composed 0, map_odom_too_old 0; clear_no_return skipped 0.2 %.
- Goals: 85 SUCCEEDED, 11 REJECTED, 8 ABORTED, 15 BLOCKED, 2 CUT_OFF. Collisions 0, near 0. Claims check: 0 violations.
- Coverage 76.11 % at 300 s. Allocator tick mean 1.55 s, p95 2.42 s, max 8.16 s; extract mean 0.27 s.
- Idle share 0.30-0.45 per robot; mean wait 1.8-3.4 s. Long waits all after t=218 s, when 4 frontiers were left:
  robot4 39.0 s (cause not identified), robot7 27.5 s and robot2 26.5 s (parked conflicts with each other at about
  (18.6, 7.7), plus no_work ticks), robot6 10.5 s, robot1 9.5 s.
- Not yet done: the n=2 confirmation with the same settings (owner's step-1 condition), and a run at real-time factor
  1 to show whether the light profile alone is enough.

## 5m. record.py lost its last map at shutdown — fixed, UNIT TEST ONLY, NOT RUN IN GAZEBO (2026-12-19)
- Cause: the run scripts start record.py with `&`, so Python ignores SIGINT; rclpy raises ExternalShutdownException,
  which was not caught, and the final maps.npz save was skipped (50 of 67 record.log files of 17-19 December).
- Effect: metrics.json of a run can score a map up to 30 s old. 5l above: 76.11 % is the map 15 sim s before the stop;
  78.05 % at the stop (docs/mapping/rescore_at_stop.json). Recorded run folders are unchanged.
- Test: test/test_record_shutdown.py (real record.py process, ROS domain 87, no Gazebo): FAILS on the old code, passes
  on the new code 3 of 3. Full suite: `python3 -m pytest -q test/ -p no:cacheprovider` -> 102 passed.
- Not yet done: a Gazebo run with the fixed recorder (check: maps.npz equals the newest coverage_maps snapshot or later).

## 5n. n=7 from the formation layout, sector strategy, with video — GAZEBO-EXECUTED, headless (not checked in RViz) (2026-12-20)
Kind: FUNCTIONAL CHECK, not a measurement (one run, one layout; not comparable with 5l: layout and strategy differ).
Command: `cd langrobot_mapscale && bash eval/night_formation_video.sh` (default time limit 300 sim s) = the 5l settings
plus layout:=formation strategy:=sector video_bag. Run: validation_logs/20261220/formation_video/
n7_formation_sector_rtf0.1_slamlight (manifest.json: commit 93aa8a6, dirty tree, Gazebo Fortress 6.18.0, seed 0,
layout `formation` sha256 b1592537..., warehouse.sdf sha256 1193a483...). Started 09:48 at load 1.49; finished 10:43,
rc=0, result TIME_LIMIT, sim 301 s, wall 3051 s (wall/sim 10.1). Plateau stop rule did not fire.
- Start: column along y=9.0, x 18.6 -> 2.4, 2.7 m apart; sector plan centred (10.5, 9.0), 7 sectors of 51.4 deg.
- Goals: 104 attempts; 73 SUCCEEDED, 17 REJECTED, 6 ABORTED, 4 BLOCKED, 4 CUT_OFF. Per robot (succeeded): r1 4, r2 21,
  r3 6, r4 4, r5 7, r6 18, r7 13. 3 x "Controller patience exceeded" (robot1 x2, robot4 x1) in launch.log.
- Collisions 0, near 0 (score.py --world worlds/warehouse.sdf -> metrics.json). Closest pair robot1-robot3 0.985 m
  at t=225.9 s.
- Coverage of the true map 63.0 % at the stop (metrics.json). Merged-map-only estimate 47.49 % (run.json; a different
  definition, not comparable).
- map->odom lag (tf_lag.py): every sample -0.100 s, 0 % over 0.5 s, PASS. Every sample being exactly -0.100 s suggests
  slam_toolbox future-dates the transform; the check shows the transform exists, not how fresh it is. Not verified.
- Safety supervisor: 7 stale-sensor events, all at t=4.6-5.0 s (before the sensors published), none later.
- record.py shutdown fix (5m), first Gazebo check: record.log empty (no exception); maps.npz written 37 s after the last
  coverage_maps snapshot (000315) and has more free cells (265063 vs 264642). PASS.
- map_saver failed for /map and /robot7/map (meta.txt); maps.npz, robot_maps/ and map.png were saved.
- Video: n7_formation_sector.mp4 (608 frames, 5 fps, 122 s, 2.5x sim time, OpenCV mp4v, sha256 3d3ba8e0...). Left: RViz
  replay of video_bag (map, sectors, frontiers, goals, plans). Defects: (1) the overhead-camera half barely shows the
  robots (about 330 pixels change between t=15 s and t=300 s; camera at 38 m); (2) the caption says "2x speed-up",
  the video is 2.5x; (3) mp4v does not play in many browsers or slide tools (no ffmpeg here to re-encode to H.264).
- Not yet done: the owner's RViz check (video_bag or the video). Until then this stays "not checked in RViz".

## 5o. Band division (strategy:=bands), T1 baseline and T3 on the owner's warehouse — GAZEBO-EXECUTED; T3 watched live, owner's RViz check pending (2026-12-20)
Kind: FUNCTIONAL CHECK, not a measurement (one run each; T1 and T3 ran on different worlds and are NOT comparable).
Report with the full table and timeline: validation_logs/20261220/bands/REPORT_bands.md.
- T1 baseline: `HEADLESS=1 SAVE_MAPS=1 bash eval/sequence.sh … rviz_check.sh <run> 7 300 world:=warehouse
  layout:=formation strategy:=coop planning_map:=true clear_no_return:=true abort_blacklists_frontier:=true
  blacklist_expiry_s:=120.0 boot_mode:=scan_limited real_time_factor:=0.1 slam_profile:=light`. Run
  validation_logs/20261220/bands/T1_n7_formation_coop_rtf0.1_slamlight (commit d006d70, Gazebo Fortress 6.18.0,
  seed 0). rc=0, TIME_LIMIT, wall 3086 s. Coverage 54.36 %, time to 25/50 % 68/258 s, overlap ratio 0.706,
  collisions 0/0, claim violations 0, TF-lag PASS. robot6 stuck at (-3.6, 10.24) from t~176 s (21 x "Controller
  patience exceeded"). map_saver failed for /robot5/map; maps.npz written.
- T3 main: owner decisions during the session: world = ackermann_simulation/worlds/warehouse.sdf (added as world
  `depot`, sha256 1717f64b...); start = the end poses of the assembly run validation_logs/20261219/
  formation_cli_seed2_l2/20261219_122450_column_n7_sp0.8_l2 (layout depot/assembled_column_08, leader (0, 0) east,
  0.8 m spacing; check_layout overridden by the owner: ALLOW_LAYOUT_PROBLEMS=1, recorded in the manifest); the convoy
  leaves as a train (band_train_gap_m 3.0, commit 78dd4d8). Command: `WORLD=depot LAYOUT=assembled_column_08
  ALLOW_LAYOUT_PROBLEMS=1 RECORD=0 bash eval/bands_watched.sh T3_n7_depot_assembled08w_train_bands_rtf0.1_slamlight`
  (Gazebo GUI + RViz bands.rviz). Started 12:59:38, rc=0, TIME_LIMIT 301 s, wall 3161 s (wall/sim 10.5).
  Coverage 91.14 %, time to 25/50/75/90 % 37/97/192/272 s, overlap ratio 0.909, team path 152.7 m (robot6, robot7
  0 m), collisions 0/0 (min obstacle gap 0.163 m, robot4), claim violations 0, TF-lag PASS (max 0.1 s),
  map_merge_converged false (not investigated). Band sequence in Gazebo: back pair released at 13 s, train left at
  32/35/46 s 3 m apart, leader advanced 6.49 m, BAND1 at 50.1 s, advance 2 blocked by the shelves at 51.1 s ->
  BAND2 and FRONT; back bands empty (robot6/7 help mode from 27 s, never got a goal).
  Mid-run probe (~140 s): SLAM pose vs ground truth <= 0.08 m, 0.3 deg for every robot.
- Video: T3_…/bands_n7.mp4 (610 frames, 5 fps, 122 s, 2.5x sim time, H.264). Screen recording: by the owner.
- Stopped, INCOMPLETE, not results (folders kept): T3 on the package warehouse (wrong world), T3 depot/formation
  (placed column), T3 depot/assembled_column_08 v1 (my error: poses in the leader's SLAM map frame, fixed a7a4da4),
  T3 depot before the train change.
- Not yet done: the owner's RViz check of T3; T4 (formation_west) not run; no same-world comparison.

## 5p. Sector division (strategy:=sector_division), n=7 on the depot — GAZEBO-EXECUTED, headless (not checked in RViz) (2026-12-21)
Kind: FUNCTIONAL CHECK, not a measurement (one run). The earlier sector_division runs of 2026-12-20/21 have no entry here.
Command: `cd langrobot_mapscale && RMW_IMPLEMENTATION=rmw_fastrtps_cpp bash eval/division_go.sh n7_final_r2` (world depot,
layout assembled_column_08 with check_layout overridden, 0.45 m/s, real_time_factor 0.2, limit 300 sim s, stop_rule
completion). Run: validation_logs/20261221/sector_division/n7_final_r2 (manifest.json: branch claude/sector-division,
commit 9341c14, DIRTY tree, Gazebo Fortress 6.18.0, seed 0, layout sha256 e2a431ae..., depot.sdf sha256 1717f64b...).
The code under test is NOT committed: 9341c14 alone does not reproduce this run. `git diff HEAD | sha256sum` before this
entry was 315f8483... (tracked files only; untracked files such as eval/division_go.sh and eval/final_map.py not included).
- Before the run: build OK; `python3 -m pytest -q test/` -> 307 passed.
- Started 21:23:18, rc=0, COMPLETED at 259 sim s, wall/sim 5.76.
- eval/final_map.py: PART DONE, 9 of 9 checks (part_done.json; its thresholds are PROVISIONAL).
- Coverage 99.47 %, free IoU 0.9602, occupied IoU 0.1573; time to 25/50/75/90/95 % 34/49/84/149/199 s.
- Regions: 8 of 8 done. "band 3, right" closed as no_reachable_inside with 0.6 m of frontier left (limit 1.0 m), the
  other 7 fully scanned. Goals 27 inside the robot's own region, 0 outside. Helper of the leader: robot7 from 88 s.
- Goals: 27 granted; 16 SUCCEEDED, 7 REJECTED, 2 ABORTED, 2 BLOCKED. 1 x "patience exceeded" in launch.log.
- Collisions 0, near 0; smallest obstacle gap 0.175 m (robot7). Claim violations 0 (33 grants checked).
- Path: team 127.5 m; r1 32.6, r2 13.0, r3 18.3, r4 17.9, r5 3.2, r6 5.0, r7 37.5 m (uneven).
- map->odom lag: PASS, max 0.1 s (limit 0.5 s). Same caveat as 5n: shows the transform exists, not how fresh it is.
- safety_events.jsonl: 291 entries = 7 "LiDAR stream missing or stale" (one time window, t=6.1-6.9 s, none later) and
  142 status 1 / 142 status 0 entries without detail text (t=6.7-242.8 s; not analysed).
- evidence.txt (21:26, `ros2 node list` / `ros2 topic hz`, wall rates at RTF 0.2): /team/pose 6.1 Hz, /robot1/scan_filtered
  0.93 Hz, /clock 16.6 Hz. /map and /map_planning gave no rate in the probe window; /team/claim_markers and
  /team/allocator_status were reported as not yet published by `topic hz`.
- 39 processes exited with code 1, all after shutdown began, none during the mission.
- Products: collective_map.pgm (sha256 53a624c4...), collective_map.png, all 7 robot maps, sector_division_n7.mp4 (530
  frames, 5 fps, 106 s, 2.5x sim time, sha256 aa09d43e...).
- FAILED first attempt, folder kept: .../sector_division/n7_final (21:02, rc=4 "team never started"). The shell had
  RMW_IMPLEMENTATION=rmw_cyclonedds_cpp; 86 processes ended with "Failed to find a free participant index for domain 77".
  Separate-process test with ROS_LOCALHOST_ONLY=1: CycloneDDS 39 of 45 created, FastRTPS 93 of 95. Why the run failed with
  fewer processes up than 39 is not explained. Fixed after this run (confirmed in Gazebo by 5q):
  rviz_check.sh sets rmw_fastrtps_cpp itself and manifest.py records rmw_implementation (test/test_run_middleware.py:
  4 failed before the fix). This run's own manifest does not contain that field.
- Not yet done: the owner's RViz check (video_bag or the video). Until then this stays "not checked in RViz".

## 5q. Repeat of 5p with the middleware fix (n7_final_r3) — GAZEBO-EXECUTED, headless (not checked in RViz) (2026-12-21)
Kind: FUNCTIONAL CHECK, not a measurement. Command: `cd langrobot_mapscale && bash eval/division_go.sh n7_final_r3` (settings
of 5p). Run: validation_logs/20261221/sector_division/n7_final_r3 (commit 9341c14, DIRTY tree, seed 0, same layout and world
hashes as 5p). Between 5p and this run only the middleware fix, its test and docs were changed. Offline tests: 311 passed.
- Verdict of eval/final_map.py: NOT DONE, 8 of 9 checks. Failed: "mission ended by itself": TIME_LIMIT at 301 sim s.
- Coverage 99.31 %, free IoU 0.964; time to 25/50/75/90/95 % 36/51/81/151/171 s. Regions 8 of 8 done; "band 3, right" closed
  with 0.7 m of frontier left. Goals 25 inside the own region, 0 outside; 22 SUCCEEDED, 2 BLOCKED, 1 ABORTED.
- Collisions 0, near 0; smallest obstacle gap 0.162 m (robot7). TF lag PASS. Team path 132.9 m. Wall/sim 5.68.
- Why it did not end (clock times; team start 14 s, limit 315 s): the completion rule needs 30 allocator reports in a row with
  no frontier offered and no robot driving. "band 3, right" was closed at 178 s, but at 270 s robot3 was granted a new goal
  for a frontier left in it (centroid 14.05, -5.22) and was idle again only at 292.5 s, 22.5 s before the limit. The other
  robots' last goal ended at 276.5 s. In 5p the last robot was idle at 248 s and the mission ended at 275 s. That the mission
  would have completed without the robot3 goal is inferred from these times, not tested.
  Fixed after this run (unit test; first Gazebo run: 5r): DivisionState.filter offers no frontier in a closed region
  (test_leader_orders.py::test_no_frontier_is_offered_in_a_closed_region, 2 failed before the fix; full suite 313 passed).
  Same defect in earlier logs: 6 goals into closed regions (n7_helper1 4, n7_helper1_r2 2), none in the other 2026-12-21
  runs. Those goals also scanned area, so the fix may cost a little coverage: to be checked in the next run.
- Middleware fix (5p): the calling shell had rmw_cyclonedds_cpp; meta.txt and manifest.json record rmw_fastrtps_cpp, 0 domain
  failures, the team started.
- Products: collective_map.pgm (sha256 16a2fdf2...), sector_division_n7.mp4 (611 frames, 122 s, sha256 92ea106d...).
- Not yet done: the owner's RViz check.

## 5r. 5q repeated with the closed-region fix (n7_final_r4) — GAZEBO-EXECUTED, headless (not checked in RViz) (2026-12-21)
Kind: FUNCTIONAL CHECK, not a measurement. Command: `cd langrobot_mapscale && bash eval/division_go.sh n7_final_r4` (settings
of 5p). Run: validation_logs/20261221/sector_division/n7_final_r4 (commit 9341c14, DIRTY tree, seed 0). Between 5q and this run
only the closed-region fix, its test and docs were changed. Offline tests: 313 passed.
- Verdict of eval/final_map.py: PART DONE, 9 of 9 checks. COMPLETED at 293 sim s, 7 s before the limit.
- Coverage 98.86 %, free IoU 0.961; time to 25/50/75/90/95 % 34/59/89/154/214 s. Regions 8 of 8 done; "band 3, right" closed
  with 0.55 m of frontier left. Goals 23, all inside the own region; 16 SUCCEEDED, 3 BLOCKED, 2 ABORTED, 2 REJECTED.
- Collisions 0, near 0; smallest obstacle gap 0.133 m (robot1). TF lag PASS. Claim violations 0. Team path 128.0 m.
- Closed-region fix: 0 of 23 goals went into a closed region. 5p also had 0 without the fix, and the log does not say whether
  the filter had to withhold a frontier, so this run is consistent with the fix but does not prove that it was needed.
- Little time to spare: "band 4, left" (leader robot1) closed at 277 s (clock time; 5p 186 s, 5q 189 s). robot1 had no goal
  from 114 to 158 s (5q: 96 to 138 s), was in robot7's way at about 179 s (make-way goal refused, "no Nav2 path"), then took
  7 more goals from 185 to 263 s (6 SUCCEEDED, 1 REJECTED). Why it got no goal in the first gap was not investigated.
- Products: collective_map.pgm (sha256 ceb069cd...), sector_division_n7.mp4 (599 frames, 120 s, sha256 49154dfd...).
- Not yet done: the owner's RViz check.

## 5s. Reliability fixes, first Gazebo run (n7_rel_r5) — GAZEBO-EXECUTED, headless (not checked in RViz), NOT DONE (2026-12-22)
Kind: FUNCTIONAL CHECK, not a measurement. Command: `cd langrobot_mapscale && VIDEO=0 bash eval/division_go.sh n7_rel_r5` (settings of
5p). Run: validation_logs/20261222/sector_division/n7_rel_r5, commit 4d4a810, clean tree. Offline simulations ran at low priority on the
same computer (wall/sim 7.49 instead of 5.7).
Why: across the 2026-12-21 sector_division runs 50 goals ended ABORTED (most of them next to a parked teammate or wedged), 213 were
refused, and in 5q / 5r the leader had no goal for 42-44 s because of the helper's visit goal.
- Verdict: NOT DONE, 5 of 9 checks. TIME_LIMIT at 301 sim s, coverage 95.09 %, regions 6 of 8, "band 3, right" closed with
  3.55 m of frontier left. Collisions 0, near 0, smallest obstacle gap 0.138 m (robot6). TF lag PASS.
- What worked: 0 goals ABORTED; the helper was not held once; robot2 was refused a parking place on robot6's reserved route.
- What failed, fixed afterwards: (1) the helper's FRONTIER claim still starved the leader (41 s): claims of different regions now keep
  1.2 m, not 3 m; (2) a goal area blocked by a teammate stayed black-listed for 120 s and the region was closed: now 10 s;
  (3) robots 1 and 6 blocked each other 0.7 m apart for the last 60 s: now one moves and the other waits.

## 5t. All reliability fixes (n7_rel_r6b) — GAZEBO-EXECUTED, headless (not checked in RViz), PART DONE (2026-12-22)
Kind: FUNCTIONAL CHECK, not a measurement (one run). Command: `cd langrobot_mapscale && VIDEO=0 bash eval/division_go.sh n7_rel_r6b`
(settings of 5p). Run: validation_logs/20261222/sector_division/n7_rel_r6b.
CODE: the installed build was commit c2f7bc2; the manifest wrongly names 88379b8 (a second build overlapped; found by comparing
the installed files). Since then manifest.py refuses a build that is not the source tree.
- Verdict of eval/final_map.py: PART DONE, 9 of 9 checks. COMPLETED at 218 sim s, 82 s before the limit.
- Coverage 99.33 %, free IoU 0.960; time to 25/50/75/90/95 % 23/33/63/108/153 s. Regions 8 of 8 done. Division at 54 s (clock).
- Goals: 20 granted, 16 SUCCEEDED, 3 BLOCKED, 1 REJECTED, 0 ABORTED. The leader was never without a goal while its region was open.
- Collisions 0, near 0; smallest obstacle gap 0.106 m (robot1, 125 s, planned path around the crate at (19.3, 3.9); 0.133 m at the
  same place in 5r). TF lag PASS. Allocator tick 284 ms on average (5p: 1346 ms, 5r: 1356 ms).
- Compared with 5p / 5q / 5r (259 s / time limit / 293 s) the mission was shorter; several things changed at once and there is one
  run, so this shows that the fixes work together, not how much each one gives.

## 5u. Repeat (n7_rel_r7) — GAZEBO-EXECUTED, headless (not checked in RViz), NOT DONE (2026-12-22)
Kind: FUNCTIONAL CHECK, not a measurement. Command: `cd langrobot_mapscale && VIDEO=0 bash eval/division_go.sh n7_rel_r7`. Run:
validation_logs/20261222/sector_division/n7_rel_r7 (commit in its manifest.json; the installed build equals it).
- Verdict: NOT DONE, 8 of 9 checks. TIME_LIMIT at 301 sim s. Coverage 99.12 %, 95 % at 143 s, 8 of 8 regions done (last one at
  285 s, clock). Collisions 0, near 0, smallest obstacle gap 0.168 m (robot6). TF lag PASS.
- 5 goals ABORTED, all next to an obstacle 0.35-0.49 m away (robot1 at the front wall, robot6 at a rack leg), 4 of them the second
  or third try from the same place. robot1 backed out, but its last frontier stayed black-listed until its next success: no
  goal from 134 to 255 s. The cooperative phase then started for 1.1 m of frontier.
- Fixed afterwards: a robot that has moved since its failure may try again (allocator.forgive), it frees itself after the first
  failure, frontier scraps below 1.5 m per region do not start the second phase.

## 5v. Start from a wedge (n7_wedge_w1) — GAZEBO-EXECUTED, headless (not checked in RViz), NOT DONE (2026-12-22)
Kind: FUNCTIONAL CHECK, not a measurement. Command: `cd langrobot_mapscale && VIDEO=0 LAYOUT=formation:wedge:0.9@-1,1,0 bash
eval/division_go.sh n7_wedge_w1`. Run: validation_logs/20261222/sector_division/n7_wedge_w1 (commit in manifest.json = installed build).
- Verdict: NOT DONE, 7 of 9 checks. TIME_LIMIT at 301 sim s, coverage 99.45 % (95 % at 189 s), 7 of 8 regions. Collisions 0, near 0,
  smallest obstacle gap 0.154 m. TF lag PASS. The start from another formation works; the mission is too slow.
- Cause 1: the leader started 3 m in front of a 1 m wide object at (2.75, 1.0); the division at 37 s took it for the front wall. The last
  band was 19 m long and left to the leader and one helper. Fixed afterwards: measure.front_wall (a wall is wide).
- Cause 2: three robots of the wedge (0.64 m apart) refused each other's routes for 60 s (25 x BLOCKED, 16 make-way moves BLOCKED):
  R_PARK 0.90 m is larger than the spacing. Fixed afterwards: 0.75 m (the old value) when the planner found no other way.

## 5w. A robot dies in the middle of the mission (n7_fail_f1) — GAZEBO-EXECUTED, headless (not checked in RViz) (2026-12-22)
Kind: FUNCTIONAL CHECK, not a measurement. Command: `cd langrobot_mapscale && VIDEO=0 FAIL=robot4@60 bash eval/division_go.sh n7_fail_f1
400` (settings of 5p, limit 400 s). At 60 sim s after the team start every process of robot4 was killed (injected_failure.json); its
body stayed in the hall. Run: validation_logs/20261222/sector_division/n7_fail_f1 (commit 9a0d6a0 = installed build).
- COMPLETED at 252 sim s. Coverage 99.56 %, 8 of 8 regions. Collisions 0, near 0, smallest obstacle gap 0.164 m (robot1).
- robot4 was declared lost at 81 s (clock; killed at about 73 s), its goal was released and robot7, the nearest finished robot, took
  over "band 2, left" in the same second and finished it at 125 s.
- The run's own checklist printed NOT DONE for two checks: transform lag (max 9.9 s) and maps saved. Both are robot4 only: the other
  six robots have max 0.1 s and all their maps. final_map.py now leaves a robot out that was killed on purpose; with that rule all
  9 checks pass (computed afterwards, the files of the run are unchanged).

## 5x. Third depot repeat (n7_rel_r8) — GAZEBO-EXECUTED, headless (not checked in RViz), NOT DONE (2026-12-22)
Kind: FUNCTIONAL CHECK, not a measurement. Command: `cd langrobot_mapscale && VIDEO=0 bash eval/division_go.sh n7_rel_r8`. Run:
validation_logs/20261222/sector_division/n7_rel_r8 (commit f0fc823 = installed build).
- Verdict: NOT DONE, 7 of 9 checks. TIME_LIMIT at 301 sim s, coverage 98.76 % (95 % at 159 s), 7 of 8 regions. Collisions 0, near 0,
  smallest obstacle gap 0.162 m (robot6). TF lag PASS. 0 goals ABORTED, 13 BLOCKED.
- Causes, fixed afterwards: (1) an idle robot crept (nudge, new in 5t's follow-up) into the lane of the robot at work in the same region,
  tight corner at (20.9, -2.6), and both blocked each other from 249 s on; (2) the reservation book expected 0.25 m/s (value for
  nav_speed 0.3) while the robots drive 0.45 m/s, so its crossing times were wrong.
- n2_rgbd_c1 (never started: source newer than the build, refused by manifest.py) and n2_rgbd_c2 (launch refused itself: wrong check in
  the camera code, stopped by hand) are NOT results; folders kept.

## 5y. Wedge start, repeated with the fixes (n7_wedge_w2) — GAZEBO-EXECUTED, headless (not checked in RViz), PART DONE (2026-12-22)
Kind: FUNCTIONAL CHECK, not a measurement. Command: `cd langrobot_mapscale && VIDEO=0 LAYOUT=formation:wedge:0.9@-1,1,0 bash
eval/division_go.sh n7_wedge_w2 400`. Run: validation_logs/20261222/sector_division/n7_wedge_w2 (commit e5b7f4c = installed build).
- COMPLETED at 218 sim s. Coverage 98.36 % (95 % at 140 s), free IoU 0.957, 8 of 8 regions of the final division. Collisions 0, near 0,
  smallest obstacle gap 0.101 m (robot5). TF lag PASS. 23 goals: 18 SUCCEEDED, 2 BLOCKED, 2 REJECTED, 1 ABORTED.
- The object 3 m ahead of the leader was not taken for the front wall; the division was corrected at 68 s when the wall was seen.
- The run's own checklist printed NOT DONE ("11 of 8 regions done"): it counted 3 regions closed before the corrected division. Fixed in
  final_map.py; computed again from the unchanged run files, all 9 checks pass.

## 5z. Depth camera instead of the LiDAR, first Gazebo runs (n2_rgbd_c3..c5) — GAZEBO-EXECUTED, headless, all stopped by hand, NOT RESULTS (2026-12-22)
2 robots, depot, sensor:=rgbd (87 deg, 6 m), real_time_factor 0.6. They show that the chain works (Gazebo depth image -> depth_scan.py
-> SLAM, Nav2, safety supervisor, exploration) and what the position is worth. Robot1's error against the ground truth:

| Run | Position from | Error |
|---|---|---|
| c3 | slam_toolbox scan matching as for the LiDAR | 1.9 m, 47 deg after 10 s of driving |
| c4 | the same, held close to the odometry | 1.5 m, 26 deg after about 200 s (its odometry at that moment: 0.25 m, < 1 deg) |
| c5 | wheel odometry only | at most 0.35 m, but the heading 23 deg wrong at 211 s, after tight curves |

Consequences in the code: no scan matching for depth cameras (config/slam_depth.yaml), wheel speed + IMU yaw rate as odometry
(launch file odometry_filter), and no hall division: a forward camera cannot measure the hall behind the rear robots; robot2's
region lay behind it and it got no goal in 200 s. Camera teams use the cooperative allocation from the start.

## 5aa. Fourth depot repeat (n7_rel_r9) — GAZEBO-EXECUTED, headless (not checked in RViz), NOT DONE (2026-12-22)
Kind: FUNCTIONAL CHECK, not a measurement. Command: `cd langrobot_mapscale && VIDEO=0 bash eval/division_go.sh n7_rel_r9`. Run:
validation_logs/20261222/sector_division/n7_rel_r9 (commit fdd20a0 = installed build).
- Verdict: NOT DONE, 7 of 9 checks. TIME_LIMIT at 301 sim s, coverage 99.02 % (95 % at 184 s), 7 of 8 regions. Collisions 0, near 0,
  smallest obstacle gap 0.107 m (robot1). TF lag PASS.
- Cause: the wall test added after 5v (measure.front_wall, first version) took crates and rack legs 4 m ahead of the leader for the
  front wall: front at u = 7.4 m instead of 22 m, bands of 3.8 m, robots 1 and 5 drove 62 m and 59 m, the others 5-9 m.
- Fixed afterwards: the wall must stop the rays on both sides of the heading; tested with exact scans along the leaders' ways in depot.sdf
  and warehouse.sdf (test_front_wall_along_a_leaders_way). A wall seen more than 3 m behind the first one corrects the division.

## 5ab. Fifth depot repeat (n7_rel_r10) — GAZEBO-EXECUTED, headless (not checked in RViz), all 9 checks pass, 1 NEAR-COLLISION (2026-12-22)
Kind: FUNCTIONAL CHECK, not a measurement. Command: `cd langrobot_mapscale && VIDEO=0 bash eval/division_go.sh n7_rel_r10`. Run:
validation_logs/20261222/sector_division/n7_rel_r10 (commit 113c90f = installed build).
- Verdict of the script: PART DONE (what is left is the owner's RViz check). COMPLETED at 213 sim s, coverage 99.72 %, 8 of 8 regions, TF lag PASS.
- Collisions 0, near-collisions 1 (gap < 0.10 m): robot3 passed the crate at (13.14, -1.27) with 0.052 m at t = 141 s. The checklist
  only counts collisions, so this does not show in its verdict.
- Cause: route through the 0.94 m gap between two crates in a tight curve. The robot's centre came within 0.17 m of the crate corner although
  the planner keeps 0.26 m: the path follower cuts such curves by about 0.07 m (offline model) and the position was up to 0.10 m wrong.
- Changed afterwards: PLANNER_RADIUS_M 0.26 -> 0.30 m. CORRECTION (same day): the route test first quoted here (10 routes, all found) was not
  repeatable because of the planner fault of 5af. That fault did not cause this near-collision: robot3's planner had the right radius in this run
  (map before configuration); robots 1 and 2 had the halved one.

## 5ac. Four camera robots (n4_rgbd_c6, c7) — GAZEBO-EXECUTED, headless, both stopped by hand, NOT RESULTS (2026-12-22)
- c6: imu_broadcaster could not be activated, the simulated robot had no IMU sensor. Added at launch.
- c7: (1) robots standing still turned by up to 124 deg in the estimate: gz_ros2_control looks for the IMU by name in the whole world, so all robots
  read robot1's gyro. Each robot now has its own sensor name (simulation only; physical robots have one controller each).
  (2) the gyro's bias turned standing robots by 1 deg in 25 s. imu_bias.py now measures the bias at every stop, also on physical robots.

## 5ad. Sixth depot repeat (n7_rel_r11) — GAZEBO-EXECUTED, headless (not checked in RViz), NOT DONE: 1 COLLISION (2026-12-22)
Kind: FUNCTIONAL CHECK, not a measurement. Command: `cd langrobot_mapscale && VIDEO=0 bash eval/division_go.sh n7_rel_r11`. Run:
validation_logs/20261222/sector_division/n7_rel_r11 (commit 88c8a63 = installed build, planner radius 0.30 m).
- Verdict: NOT DONE, 7 of 9 checks. COMPLETED at 279 sim s, coverage 99.78 % (95 % at 107 s), 7 of 8 regions, TF lag PASS.
- **Collisions 1, near-collisions 2**: robot1 touched the contact block `stairs` of depot.sdf at t = 125.9 s and stayed there. At 153-160 s its
  wheels turned against the block; its position estimate then went 1.36 m and 104 deg wrong. Nothing detects that yet.
- Cause: depot.sdf has a solid block of 1.30 x 0.60 x 0.50 m for the stairs, while the drawn stairs are an overhang (steps from about 0.45 m
  height, open below). The front 0.28 m of the block has nothing at LiDAR height (0.214 m) and the front 0.40-0.43 m nothing at the height of the
  ultrasonic sensors (0.07-0.10 m). They reported CLEAR up to the contact. No run has this part of the block in its map; earlier runs
  passed by chance. The world file was NOT changed (owner's world; its hash is part of every manifest).
- The same comparison explains the near-collision of 5ab: at LiDAR height the crate at (13.14, -1.27) is up to 0.15 m smaller than its pallet. Over
  all crates: up to 0.11 m, one side 0.19 m.
- The Tugbot at (2.78, 1.00) is not part of this comparison (its mesh was not examined).
- Checked and not changed: the controller's own collision check. Real controller_server, kinematic robot, LiDAR cast in the true map, 4 grid
  positions, 3 paths (no Gazebo): for visible obstacles it stops with at least 0.146 m to spare.
- Changed afterwards: the stairs' block (owner's decision, 5af) and the planner's turning radius (5af). robot1, which hit the block, had
  the halved radius in this run.

## 5ae. Four camera robots, first complete run (n4_rgbd_c8) — GAZEBO-EXECUTED, headless (not checked in RViz), NOT DONE (2026-12-22)
Kind: FUNCTIONAL CHECK, not a measurement. Command: `cd langrobot_mapscale && VIDEO=0 N=4 SENSOR=rgbd LAYOUT=formation:column:1.0@0,0,0
bash eval/division_go.sh n4_rgbd_c8 700`. Run: validation_logs/20261222/sector_division/n4_rgbd_c8 (commit 88c8a63 = installed build).
- Verdict: NOT DONE. TIME_LIMIT at 701 sim s, coverage 97.02 % (75 % at 355 s, 90 % at 470 s, 95 % at 685 s), free IoU 0.884.
  Collisions 0, near-collisions 0, smallest obstacle gap 0.139 m, TF lag PASS. Cooperative from the start, no regions.
- Position error against the ground truth: at most 0.63 / 1.00 / 0.86 / 1.17 m and 7 / 5 / 10 / 7 deg (robots 1 to 4). The maps are visibly less
  exact than with the LiDAR (free IoU 0.96 there). Nothing corrects this drift (ADR 0002).
- 36 of 104 goals REJECTED, 33 of them "no Nav2 path": 24 times robot4 stood too close to an obstacle to plan at all ("Starting point in lethal
  space"); others may come from the planner fault of 5af. A robot in this place now creeps to the free side at once (escape_direction).

## 5af. The planner's turning radius was halved in most mapping runs so far — found with the real planner_server, no Gazebo (2026-12-22)
- SmacPlannerHybrid converts `minimum_turning_radius` into cells once, when it is configured, with the costmap's resolution at that time
  (0.1 m, leader_nav2_params.yaml). When the first map arrives, the static layer switches the costmap to the map's 0.05 m. From then on 0.8 m
  means 0.4 m. Shown with one planner_server and the true depot map: map before activation: curves of at least about 0.9 m; map after activation
  (as in most of our mapping runs, see below): down to 0.40 m. The robot turns 0.601 m at best, so it cannot follow such a route and leaves it in curves.
- Fixed for nav_team_map (strategy sector_division): costmap resolution 0.05 m, turning radius 0.70 m, clearance 0.30 m.
- NOT changed: runs without nav_team_map (the campaigns behind comparison.md) and the B1 leader (langrobot_bringup) have the same two values
  in the same file. Counted in the logs by the order of `Configured plugin GridBased` and the first `Resizing costmap` (robot1 or the leader;
  a sample of logs, more than one log per run possible): mapping runs of 18 to 21 December 74 affected, 17 not; logs with a formation leader
  26 affected, 168 not, 6 unclear. Which runs these are, and what it did to their results, was not examined.
- With the correct radius 2 of 10 test routes in the depot are not possible (start facing a wall or between rack legs).
- depot.sdf: the contact block of the stairs is now 0.32 m deep instead of 0.60 m, as the drawing at LiDAR height (owner's decision 2026-12-22).
  The world hash changes; earlier depot runs are not strictly comparable with later ones.

## 5ag. Start-up as on physical robots, against the simulator (n2_split_s1) — GAZEBO-EXECUTED, headless (not checked in RViz), all 9 checks pass (2026-12-22)
Kind: FUNCTIONAL CHECK, not a measurement. Command: `cd langrobot_mapscale && VIDEO=0 N=2 SPLIT=1 LAYOUT=formation:column:1.0@0,0,0 bash
eval/division_go.sh n2_split_s1 700`. Run: validation_logs/20261222/sector_division/n2_split_s1 (commit 4455cf6 = installed build, LiDAR).
- Each robot (`mode:=robot`), the team nodes (`mode:=station`) and the simulator (`mode:=gazebo`) were separate launches on ONE computer.
- Verdict of the script: PART DONE (what is left is the owner's RViz check). COMPLETED at 371 sim s, coverage 99.46 %, 3 of 3 regions.
  Collisions 0, near-collisions 0, smallest obstacle gap 0.207 m, TF lag PASS, position error at most 0.19 m.
- NOT shown by this: several computers, a real network, `hardware:=true`, real sensors. Nothing has run on a robot.

## 5ah. Depot repeat with the corrected planner and stairs (n7_rel_r12) — GAZEBO-EXECUTED, headless (not checked in RViz), all 9 checks pass (2026-12-22)
Kind: FUNCTIONAL CHECK, not a measurement. Command: `cd langrobot_mapscale && VIDEO=0 bash eval/division_go.sh n7_rel_r12`. Run:
validation_logs/20261222/sector_division/n7_rel_r12 (commit b405407 = installed build, world depot.sdf sha256 09557131...).
- Verdict of the script: PART DONE (what is left is the owner's RViz check). COMPLETED at 284 sim s, coverage 99.63 % (90 % at 124 s, 95 % at
  154 s), 8 of 8 regions, TF lag PASS. Time limit of the run: 300 s, so only 16 s were left.
- Collisions 0, near-collisions 0, smallest obstacle gap 0.222 m. No goal was ABORTED and no plan refused for its start; 4 goals "no Nav2 path".
- Not faster than n7_rel_r10 (213 s): robot1's goals were BLOCKED 4 times between 93 and 136 s by robot6, which held its lane for 76 s.
- One run with this build; n7_rel_r13 repeats it.

## 5ai. Another world: 4 robots in warehouse.sdf (n4_warehouse_w1) — GAZEBO-EXECUTED, headless (not checked in RViz), all 9 checks pass (2026-12-22)
Kind: FUNCTIONAL CHECK, not a measurement. Command: `cd langrobot_mapscale && VIDEO=0 N=4 WORLD=warehouse LAYOUT=formation bash
eval/division_go.sh n4_warehouse_w1 900`. Run: validation_logs/20261222/sector_division/n4_warehouse_w1 (commit b4c6c46 = installed build, LiDAR).
- Verdict of the script: PART DONE (what is left is the owner's RViz check). COMPLETED at 797 sim s (limit 900), coverage 99.87 % (90 % at 462 s,
  95 % at 492 s), 5 of 5 regions, free IoU 0.962, TF lag PASS. The regions were finished at 589 s; the rest ran as cooperative exploration.
- Collisions 0, near-collisions 0, smallest obstacle gap 0.226 m. 95 goals SUCCEEDED, 5 REJECTED, 3 BLOCKED, 0 ABORTED. Position error at
  most 0.33 m and 3.2 deg.
- The allocator needed 0.64 s per tick on average and 1.6 s at the 95th percentile (planned: 1 s) in this larger world.
- One run. factory_large.sdf has not been run in Gazebo with this strategy.

## 5aj. Second depot repeat with the corrected planner and stairs (n7_rel_r13) — GAZEBO-EXECUTED, headless (not checked in RViz), all 9 checks pass (2026-12-22)
Kind: FUNCTIONAL CHECK, not a measurement. Command: `cd langrobot_mapscale && VIDEO=0 bash eval/division_go.sh n7_rel_r13`. Run:
validation_logs/20261222/sector_division/n7_rel_r13 (commit 994da06 = installed build, world depot.sdf sha256 09557131...).
- Verdict of the script: PART DONE (what is left is the owner's RViz check). COMPLETED at 225 sim s, coverage 99.70 % (90 % at 98 s, 95 % at 113 s),
  8 of 8 regions, free IoU 0.968, TF lag PASS. Collisions 0, near-collisions 0, smallest obstacle gap 0.198 m.
- Goals: 14 SUCCEEDED, 2 BLOCKED, 6 REJECTED, 1 ABORTED.
- With 5ah this makes 2 of 2 depot runs with this build that pass. That is too few for a success rate.

## 5ak. Where sector division stands after the night of 2026-12-22
GAZEBO-EXECUTED, headless, one run each, none checked in RViz. "Pass" = all 9 checks of the script.

| What | Run | Result |
|---|---|---|
| 7 robots, depot, final build | n7_rel_r12, r13 | pass, pass (284 s, 225 s) |
| 4 robots, warehouse, final build | n4_warehouse_w1 | pass (797 s) |
| 2 robots, started as on physical robots | n2_split_s1 (before 5af) | pass (371 s) |
| 7 robots, wedge start | n7_wedge_w2 (before 5af) | pass (218 s); w1 not |
| 7 robots, robot4 killed at 60 s | n7_fail_f1 (before 5af) | completed, 252 s; passes when the killed robot is left out |
| 4 robots, depth cameras, final build | n4_rgbd_c9 (5al, added later) | pass (824 s); c8 (before 5af) NOT DONE, 97.02 % at 701 s |
| 7 robots, depot, earlier builds | r5, r6b, r7, r8, r9, r10, r11 | 2 of 7 pass (r6b, r10); r11 with a collision |

PLANNED (offline, eval/fastsim_batch.py all, final code): 48 of 48 missions, 0 contacts (fastsim/final_1: 41, stopped by a time limit of the
calling shell; final_2: the other 7). fastsim has its own simple planner: it does not test the change of 5af.

NOT RUN: factory_large.sdf in Gazebo; more than 4 camera robots; other start formations with the final build; B0 and B1 after this night's
changes (only ackermann_hardware of their packages changed); anything on a physical robot.

## 5al. Four camera robots with the final build (n4_rgbd_c9) — GAZEBO-EXECUTED, headless (not checked in RViz), all 9 checks pass (2026-12-22)
Kind: FUNCTIONAL CHECK, not a measurement. Command: `cd langrobot_mapscale && VIDEO=0 N=4 SENSOR=rgbd LAYOUT=formation:column:1.0@0,0,0
bash eval/division_go.sh n4_rgbd_c9 900`. Run: validation_logs/20261222/sector_division/n4_rgbd_c9 (commit 8499d6c = installed build, corrected stairs).
- Verdict of the script: PART DONE (what is left is the owner's RViz check). COMPLETED at 824 sim s (limit 900), coverage 98.46 %, free IoU 0.898,
  collisions 0, near-collisions 0, smallest obstacle gap 0.108 m (robot1), TF lag PASS. Position error at most 1.08 m and 7.1 deg.

| | n4_rgbd_c8 (5ae) | n4_rgbd_c9 |
|---|---|---|
| 75 / 90 / 95 % coverage | 355 / 470 / 685 s | 201 / 371 / 471 s |
| end | 97.02 % at the 701 s limit | 98.46 %, completed at 824 s |
| goals | 43 SUCCEEDED, 36 REJECTED, 10 ABORTED, 11 BLOCKED | 61, 39, 6, 2 |
| "Starting point in lethal space" / "no valid path found" in the log | 35 / 32 | 12 / 66 |

  Not a controlled comparison: planner, escape rule and world changed together, the time limit was longer, one run each.
- OPEN: robot2 got no goal after 313 s and robot4 none after 367 s (allocator: 0 candidates for them with 12 or more frontiers left); robots 1 and 3 did the
  last 450 s alone. dispatch_nudges moves an idle robot on only when it works in a hall region; camera teams have none. Why no goal was reachable
  from their places was not examined.

## 5am. A third world and a row start: 7 robots in factory.sdf (n7_factory_w1) — GAZEBO-EXECUTED, headless (not checked in RViz), NOT DONE (2026-12-22)
Kind: FUNCTIONAL CHECK, not a measurement. Command: `cd langrobot_mapscale && VIDEO=0 WORLD=factory LAYOUT=row_default bash
eval/division_go.sh n7_factory_w1 900`. Run: validation_logs/20261222/sector_division/n7_factory_w1 (commit 50ff40f = installed build, LiDAR).
- Verdict: NOT DONE, 8 of 9 checks. Ended by itself at 425 sim s, coverage 98.98 % (90 % at 176 s, 95 % at 206 s), 7 of 8 regions, free IoU 0.958,
  TF lag PASS. Collisions 0, near-collisions 0, smallest obstacle gap 0.223 m.
- Cause: three specks of 0.6 m at shelf edges in 'band 3, right' had been looked at 2 to 4 times and were offered to nobody any more
  (limit 2), but still counted as work left, so the region could not close. Fixed afterwards (allocator.work_gains); the checklist names the
  length given up per region (`given_up_m`). As first committed this also let such a region pass as 'fully scanned'; corrected at 5ao: 1 m or
  more given up fails that check, the same limit as before. The run was not repeated with the fix yet.
- robot7's position estimate was up to 1.5 m wrong for about 5 s (201-206 s) in a long uniform aisle, then right again.
- factory_large.sdf was not run: warehouse.sdf is made from it (worlds/make_worlds.py).

## 5an. Third depot repeat (n7_rel_r14) — GAZEBO-EXECUTED, headless (not checked in RViz), all 9 checks pass (2026-12-22)
Kind: FUNCTIONAL CHECK, not a measurement. Command: `cd langrobot_mapscale && VIDEO=0 bash eval/division_go.sh n7_rel_r14`. Run:
validation_logs/20261222/sector_division/n7_rel_r14 (commit beccf4c = installed build: with the walled-in rule and the slip watch).
- Verdict of the script: PART DONE (what is left is the owner's RViz check). COMPLETED at 227 sim s, coverage 99.44 % (90 % at 92 s, 95 % at 137 s),
  8 of 8 regions, free IoU 0.965, TF lag PASS. Collisions 0, near-collisions 0, smallest obstacle gap 0.242 m. 0 goals ABORTED.
- The slip watch reported nothing (no false alarm); no wheel slipped in this run, so its reaction is still untested in Gazebo.
- Depot runs since the planner and stairs corrections (5af): r12, r13, r14, 3 of 3 pass.

## 5ao. One robot lost during the mission, current build (n7_fail_f2) — GAZEBO-EXECUTED, headless (not checked in RViz), 8 of 9 checks (2026-12-22)
Kind: FUNCTIONAL CHECK, not a measurement. Command: `cd langrobot_mapscale && VIDEO=0 FAIL=robot4@60 bash eval/division_go.sh n7_fail_f2 400`.
Run: validation_logs/20261222/sector_division/n7_fail_f2 (commit 4cb9e92 = installed build). All programs of robot4 were killed at 60 s.
- COMPLETED at 241 sim s, coverage 99.11 % (90 % at 110 s, 95 % at 135 s), 8 of 8 regions closed. Collisions 0, near-collisions 0, smallest obstacle gap
  0.183 m. TF lag and saved maps pass when robot4 is left out. robot4 was noticed as lost and robot5 finished its region.
- NOT passed: 'every region fully scanned'. In 'band 4, right' 1.15 m of frontier at the crates near (15.8, -1.9) was given up after two looks
  (limit 1 m). The console of the run says PART DONE: the checklist of that moment did not count given-up frontiers. It does now
  (final_map.region_full); r12, r13, r14, the warehouse and the camera run keep 9 of 9 with it.
- OWNER'S DECISION later the same day: frontier given up after two looks is allowed when the coverage is at least 98 %, and is listed with its place.
  By this rule the run counts as 9 of 9 (rescored). The rule was made after this result was known. No other run's verdict changes.

## 5ap. Wedge start, current build (n7_wedge_w3) — GAZEBO-EXECUTED, headless (not checked in RViz), all 9 checks pass (2026-12-22)
Kind: FUNCTIONAL CHECK, not a measurement. Command: `cd langrobot_mapscale && VIDEO=0 LAYOUT=formation:wedge:0.9@-1,1,0 bash
eval/division_go.sh n7_wedge_w3 400`. Run: validation_logs/20261222/sector_division/n7_wedge_w3 (commit 057d049 = installed build).
- Verdict of the script: PART DONE (what is left is the owner's RViz check). COMPLETED at 233 sim s, coverage 99.65 % (90 % at 104 s, 95 % at 144 s),
  8 of 8 regions, nothing given up, free IoU 0.969, TF lag PASS. Collisions 0, near-collisions 0, smallest obstacle gap 0.131 m (robot3).

## 5aq. Start-up as on physical robots, repeated with a current build (n2_split_s2) — GAZEBO-EXECUTED, headless (not checked in RViz), all 9 checks pass (2026-12-22)
Kind: FUNCTIONAL CHECK, not a measurement. Command: `cd langrobot_mapscale && VIDEO=0 N=2 SPLIT=1 LAYOUT=formation:column:1.0@0,0,0 bash
eval/division_go.sh n2_split_s2 700`. Run: validation_logs/20261222/sector_division/n2_split_s2 (commit f6b4885 = installed build, LiDAR).
- Verdict of the script: PART DONE (what is left is the owner's RViz check). COMPLETED at 277 sim s, coverage 99.52 % (90 % at 136 s, 95 % at 176 s),
  3 of 3 regions, nothing given up, free IoU 0.969, TF lag PASS. Collisions 0, near-collisions 0, smallest obstacle gap 0.177 m.
- The limits of 5ag hold: one computer, no real network, no hardware.

## 5ar. n7_rel_r15 — VOID, the simulation never started (2026-12-22)
Stopped by hand after about 15 min. No robot drove, so this says nothing about the mission software. gz_ros2_control asked for robot1's description 0.5 s after
"service not available, waiting again", the answer never came, and it blocked Gazebo's start-up (seen in 1 of about 25 runs of the day). The run script now gives
up after 400 s (healthy starts: at most 187 s), keeps the try as <name>_nostartK and starts the run again, at most twice (eval/sequence.sh,
test_sequence.py). Physical robots do not use gz_ros2_control.

## 5as. Fourth depot repeat since the planner correction (n7_rel_r16) — GAZEBO-EXECUTED, headless (not checked in RViz), all 9 checks pass, 6 s before the limit (2026-12-22)
Kind: FUNCTIONAL CHECK, not a measurement. Command: `cd langrobot_mapscale && VIDEO=0 bash eval/division_go.sh n7_rel_r16`. Run:
validation_logs/20261222/sector_division/n7_rel_r16 (commit 8f6ed86 = installed build).
- Verdict of the script: PART DONE (what is left is the owner's RViz check). COMPLETED at 294 sim s (limit 300), coverage 98.98 % (90 % at 99 s, 95 % at
  154 s), 8 of 8 regions, nothing given up, free IoU 0.959, TF lag PASS. Collisions 0, near-collisions 0, smallest obstacle gap 0.157 m (robot6).
- Slow end: from 130 s to 280 s robot1 and its helper robot6 worked in 'band 4, right' almost only in turns: each blocked the other's way twice
  (make-way moves, one of 25 s), 1 goal ABORTED, 2 without a path. Not changed.
- Depot runs since 5af: r12 284 s, r13 225 s, r14 227 s, r16 294 s: 4 of 4 pass, mean 258 s, sd 37 s (builds differ slightly). Two of four came
  within 16 s of the 300 s limit, so a run that misses it is to be expected now and then.

## 5at. Factory repeat with the closing rule fixed (n7_factory_w2) — GAZEBO-EXECUTED, headless (not checked in RViz), all 9 checks pass (2026-12-22)
Kind: FUNCTIONAL CHECK, not a measurement. Command: `cd langrobot_mapscale && VIDEO=0 WORLD=factory LAYOUT=row_default bash
eval/division_go.sh n7_factory_w2 900`. Run: validation_logs/20261222/sector_division/n7_factory_w2 (commit 006ac88 = installed build, LiDAR).
- Verdict of the script: PART DONE (what is left is the owner's RViz check). COMPLETED at 671 sim s (limit 900), coverage 99.63 % (90 % at 376 s, 95 % at
  411 s), 8 of 8 regions, free IoU 0.958, TF lag PASS. Collisions 0, near-collisions 0, smallest obstacle gap 0.202 m (robot7).
- Given up after two looks and listed (owner's rule): 1.15 m in 'band 2, right' at (17.5, 8.4) and (18.0, 8.7).
- Much slower than n7_factory_w1 (425 s, but 7 of 8 regions). 75 % coverage came at 281 s instead of 151 s. OPEN, not changed:
  * 12 goals in a row for robot7 between 319 and 409 s, all for the frontier at (15.7, 0.9), had no path (spots along the wall, y = 0.63 m). The refused
    spot is avoided, the frontier is not. 19 of 88 goals were REJECTED in total.
  * robots 2, 4 and 6 drove 10 to 21 m, robots 1 and 3 139 m each: the owner's rule keeps finished robots in their regions.
  * the allocator needed 0.71 s per tick on average and 3.4 s at the 95th percentile (n7_factory_w1: 0.49 / 1.1 s); planned: 1 s. Cause not examined.

## 5au. Factory with the refusal and decision-time fixes (n7_factory_w3) — GAZEBO-EXECUTED, headless (not checked in RViz), all 9 checks pass (2026-12-22)
Kind: FUNCTIONAL CHECK, not a measurement. Command: `cd langrobot_mapscale && VIDEO=0 WORLD=factory LAYOUT=row_default bash
eval/division_go.sh n7_factory_w3 900`. Run: validation_logs/20261222/sector_division/n7_factory_w3 (commit a81094c = installed build, LiDAR).
- Verdict of the script: PART DONE (what is left is the owner's RViz check). COMPLETED at 575 sim s, coverage 99.07 %, 8 of 8 regions, TF lag PASS.
  Collisions 0, near-collisions 0, smallest obstacle gap 0.175 m (robot7). Given up and listed: 0.6 m at (17.6, 8.3).

| | n7_factory_w2 (5at) | n7_factory_w3 |
|---|---|---|
| mission time / 90 % / 95 % coverage | 671 / 376 / 411 s | 575 / 316 / 361 s |
| goals REJECTED | 19 of 88 | 8 of 67 |
| allocator tick mean / 95th percentile | 0.71 / 3.4 s | 0.32 / 0.56 s |

  One run each. n7_factory_w3 had no cooperative phase; the slowest ticks of n7_factory_w2 fell into that phase, so the gain there is shown only by
  the replay on recorded maps (all seven robots: about 1.6 s to 1.1 s, and less because resting robots are left out).
- OPEN: at about 240 s robot1's position slipped by 0.76 m along x while it drove in the long aisle at y = 18 to 19 m (walls parallel to the way: the scan
  matcher cannot tell the place along the aisle). It stayed 0.45 to 0.75 m wrong to the end; its map is 0.48-0.58 m off the others' (they agree
  within 0.1 m), and the free IoU of the merged map is 0.949 instead of 0.958. n7_factory_w1 had the same with robot7 for 5 s (5am). So 2 of 3
  factory runs. No contact followed.

## 5av. Position jump in long aisles: cause and fix — real slam_toolbox on recorded drives, NO GAZEBO RUN YET (2026-12-22)
- Cause of the slip in 5au: a false loop closure. loop_match_maximum_variance_coarse was 3.0, so a place that is uncertain along the aisle was accepted.
- Replay (scans cast in the true map from the recorded true track, odometry with small errors, speed 5x): n7_factory_w3 robot1 to 300 s, 3 seeds: 3.0
  jumps 0.61 to 0.92 m at 251 s in 3 of 3 (Gazebo: 0.8 m at 250 s); 0.3 and 0.05 never, largest error 0.14 m. Higher response limits did not help.
- 10 whole drives in factory, warehouse and depot: 3.0 jumped in 2, 0.3 in none. Largest error with 0.3: 0.35 m; warehouse robot1 became worse (0.14 -> 0.29 m).
- In the code: LOOP_MATCH_VARIANCE_M2 = 0.3, strategy sector_division only. Also new: a mission whose regions are all closed ends after 10 quiet
  allocator reports instead of 30. Both are unit-tested only.
- OPEN: comparison of div_help_mode leader (owner's rule) with share, offline; n7_rel_r17 (commit a81094c, before these two changes) not yet recorded.

## 5aw. n7_rel_r17 — INVALID (TF lag), and the helper rule compared offline (2026-12-22)
- n7_rel_r17 (depot, commit a2e0469): the TF-lag check failed (9.9 s), so the run does not count for or against the code. Slam replays, a build and offline
  missions ran on the same computer during it (wall/sim 12.1 instead of 5.7). As recorded: TIME_LIMIT at 301 s, 93.2 %, 5 of 9 checks, 46 goals ABORTED,
  collisions 0, near-collisions 0. To be repeated with nothing else running.
- PLANNED (offline fastsim, one mission each), div_help_mode leader (owner's rule) / share (every finished robot may help), mission time [s]:
  depot 266 / 233, depot wedge 279 / 282, warehouse 399 / 339, factory 446 / 318, halls s1 161 / 166, s3 144 / 171, s6 189 / 166. Mean 269 / 239.
  Faster in 4 of 7, slower in 3. Not changed: it is the owner's rule.

## 5ax. State when the owner stopped the runs (2026-12-22, 21:21)
- n7_factory_w4 — VOID: killed from outside at about 441 s of the mission when the desktop session that had started it ended. No verdict. n7_factory_w5 was stopped by
  the owner before the simulation started.
- So these changes have NO finished Gazebo run: LOOP_MATCH_VARIANCE_M2 (5av), the shorter final wait (5av), the walled-in rule with camera robots, the
  worlds factory_real and factory_plant.
- Not run: depot repeat (r17 was invalid, 5aw), 4 camera robots, div_help_mode share, factory_real, the offline suite on the final code.

## 5ay. Realistic factory, every finished robot may help, long-aisle fix (n7_real_all1) — GAZEBO-EXECUTED, headless (not checked in RViz), 8 of 9 checks (2026-12-22)
Kind: FUNCTIONAL CHECK, not a measurement. Command: `cd langrobot_mapscale && VIDEO=0 WORLD=factory_real LAYOUT=row_default ARGS=div_help_mode:=share
bash eval/division_go.sh n7_real_all1 900` (combination asked for by the owner). Run: validation_logs/20261222/sector_division/n7_real_all1 (commit 37e2f9d).
- COMPLETED at 660 sim s (limit 900), coverage 99.99 %, 8 of 8 regions, free IoU 0.969, TF lag PASS. Collisions 0, near-collisions 0, smallest obstacle gap
  0.157 m (robot1). Given up and listed: 0.6 m at (29.2, 13.1).
- NOT passed: 'no robot sent to another region (only the helper / the leader)'. That check is the owner's earlier rule, which this run switches off on
  purpose. The checklist was not changed.
- Long aisles: no position jump; largest error 0.28 m (n7_factory_w3: 0.83 m, wrong to the end). One run; the replay (5av) is the stronger evidence.
- Against n7_factory_w3 (5au; same contact outlines, simple shapes, helper rule 'leader'), one run each, three things changed at once:

| | n7_factory_w3 | n7_real_all1 |
|---|---|---|
| 90 % / 95 % coverage | 316 / 361 s | 250 / 310 s |
| last region closed (allocator time) | 568 s | 427 s |
| mission ended | 575 s | 660 s |
| coverage | 99.07 % | 99.99 % |
| distance of the team | 401 m | 492 m |

- The mission ended later although the regions closed earlier: 2.6 m of frontier turned up in closed regions, and the cooperative phase took 233 s for
  it. The allocator needed 1.9 s per tick at the 95th percentile.

## 5az. New standard: every finished robot may help — offline only, NO GAZEBO RUN of this version yet (2026-12-22)
- Owner's decision after 5ay: div_help_mode share is the default (launch file, rviz_check.sh, DivisionState). Also new: a robot without a region takes frontiers
  that turned up in closed regions while others still work (cleanup_regions); a robot is called off when the frontier of its claim is gone for 3 ticks
  (call_off); the cooperative phase ends after 10 quiet allocator reports when no frontier is left.
- Checklist: in this mode the last check is 'no robot sent away from an unfinished region'. n7_real_all1 rescored: 9 of 9. The rule was made after that result.
- PLANNED (offline fastsim, fastsim/share_1): 50 of 50 missions, 0 contacts. Mean mission time of the 49 different missions 210.0 s (fastsim/final_4) -> 188.4 s; 31 faster,
  15 slower. Depot 266 -> 191 s, factory 446 -> 366 s, warehouse.sdf 419 -> 335 s; worst: hall s4 161 -> 192 s. The shorter final wait (5av) is part of the difference.
- 459 unit tests pass.

## 5ba. Warehouse with the new standard rule (n7_rel_r18) — GAZEBO-EXECUTED, headless (not checked in RViz), NOT DONE (2026-12-22)
Kind: FUNCTIONAL CHECK, not a measurement. Command: `cd langrobot_mapscale && VIDEO=0 bash eval/division_go.sh n7_rel_r18`. Run:
validation_logs/20261222/sector_division/n7_rel_r18 (commit 6d13e62 = installed build, depot.sdf, div_help_mode share).
- Verdict: NOT DONE, 7 of 9 checks. TIME_LIMIT at 301 sim s, 7 of 8 regions, coverage 99.28 % (90 % at 129 s, 95 % at 149 s), TF lag PASS. Collisions 0,
  near-collisions 0, smallest obstacle gap 0.156 m (robot5). r12 to r16 needed 225 to 294 s.
- Cause: the new call_off rule (5az). It took a frontier for mapped when none was left within 1.5 m of its old centre; a partly mapped frontier shrinks and
  its centre moves by 2 to 3 m. 10 robots were called off, 6 of them with a frontier within 3 m; robot7 lost 49 s and robot2 42 s in the last region.
  fastsim did not show it (5az: depot 191 s).
- Also: ranking took 0.72 s per tick on average (n7_rel_r16: 0.14 s), because idle robots looked for clean-up work every second.
- Changed afterwards: a robot is called off only when no frontier is left within 6 m (on this run's maps: 3 of the 10); robots without clean-up work
  are looked at every third tick. Offline fastsim/share_2: 50 of 50, 0 contacts. NOT yet run in Gazebo.

## 5bb. Warehouse with the corrected call-off rule (n7_rel_r19) — GAZEBO-EXECUTED, headless, NOT checked in RViz (2026-12-22)
Kind: FUNCTIONAL CHECK, not a measurement (one run). Command: `cd langrobot_mapscale && VIDEO=0 bash eval/division_go.sh n7_rel_r19`. Run:
validation_logs/20261222/sector_division/n7_rel_r19 (commit 7c03adf = installed build, depot.sdf, 7 robots, div_help_mode share).
- Verdict: 9 of 9 checks (script: PART DONE, the RViz check by the owner is open). COMPLETED at 194 sim s, 8 of 8 regions, coverage 99.44 %, free IoU 0.9613,
  TF lag PASS, 0 collisions, 0 near-collisions, smallest obstacle gap 0.152 m (robot5), largest position error 0.25 m (robot5).
- Same world and robots before: r10, r12, r13, r14, r16 passed; r12 to r16 took 225 to 294 s with older code. n7_rel_r18 (5ba) missed the limit. One run is no proof of a speed-up.
- Called off: 2 robots (r18: 10). Allocator tick 0.45 s mean, 0.87 s p95 (r18: 0.91 / 1.51 s).
- When the mission ended two robots were still finishing; the recorded maps show no frontier with work left from 200 s on.
- Replaces the invalid n7_rel_r17. The factory (n7_real_all1, 5ay) ran before the clean-up and call-off changes and was not repeated with them.

---

# Formation assembly (branch feature/formation-assembly, its own section numbers)

## 5bc. Vertical or horizontal division: is the leader's choice the best one? — PLANNED (offline, eval/fastsim.py), NOT RUN IN GAZEBO (2026-12-23)
Question: `div_direction:=auto` (ADR 0003) against `vertical` and `horizontal`. 120 missions, all ended by themselves, 0 contacts, coverage at least 98.0 %.
Repeats: seeds 1 to 4 with `--pose-error 0.03`. The leader's choice comes from one `auto` mission per hall (direction_suite_1). Raw data:
validation_logs/20261223/direction_noise_1, direction_noise_2, direction_suite_2 (table, judge.py). Equivalent command:
`python3 eval/direction_check.py --suite --repeats 4 --jobs 6 --out <new folder>` (this form of the tool was written during the test and not run as such).

Average ± standard deviation of 4 missions per direction, in seconds.

| hall | vertical | horizontal | better | leader chose | result |
|---|---|---|---|---|---|
| warehouse | 219 ± 52 | 185 ± 23 | horizontal (not clear) | horizontal | right, but within chance |
| warehouse, wedge start | 228 ± 62 | 202 ± 18 | horizontal (not clear) | horizontal | right, but within chance |
| warehouse, 4 robots | 289 ± 48 | 195 ± 9 | horizontal | vertical | 48 % slower |
| factory | 354 ± 32 | 466 ± 45 | vertical | horizontal | 32 % slower |
| factory, 4 robots | 310 ± 41 | 415 ± 27 | vertical | vertical | right |
| plant | 743 ± 80 | 688 ± 55 | horizontal (not clear) | horizontal | right, but within chance |
| long hall 21 | 203 ± 10 | 194 ± 19 | horizontal (not clear) | horizontal | right, but within chance |
| square hall 21 | 145 ± 15 | 138 ± 28 | horizontal (not clear) | horizontal | right, but within chance |
| wide hall 21 | 141 ± 12 | 139 ± 23 | horizontal (not clear) | horizontal | right, but within chance |
| long hall 22 | 160 ± 10 | 232 ± 43 | vertical | horizontal | 44 % slower |
| square hall 22 | 148 ± 24 | 191 ± 28 | vertical | vertical | right |
| wide hall 22 | 217 ± 62 | 157 ± 49 | horizontal (not clear) | vertical | 38 % slower, within chance |
| long hall 23 | 230 ± 24 | 196 ± 18 | horizontal | horizontal | right |
| square hall 23 | 149 ± 12 | 152 ± 15 | vertical (not clear) | horizontal | 2 % slower, within chance |
| wide hall 23 | 159 ± 17 | 180 ± 41 | vertical (not clear) | vertical | right, but within chance |

The leader chose the better direction in 10 of 15 halls. The difference is larger than chance in 6 halls; there it was right in 3. Average time lost against the better direction: leader 11 %, always vertical 10 %, always horizontal 10 %.

- NOT PASSED: the choice is no better than a fixed direction. The default stays vertical.
- CORRECTION: the first check with one mission per direction (direction_suite_1) said 9 of 15 and called two times within 3 % equal. That limit was far
  too small: the standard deviation between repeats is 9 to 80 s.
- fastsim has no real SLAM, planner or controller; how large the differences are in Gazebo is not known.

## 5bd. First horizontal division in Gazebo, first run from the clean folder (n7_clean_auto1) — GAZEBO-EXECUTED, headless (not checked in RViz), NOT DONE (2026-12-23)
Kind: FUNCTIONAL CHECK, not a measurement. Command: `./langrobot explore --direction auto --name n7_clean_auto1` in clean_dev (commit 9bb6db8, clean tree).
Warehouse (depot), 7 robots, column 0.8 m, LiDAR, real_time_factor 0.2, limit 300 s. Run: validation_logs/20261223/sector_division/n7_clean_auto1.
- The leader measured the hall and chose **horizontal** (shorter estimated time). Lanes, owners and goals inside the lanes worked.
- Verdict of the script: NOT DONE, 7 of 9 checks. TIME_LIMIT at 301 s, 7 of 8 areas done; coverage 99.76 %, free IoU 0.97, 95 % after 170 s, 0 collisions,
  1 near-collision (robot2, 0.098 m to an obstacle), TF lag pass.
- Cause of the lost time: robots 3 and 4 stood boxed in between teammates in the start column (0.75 m apart). Five goals in a row were refused with "no
  Nav2 path" (t = 80 to 107 s), then the rule "5 failures, rest 120 s" parked them until 227 and 238 s, although robot2 had left at about 105 s.
  Corrected in health.py (the count starts again and the rest ends when a teammate beside the robot has moved), unit test only.
- That the horizontal division is slower than the vertical one does not follow from this single run (vertical, n7_rel_r19: 194 s).

## 5be. One camera robot, first run (n1_rgbd_w1) — GAZEBO-EXECUTED, headless (not checked in RViz), STOPPED (2026-12-23)
Command: `DEV_BAG=1 ./langrobot explore --robots 1 --sensor rgbd --time 2000 --name n1_rgbd_w1` in clean_dev (commit e2875b7). Warehouse,
real_time_factor 0.6. Stopped by hand after about 730 s simulated because the robot made no progress. No result, no coverage claim.
- Position with the new odometry (ADR 0004), first 622 s, 92 m driven: error mean 0.09 m, largest 0.14 m; heading mean 0.7 deg.
  The recordings before it (n4_rgbd_c8/c9, old filter) had 0.37 m mean, 1.15 m largest.
- Fault 1: the robot circled around goals for 153 s and 112 s, and reached others up to 75 deg off the wanted heading (the camera sees 43 deg to each side).
  Cause: `nav_team_map:=auto` is off for one robot, and with it the correction of the planner's turning radius: the path lengths of the run fit
  curves of 0.40 m, the robot turns 0.60 m. planner_server alone with the correction, same map and goals: headings right (10 deg mean).
- Fault 2: nothing noticed that a goal was missed; only the 150 s time limit ended it. New finish line (langrobot_mapscale/arrival.py).
- Corrected with regression tests (test_launch_modes.py, test_arrival.py); the correction is NOT RUN in Gazebo at this point.

## 5bf. One camera robot, second run (n1_rgbd_w2) — GAZEBO-EXECUTED, headless (not checked in RViz), STOPPED (2026-12-23)
Command: `DEV_BAG=1 ./langrobot explore --robots 1 --sensor rgbd --time 2000 --name n1_rgbd_w2` in clean_dev (commit 22aff2a), warehouse, RTF 0.6.
Stopped by hand after about 1120 s simulated: the robot had been creeping to and fro in an aisle for 200 s. No coverage claim.
- The corrections of 5be work: heading at the goal 13 deg off on average in the first 10 goals (before 33 deg), distance to the goal about 0.1 m, no circling.
- Position error over 195 m: mean 0.04 m, largest 0.11 m; heading mean 0.4 deg.
- New fault: "no Nav2 path" for every goal from an aisle of 1.5 m. Rebuilt from the recording: marks of the planner's obstacle layer 5 to 10 cm beside the
  walls, which a forward camera never clears. The real planner_server with these marks: 0 of 12 goals from the places of the run, 10 of 12 from 3 m
  farther back; without the marks 10 of 12 from the places of the run.
- Corrected: camera robots plan on the merged map without that layer (the collision check while driving keeps the sensor); after two creeps without a
  plan a robot backs out as far as its map is free, 3 m at most. Regression tests test_back_out.py, test_launch_modes.py. NOT RUN in Gazebo yet.

## 5bg. One camera robot, third run (n1_rgbd_w3) — GAZEBO-EXECUTED, headless (not checked in RViz), STOPPED (2026-12-23)
Command as 5bf with `--time 1800 --name n1_rgbd_w3` (commit 6177cb5). Stopped by hand after about 11 minutes: the fault below was understood. No coverage claim.
- 4 of 17 goals ended 56 to 93 deg off: Nav2's goal checker only looks at the distance to the last pose, so a robot that crosses its goal at the start of a
  loop "arrives" at once. In n1_rgbd_w2 the same happened 4 times in 37. Corrected: tolerance 0.05 m for camera robots, the finish line ends the goal.
- New for camera robots: the choice of a goal counts the loop it needs (alloc.rank curve_radius, curves.py). PLANNED (offline fastsim), 6 pairs with and without:
  5 faster, mean 59 s less (one robot 952 / 988 s, two 536 / 517 and 521 / 479, seven warehouse 522 / 480 and 473 / 368, seven factory 637 / 455).
  Few samples; chance alone moves such times by 10 to 60 s.

## 5bh. One camera robot, fourth run (n1_rgbd_w4) — GAZEBO-EXECUTED, headless (not checked in RViz), STOPPED (2026-12-23)
Command as 5bg with `--video --name n1_rgbd_w4` (commit 7cc47c5). Stopped by hand at about 1130 s simulated, 437 m2 known, one corner of the hall left. No coverage claim.
- The corrections of 5bf and 5bg work: 62 of 62 goals that ended as reached looked past by less than 43 deg, 9 deg on average; no standstill in an aisle.
- Position error until 940 s: 0.14 m at most. After that up to 0.64 m, heading 3 to 4 deg wrong. Cause, replayed from the recording (wheels, gyro, scans): at 906 s the
  robot stood in front of an oblique crate; 24 pictures of the same crate counted as 24 walls and replaced the known wall direction (0.3 deg) by -3.5 deg. From
  then on real walls (true direction 0.0 deg) turned the right heading wrong. The same relearning happened in n1_rgbd_w2 and w3 (30 deg) without damage.
- Corrected: a refused wall counts once per 0.3 m driven, so learning again needs 7 m of agreement. Replay (OFFLINE, real recordings) of n1_rgbd_w4: heading at most
  2.7 instead of 3.8 deg, position at most 0.32 instead of 0.48 m, no wrong relearning in any of the three. The mean position error is not better in the replay
  (w2 0.07 / 0.04, w3 0.12 / 0.09, w4 0.18 / 0.09 m, new / old): the first direction, learned from the first walls, was up to 0.7 deg wrong and now stays.
  More walls for the first learning (3 to 96) gave no consistent gain. NOT RUN in Gazebo yet.
- Loops in the choice of goals (5bg), more PLANNED pairs with refusals and position noise, without / with: two robots 521 / 479, 569 / 574 s; seven, warehouse
  473 / 368, 445 / 351; seven, factory 492 / 462. All 9 pairs: 7 faster, mean 53 s less. (The first pair of two robots and of seven in the warehouse are already in 5bg; the comparison was cut short.)

## 5bi. One camera robot, fifth run (n1_rgbd_w5) — GAZEBO-EXECUTED, headless, COMPLETED by itself (owner's RViz check open) (2026-12-23)
Command: `DEV_BAG=1 ./langrobot explore --robots 1 --sensor rgbd --time 1800 --name n1_rgbd_w5 --video` in clean_dev (commit 8f1cae0), warehouse, RTF 0.6.
Evidence: validation_logs/20261223/sector_division/n1_rgbd_w5 (metrics.json, map.png, collective_map.pgm, sector_division_n7.mp4, dev_bag).
- COMPLETED after 1405 s simulated, coverage 98.64 %, way 295 m, 0 collisions, 0 near-collisions, smallest gap to an obstacle 0.148 m, 101 goals.
- 90 % of the hall after 474 s, 95 % after 734 s; the rest went into the gaps between the racks, which a camera only sees from the front. One run, no repeat.
- Position error mean 0.20 m, at most 0.36 m; heading mean 0.5, at most 3.3 deg. Walls appear twice in the map, about 0.2 m apart. Cause, replayed from the
  recording: at 330 s one surface that is 2.7 deg off was seen in 40 pictures from nearly the same place, and the filter took them for 40 measurements.
- Corrected after this run: a wall counts as a new measurement only after 1 m of driving, standing still counts nothing. Replay (OFFLINE, real recordings) of
  n1_rgbd_w2 to w5: worst heading 2.1 instead of 3.2 deg, largest position error 0.26 instead of 0.34 m, mean over the runs 0.10 instead of 0.12 m.

## 5bj. Two camera robots: completed; seven camera robots: two stopped runs (2026-12-23)
**n2_rgbd_w1 — GAZEBO-EXECUTED, headless, COMPLETED by itself, 9 of 9 checks (owner's RViz check open).**
Command: `DEV_BAG=1 ./langrobot explore --robots 2 --sensor rgbd --time 1500 --name n2_rgbd_w1 --video` in clean_dev (commit ca2e6ef), warehouse, RTF 0.6.
Evidence: validation_logs/20261223/sector_division/n2_rgbd_w1 (metrics.json, part_done.json, map.png, sector_division_n7.mp4, dev_bag).
- 831 s simulated, coverage 99.40 %, 90 % after 319 s, team way 337 m, 0 collisions, 0 near-collisions, smallest gap to an obstacle 0.121 m.
- Position error mean 0.13 / 0.23 m, at most 0.28 / 0.39 m; heading at most 2.5 / 2.6 deg. One run; n1_rgbd_w5 (1405 s) had an older odometry filter.

**n7_rgbd_wedge_w1 — GAZEBO-EXECUTED, INVALID, stopped at about 50 s.** Seven cameras, RTF 0.2, raw sensor recording and video at the same time: load 76 on 8 cores,
transforms up to 19 s late, gyro messages missing from 29 s on. All robots stopped by themselves (no odometry without gyro). The command now uses RTF 0.15 for more than
four camera robots and the run is repeated without the two recordings.

**n7_rgbd_wedge_w2 — GAZEBO-EXECUTED, STOPPED at about 130 s.** `./langrobot explore --robots 7 --sensor rgbd --formation wedge --distance 1.0 --time 1000` (commit 4a820cc, RTF 0.15).
Transforms on time (0 samples late), position errors at most 0.12 m, but 6 goals aborted: "collision ahead" where nobody was.
- Cause: Nav2's local obstacle layer forgets a mark only when a ray passes through it. A forward camera does not look there again, so teammates stayed as ghosts.
  Shown with the real controller_server alone: a teammate that drove away stays at every old place for good.
- Corrected for camera robots: teammates come from a grid that is drawn anew 5 times a second (`/<robot>/team_grid`, static layer). Same test: only the present place is
  occupied, and a wall in front of the camera is still entered. What the camera sees of a teammate is now taken from its reported pose (up to 0.4 m wrong), as it already
  was in the planner; the separation guard and the ultrasonic supervisor are unchanged. LiDAR robots are unchanged. Tests test_team_grid.py, test_launch_modes.py.

## 5bk. Seven camera robots, warehouse, wedge (n7_rgbd_wedge_w4) — GAZEBO-EXECUTED, headless, COMPLETED by itself, 9 of 9 checks (owner's RViz check open) (2026-12-23)
Command: `./langrobot explore --robots 7 --sensor rgbd --formation wedge --distance 1.0 --time 1000 --name n7_rgbd_wedge_w4` in clean_dev (commit 9e92fe1).
Evidence: validation_logs/20261223/sector_division/n7_rgbd_wedge_w4 (metrics.json, part_done.json, map.png, collective_map.pgm). No video, no raw sensor recording.
- 449 s simulated, coverage 99.21 %, free IoU 0.961, team way 400 m, 0 collisions, 0 near-collisions, smallest gap 0.102 m, transforms at most 0.1 s late.
- 90 % of the hall after 163 s, 95 % after 178 s; the last 4 % took 271 s (gaps between the racks, seen only from the front).
- Position error over the mission: robot means 0.03 to 0.12 m, largest 0.24 m; heading at most 2.5 deg.
- The correction of 5bj works: 4 goals aborted in the whole mission, against 6 in the first 130 s of n7_rgbd_wedge_w2.
- The simulation speed was changed by hand during the run (0.15 at the start, then 0.18, 0.21, 0.25; 0.23 reached; physics.txt). No sample was late afterwards.
- n7_rgbd_wedge_w3 before it does NOT COUNT: the computer was restarted at about 39 s simulated.
- One, two and seven camera robots in this hall: 1405, 831, 449 s. One run each; the one-robot run had an older odometry filter and the start formations differ,
  so this is not a controlled comparison. Seven camera robots in the factory: NOT RUN (waits for the owner's permission).

## 5bl. Pictures for a 2D-to-3D model — PLANNED (offline) and node tests; Gazebo check stopped before the start, NOT A RESULT (2026-12-23)
- Offline missions (`eval/fastsim.py --pictures`, 7 robots, factory, double column 1.0 m, one each), pieces of outline finished of those possible:
  two side cameras 1013 of 1032 (98 %), 580 s, 0 contacts; one side camera 977 of 1029 (95 %), 624 s; two side cameras without the picture round 752 of 1023
  (74 %), 495 s. With 10 cm position offsets and 5 % refused goals 1206 of 1286 (94 %) at 522 s, stopped by hand, not finished.
  Data: validation_logs/20261223/camera_offline/pictures and pictures_2. A camera straight ahead stood still at 65 % with the first version of the planner.
- Fault found on the way: the planner offered places that a car cannot leave again; the allocator refused them for ever. Corrected (views.can_leave), regression test.
- picture_recorder.py alone, with made-up pictures and transforms 0.4 s late: every pose exact, colours and depth right, 24 of 24 told to the team.
- n7_pictures_check1 (Gazebo, commit b395567): stopped at about 8 s simulated, before the robots drove, because the owner wants to be asked before every run.
  Colour and depth pictures arrived in pairs with the same time stamp (0 without a partner). Nothing else is shown by it.
- Slip check (slip.py), replay of five recordings of camera robots with true poses, no teammate in view: mismatch at most 0.03 m (limit 0.6 m). The false alarm of
  n7_rgbd_wedge_w4 at 293 s came with a right position; its scans were not recorded, so a teammate in front of the camera is the likely cause, not a proven one.

## 5bm. Short check with pictures, 7 robots, factory (n7_pictures_check2) — GAZEBO-EXECUTED, the team NEVER STARTED, NOT A RESULT (2026-12-23)
Command: `./langrobot explore --robots 7 --sensor rgbd --pictures --world factory --formation double_column --distance 1.0 --time 100 --name n7_pictures_check2` (commit 95dea59).
Three starts (folders _nostart1, _nostart2 and n7_pictures_check2, the last stopped by hand). First time ever that camera robots started in the factory.
- _nostart1: the controller spawner of robot 1 lost one answer and gave up. Corrected: it is started again, at most 3 times (unit test).
- _nostart2: all 7 robots, their controllers, Nav2 and all 14 picture cameras came up, but nobody got ready. Cause: from the start places nothing stands within the
  6 m of the depth camera; slam_toolbox gives a map the size of what it has hit, so all seven maps were 0 x 0 and there was no merged map. fastsim did not show it: it
  counts such a view as free floor. Corrected: the merger now does the same (merger.py no_return_free, camera robots only; LiDAR robots unchanged).
- Checked without Gazebo with the real programs of one robot (launch file, station + robot1) over an empty floor: before, own map 0 x 0, no merged map, never ready,
  0 m; after, ready at 7 to 8 s, 2 m start drive and 4 of 4 goals reached in 90 s. NOT RUN in Gazebo yet.
- The first pictures (14, one per camera): racks visible to the top shelf, exact depth fits. A point light that Gazebo marks in green lies at pixel 66.2 / 264.6; the
  saved camera pose predicts 67.3 / 264.6. These markers are now switched off in the world file (no light and no shape changed).
- Computer: 34 % of the processor free during the start with 14 picture cameras, transforms on time. While driving: not measured yet.

## 5bn. First full runs with pictures, one front camera (n7_pictures_check3, front1 to front3) — GAZEBO-EXECUTED, all STOPPED, NOT RESULTS (2026-12-23)
Command for front3 (commit 7d195c3): `./langrobot explore --robots 7 --sensor rgbd --pictures --world factory --formation double_column --distance 1.0 --time 1500 --name n7_pictures_front3`
- check3: the team starts in the factory (the correction of 5bm works: ready at 7 s). Stopped at 45 s: the owner's robot has one camera, in front (ADR 0006).
- front1: stopped at 100 s, the worn steel was missing (a git merge had put it into the plant world). front2: never started, twice: 72 shared-memory files left behind by
  stopped runs; most messages were lost. They are now removed before every run (eval/preflight.sh).
- **front3**: 760 s simulated, 0 late transforms, position error at most 0.15 m, 2694 pictures, 1024 of 1210 possible surfaces from enough sides (85 %). Stopped, because
  1. more than half of the goals were refused (127 of 256 at 711 s): the planner knew forward driving only. The real planner alone, on the refused goals: forward only 17 of
     73 get a path, with reverse gear 73 of 76. Camera robots now have a reverse gear (launch nav_reverse, legs.py);
  2. 18 m2 outside the hall were free floor: closer than 0.3 m to a wall every ray said "nothing in range" (depthscan). Too near is now unknown.
- Pictures of front3 (data set of 2618 of them, eval/pictures_dataset.py): the same point in two pictures 2 mm apart with true poses, 17 mm with the robots' own (medians);
  floor height 1 mm; racks seen by at least 3 pictures: 87 % below 1.0 m, 87 % to 2.1 m, 74 % to 3.2 m, 50 % above.
- Checked without Gazebo: one robot with all its real programs in the true map of the factory (tools hall_test), 0.4 of real time. From the aisle where robot 7 was stuck 10 of 11
  goals (the first one refused); turning in front of a wall 10 of 10 with 3.8 m backward; no contact. NOT RUN in Gazebo yet.

## 5bo. Full run with reverse gear, first try (n7_pictures_front4) — GAZEBO-EXECUTED, STOPPED at about 310 s, NOT A RESULT (2026-12-23)
Same command as 5bn, commit 493e69c. The robots: 77 goals reached, 2 refused, 12 blocked by a teammate, 3 aborted (front3: more goals refused than reached); 411 surfaces
finished at 306 s (front3: 209 at 303 s). One run each, stopped early: not a comparison. The recorder died at 165 s: the merger had sent a map of 480 rows and announced 500.
Corrected with a regression test that fails with the old merger; the recorder now skips such a message.

## 5bp. Seven camera robots take pictures of the factory (n7_pictures_front5) — GAZEBO-EXECUTED, headless, COMPLETED by itself, 9 of 9 checks, 3 NEAR-COLLISIONS (owner's RViz check open) (2026-12-23)
Command: `./langrobot explore --robots 7 --sensor rgbd --pictures --world factory --formation double_column --distance 1.0 --time 1500 --name n7_pictures_front5` in clean_dev
(commit 4893e73). Evidence: validation_logs/20261223/sector_division/n7_pictures_front5 (metrics.json, part_done.json, map.png, pictures/report.json, pictures/split.json).
- 1007 s simulated, coverage 99.87 %, free IoU 0.886, 90 % after 224 s, team way 1069 m, transforms at most 0.1 s late. Speed changed by hand from 0.15 to 0.21 (0.17 reached).
- 3159 pictures; 1103 of 1211 possible surfaces from enough sides (91 %, planner). Racks seen by at least 3 pictures: 75 % below 1.0 m, 76 % to 2.1 m, 65 % to 3.2 m,
  39 % above. Same point in two pictures 1.9 mm apart with the true poses.
- 0 collisions. **3 near-collisions**: robot7 0.062 m and robot1 0.092 m from racks, both driving backward (the ultrasonic supervisor stops at about 0.08 m); robots 2 and 6
  0.39 m between their centres at 790 s while they believed 0.88 m.
- **Cause of the last one and of double walls in the merged map:** each robot held a wall direction of its own, -0.8 to 1.1 deg, for the whole run (position error 0.19 m in the
  middle, 0.59 m at most). Corrected afterwards: the robots move to the team's mean (wallheading.py). Replay with the depth pictures of front5 and front3: difference between
  the robots 0.47 -> 0.14 and 0.44 -> 0.10 deg.
- 10 m2 of free floor behind the walls: the outermost ray of the tilted camera looked over the wall. Corrected afterwards (depthscan.py): on 1575 pictures of this run rays that
  leave the hall 284 -> 0.
- After the last picture the mission took another 110 s: one robot without a way out got three short creeps, each starts the 30 quiet seconds of the end rule anew. Not changed.
- Both corrections are NOT RUN in Gazebo yet.

## 5bq. Pictures run with both map corrections (n7_pictures_front6) — GAZEBO-EXECUTED, STOPPED by hand at about 325 s, NOT A RESULT (2026-12-24)
Same command as 5bp with another name (commit c4ff054). Evidence: validation_logs/20261224/sector_division/n7_pictures_front6 (STOPPED.txt).
- An offline test on the same computer used 6 GB, the memory ran full, sensor messages were lost. Fault of the operation, not of the robots' programs. Values until 300 s only:
- free floor outside the hall 0.0 m2 (front5: 6.8 m2 at 220 s); the robots' directions mostly within 0.4 deg of the true one (front5: up to 1.7 deg).

## 5br. Seven camera robots with the errors of a real camera (n7_pictures_real1) — GAZEBO-EXECUTED, headless, COMPLETED by itself, 9 of 9 checks, 1 NEAR-COLLISION (owner's RViz check open) (2026-12-24)
Command: `./langrobot explore --robots 7 --sensor rgbd --pictures --camera-errors --world factory --formation double_column --distance 1.0 --time 1500 --name n7_pictures_real1` in clean_dev
(commit 1ea0e2f). Evidence: validation_logs/20261224/sector_division/n7_pictures_real1 (meta.txt, evidence.txt with ros2 node list / topic hz, metrics.json, part_done.json, map.png,
pictures/report.json). The robots steer by a depth picture with the errors of a stereo camera (camera_noise.py, provisional values); the saved pictures keep the exact depth.

| | n7_pictures_front5 (5bp) | n7_pictures_real1 |
|---|---|---|
| Errors of a real camera | no | yes |
| Corrections of wall direction and outer ray | no | yes |
| Coverage, free IoU | 99.87 %, 0.886 | 99.96 %, 0.918 |
| Mission time; 90 %, 95 % of the floor | 1007 s; 224, 244 s | 1105 s; 208, 243 s |
| Free floor outside the hall at the end | 10.5 m2 | 0.0 m2 |
| Collisions, near-collisions | 0, 3 | 0, 1 |
| Goals refused by the planner | 29 | 10 |
| Pictures; surfaces from enough sides | 3159; 91 % | 4400; 94 % |
| Racks seen by at least 3 pictures, from the floor up | 75, 76, 65, 39 % | 86, 90, 78, 48 % |
| Camera position error, mean and largest | 0.19, 0.59 m | 0.13, 0.41 m |

- One run each: two things were changed at once and the start of the programs is not deterministic. The table shows that the errors do not break it, not what each change is worth.
- **The near-collision:** robot1, 514 s, backing out of an aisle: 1.05 m driven instead of 0.87 m, 0.063 m from a rack, position only 0.04 m wrong. Corrected afterwards (d9326fe): a
  backward leg ends when the map shows less than 0.05 m of room 0.12 m behind the rear edge. Replayed over the 326 backward drives of both runs it ends 4, all closer than 0.19 m.
- Ran at 0.13 of real time (8274 s). 273 of 1492 m were driven backward.

## 5bs. The start of a physical robot with a camera, against the simulated robot (n1_robot_start, n1_robot_start2) — GAZEBO-EXECUTED, headless, a check of the start, NOT A MISSION RESULT (2026-12-24)
Command: `SPLIT=1 CAMERA_DRIVER=1 N=1 WORLD=factory_real LAYOUT='formation:column:0.8@3,5,0' SENSOR=rgbd_mast RTF=0.6 ARGS='div_direction:=vertical pictures:=true nav_speed:=0.2' TESTS=0 VIDEO=0
bash src/langrobot_mapscale/eval/division_go.sh n1_robot_start2 240` in clean_dev (commit 7bc1406). Evidence: validation_logs/20261224/sector_division/n1_robot_start2.
- Three launches as on three computers: `mode:=gazebo`, `mode:=station`, `mode:=robot hardware:=false` with `depth_topic`, `color_topic`, `color_depth_topic`. In place of the driver:
  eval/camera_driver.py (whole millimetres, lens data, another picture size and centre, errors in the depth, topic names of a driver).
- **First try: the robot stood still**, because the stand-in did not start (wrong key of a settings file, corrected). The scan node said nothing about it: now it names the topic
  on which nothing comes. That run has no result.
- **Second try:** lens data read, supervisor CLEAR, 10 goals reached, 31 m, 0 collisions, 0 near-collisions, position 0.04 m wrong on average (0.10 m at most), 30 % of the hall
  after the 240 s it was given, transforms at most 0.1 s late. 77 pictures, brought back into the expected shape; two pictures of the same point fit to 2.5 mm.
- A third of the pictures got lost on the way (messages of 0.7 MB, "best effort"). Enough remained: one is saved every 0.3 m. A real driver sends 30 a second.
- Not tested by this: the real driver, distortion of a real lens, motor control, the network, the clocks, the computer of the robot.

## 5bt. The same mission again, with the rule for driving backward (n7_pictures_real2) — GAZEBO-EXECUTED, headless, COMPLETED by itself, 9 of 9 checks, 0 near-collisions (owner's RViz check open) (2026-12-24)
Command as in 5br with `--name n7_pictures_real2`, in clean_dev (commit f45e263 when it started, code of merge 7bc1406). Evidence: validation_logs/20261224/sector_division/n7_pictures_real2.

| | n7_pictures_real1 (5br) | n7_pictures_real2 |
|---|---|---|
| Rule "a backward leg ends near an obstacle" (d9326fe) | no | yes |
| Coverage, free IoU | 99.96 %, 0.918 | 99.89 %, 0.937 |
| Mission time; 90 %, 95 % of the floor | 1105 s; 208, 243 s | 911 s; 244, 279 s |
| Free floor outside the hall, whole run | 0.0 m2 | 0.0 m2 |
| Collisions, near-collisions | 0, 1 | 0, 0 |
| Smallest gap to an obstacle | 0.063 m | 0.101 m |
| Goals refused by the planner | 10 | 14 |
| Way of the team, of it backward | 1497 m, 273 m | 1155 m, 161 m |
| Pictures; surfaces from enough sides | 4400; 94 % | 3414; 93 % |
| Racks seen by at least 3 pictures, from the floor up | 86, 90, 78, 48 % | 87, 87, 77, 51 % |
| Camera position error, mean and largest | 0.13, 0.41 m | 0.09, 0.27 m |
| Network on pictures from the untrained part: mean error, typical error below 3 m | 9.2 %, 0.061 m (880) | 10.0 %, 0.074 m (683) |
| Hall joined from them, network: right, found within 10 cm | 67, 82 % | 67, 77 % |
| The same, depth camera with the errors of a real one | 95, 94 % | 97, 92 % |

- **The rule for driving backward never had to act**: none of the 254 recorded ends of a leg was "close_behind". So this run shows that the rule does no harm, not that it prevented
  anything. That it ends the right drives is known only from the replay in 5br and from the unit tests.
- The closest approach, robot6 at 664 s with 0.10 m: it stopped where the path ended, one rear corner 0.12 m from a rack, position 0.13 m wrong. Paths may end that close (0.28 m from the
  middle of the robot). Not changed: it is a planner limit.
- One run each: differences between the two columns are not proof of anything.
- **First start failed:** Gazebo stood still in its start-up (`n7_pictures_real2_nostart1`, kept). The recorder of that start hung and ignored INT and TERM, so the automatic second start
  did not come until I ended it by hand. Corrected in the scripts (c7a987e, af11efc: no map saving after a failed start, KILL after 90 s). Not seen working in a run yet.
- Ran at 0.14 of real time.

## 5bu. Fewer pictures, nearby pictures first, end of the round, errors of the cameras — PLANNED (offline), no Gazebo (2026-12-24)
Raw results: `~/ackermann_ws/tools_local/overlap_20261224` (not in git). Decisions: [ADR 0009](adr/0009-fewer-pictures-and-no-areas-for-the-picture-round.md).

**1. Which pictures of the two full runs were needed** (the saved pictures of 5br and 5bt replayed in their order, with the map as it was at that moment):

| | n7_pictures_real1 | n7_pictures_real2 |
|---|---|---|
| Pictures saved, needed | 4400, 1370 (31 %) | 3414, 1241 (36 %) |
| Finished surfaces kept | 96.4 % | 97.8 % |

**2. Warehouse, seven camera robots, one mission each** (`eval/fastsim.py --world depot --layout formation:<name>:1@0,0,0 -n 7 --sensor rgbd_mast --pictures --limit 1500`):

| Start formation | Rule | Time | Way of the team | Pictures | Surfaces finished |
|---|---|---|---|---|---|
| wedge | as before | 474 s | 559 m | 1905 | 93 % |
| wedge | only needed pictures | 435 s | 501 m | 799 | 93 % |
| wedge | needed + nearby first | 564 s | 573 m | 840 | 95 % |
| diamond | as before | 453 s | 519 m | 1802 | 94 % |
| diamond | only needed pictures | 468 s | 551 m | 811 | 91 % |
| diamond | needed + nearby first | 510 s | 510 m | 806 | 95 % |
| column | as before | 432 s | 523 m | 1795 | 94 % |
| column | only needed pictures | 444 s | 553 m | 837 | 93 % |
| column | needed + nearby first | 636 s | 623 m | 836 | 95 % |
| double column | needed + nearby first | 474 s | 542 m | 801 | 93 % |
| v | needed + nearby first | 456 s | 468 m | 789 | 90 % |

All eleven ended by themselves, floor mapped 99.6 to 99.8 %, no contact.
- **Pictures: 816 instead of 1834 on average (44 %).** Time and way stay the same (449 and 453 s, 535 and 534 m); 92 instead of 94 % of the surfaces finished.
- **Nearby first costs time here** (570 s) and is therefore off. In six small halls it had saved 9 % of the way.
- One mission each: differences of some 30 s or 30 m between single missions are chance.

**3. The correction of the camera places with the errors of a real camera.** Until now it made the places of a whole hall worse, because every camera that measures 1 % too long pulled
its robot along. This error is now found together with the places:

| Pictures | Believed places wrong by | Correction before | Correction now |
|---|---|---|---|
| n7_pictures_real1, all 4400 | 0.130 m | not measured | 0.065 m |
| n7_pictures_real2, all 3414 | 0.089 m | 0.143 m | 0.043 m |
| n7_pictures_real2, the 1241 needed ones | 0.074 m | 0.072 m | 0.021 m |
| n7_pictures_front5, all 3159 | 0.189 m | not measured | 0.099 m |

The whole hall of n7_pictures_real2 from all 3414 pictures, depth camera with the errors of a real one: 97.3 % right and 97.5 % found within 10 cm. Before: 79 and 78 %.

The weight of the pictures (3 instead of 40) was chosen on these same four sets, so expect a little less on new pictures. An error that all cameras share is not found: the pictures do not show it.

## 5bv. The D455 team in the warehouse did not start: too many programs for the message library (n7_pictures_ware1_nostart1, _nostart2) — GAZEBO-EXECUTED, NOT RESULTS (2026-12-24)
Command: `./langrobot explore --robots 7 --sensor d455 --pictures --world warehouse --formation diamond --distance 1.0 --time 1200 --name n7_pictures_ware1`, commit da2d425.

- **What happened:** twice the simulated clock stopped arriving at the programs, after 8 s, while Gazebo went on (at 40 s when asked). No robot drove. `launch.log` has 33 and 36
  lines `RTPS_TRANSPORT_SHM ... open_and_lock_file failed`. Of 67 runs since 2026-12-22 five have such lines, and all five failed (`n7_pictures_check1`, `front2`,
  `real2_nostart1` and these two). In 5bt I wrote "Gazebo stood still in its start-up": that was wrong, the messages stopped.
- **Cause:** Fast DDS takes 100 participants on one computer. The D455 profile starts seven programs more than `rgbd_mast` (one fixed frame per robot): about 104 with Gazebo, launch
  and recorder. Above the limit not only the surplus programs are deaf.
- **Rebuilt without Gazebo** (`~/ackermann_ws/tools_local/dds_start_test`, programs that listen to a clock on a busy computer; one try each):

| Programs | Message settings | Do not hear the clock |
|---|---|---|
| 96 | standard | 1 |
| 111 | standard | 67, 73, 91, 97 (four tries) |
| 111 | 30 s instead of 1 s for the health check | 10, 10, 11, 11 |
| 111 | no shared memory | 10, 10, 10 |
| 111 | 10 s, larger shared memory (chosen) | 10 |
| 111 | the same, and 250 participants allowed | 35: raising the limit is no way out |

| 150 pictures in 15 s on a busy computer | Depth, 0.2 MB | Colour, 0.8 MB |
|---|---|---|
| standard | 150 | 69 |
| no shared memory | 55 | 57 |
| 10 s or 30 s, larger shared memory | 150 | 150 |

- **Repairs:** one program publishes all fixed frames (`static_frames.py`; 88 lasting programs instead of 101, a test keeps it there: b9f0f03). `config/dds_one_computer.xml` gives a
  program 10 s to answer and room for several colour pictures; killing or stopping a listener did not hold up the others (420a42b). A lost start is noticed after 90 s, not 400 s.
- **The automatic second start works** (c7a987e, af11efc): the first failure was put aside and started again without help. That was not proven before. It could not cure the cause.
- The larger shared memory takes up to 1.5 GB in a run with seven camera robots.

## 5bw. Seven robots with the camera of the real robot in the warehouse, fewer pictures (n7_pictures_ware1) — GAZEBO-EXECUTED, headless, COMPLETED by itself, 9 of 9 checks, 4 NEAR-COLLISIONS (owner's RViz check open) (2026-12-24)
Command: `./langrobot explore --robots 7 --sensor d455 --pictures --world warehouse --formation diamond --distance 1.0 --time 1200 --name n7_pictures_ware1` in clean_dev (commit 0b60ada).
Evidence: validation_logs/20261224/sector_division/n7_pictures_ware1 (meta.txt, evidence.txt with ros2 node list / topic hz, metrics.json, part_done.json, collective_map.png,
pictures/report.json, hall_3d/). The robots steered by a depth picture **without** the errors of a real camera; these were added only for the 3D model.

| | Offline, same start (5bu) | Gazebo |
|---|---|---|
| Mission time | 468 s | 906 s |
| Way of the team | 551 m | 1004 m |
| Pictures saved | 811 | 1329 (3825 looked at and left out) |
| Surfaces finished, of those that can be reached | 91 % | 92 % |
| Floor mapped; 90 %, 95 % after | | 99.96 %; 178, 203 s |
| Collisions, near-collisions (gap below 0.10 m) | 0 contacts | 0, **4** |
| Camera position error, mean and largest | | 0.15, 0.41 m |

- **The rule for fewer pictures works in Gazebo**: 1329 pictures. The two factory runs without it saved 4400 and 3414, but that is another hall, so this is no measured saving.
- **Twice as long as offline.** After 700 s 97 % of the final surfaces were finished; the last 206 s brought 26 surfaces and 75 pictures, mostly with one robot driving. The rule that
  ends the round counts goals, and with one robot driving 21 goals take too long. Replayed over the three picture runs, the rule "less than 1 % more in 90 s" would have ended them
  267, 117 and 120 s earlier with 91.3 instead of 93.7, 92.7 instead of 92.8 and 91.1 instead of 91.9 % finished. **Not built.**
- **The near-collisions**, all with things in the hall and none between robots: robot4 0.038 m from the outer wall (197 s), robot3 0.066 m from the leg of a shelf while backing (409 s),
  robot5 0.087 m from a box while backing (453 s), robot2 0.089 m from the leg of a shelf (582 s). In three of the four the robot was 0.24 to 0.27 m away from where it believed
  to be. So the drift of the position is the likely cause, not the planner.
- **Double walls in the map** (occupied IoU 0.12) for the same reason. They also make the robots photograph some walls twice. 340 of 2162 pieces of outline were never seen; many are
  probably the outer of two lines of the same wall (views.png; not counted).
- **A hole of 7 m2 in the floor** of the 3D model near the gates: the rule asks for walls and objects, not for open floor. All pictures of it were taken from far away. **Not changed.**
- Ran at 0.14 of real time (112 minutes). No lost messages: 0 lines `RTPS_TRANSPORT_SHM` (5bv), transforms never late.
- During the run a test of mine looked through the message files of the running simulation (it only deletes files that no program holds). Checked: no program lost one. The test cannot
  do that any more.

**The 3D model** (calculated after the run from all 1329 pictures, about 4 and 15 minutes):

| Distances from | Right within 10 cm | Found within 10 cm | Right, found within 20 cm |
|---|---|---|---|
| depth camera with the errors of a real one | 85.6 % | 89.8 % | 99.9, 98.6 % |
| the same, when the hall as a whole may be shifted | 99.9 % | 96.3 % | 100, 98.7 % |
| **network, a hall it has never seen** | 59.1 % | 73.4 % | 81.9, 84.7 % |

- Places of the cameras: 0.148 m wrong as the robots believed, 0.093 m after the correction, 0.018 m when the hall as a whole may be shifted. The correction makes the pictures fit
  together; where the whole hall stands it cannot know.
- **The network in a new hall:** one picture is 18 % wrong on average (9 to 10 % in the factory it was trained in), typically 0.16 m closer than 3 m (0.06 to 0.07 m). Walls, gates and
  floor are good, but the shelves with their barrels are mostly lost. It needs pictures of the hall it is used in.

## 5bx. Faster mission, fewer pictures, places from walls: seven D455 robots in the factory from a wedge (n7_fast1) — GAZEBO-EXECUTED, headless, COMPLETED by itself, 8 of 9 checks: COVERAGE CHECK FAILED (95.63 %, needed 98), 2 near-collisions (owner's RViz check open) (2026-12-24)
Command: `./langrobot explore --robots 7 --sensor d455 --pictures --world factory --formation wedge --distance 1.0 --time 900 --name n7_fast1` in clean_dev (commit 4f74dfc).
Evidence: validation_logs/20261224/sector_division/n7_fast1 (meta.txt, evidence.txt, metrics.json, part_done.json, collective_map.png, pictures/report.json, hall_3d/). One run. The robots
steered by a depth picture without the errors of a real camera; these were added only for the 3D model.
The earlier runs in the table had another start (double column), another camera (`rgbd_mast`) and, for the finished surfaces, a stricter rule. So this is a comparison of whole versions, not of one change.

| | real1 | real2 | Offline, same start (3 runs) | **n7_fast1** |
|---|---|---|---|---|
| Mission time | 1105 s | 911 s | 442 to 539 s | **516 s** |
| Way of the team | 1497 m | 1155 m | 498 to 642 m | **595 m** |
| Pictures | 4400 | 3414 | 467 to 512 | **454** |
| Floor squares (0.5 m) driven through by two or more robots | 61.6 % | 49.6 % | 23 to 31 % | **26.3 %** |
| Floor mapped (official score) | 99.96 % | 99.89 % | 98.2 to 99.8 % | **95.63 %** |
| Collisions, near-collisions | 0, 1 | 0, 0 | 0 contacts | 0, **2** |
| Error of the places at the end | 0.25 m | 0.16 m | | **0.41 m** |
| the same, when the map as a whole may be turned and shifted | 0.21 m | 0.15 m | | **0.08 m** |

- **Why the coverage check failed: the whole map is turned by 1.1 degrees.** No floor was left out: with the common turn taken out the same map covers 99.61 % (calculated afterwards, extra
  information, it does not replace the score), free IoU 0.968 (real2: 0.937), occupied IoU 0.24 (real2: 0.17).
- **Cause of the turn** (corrected the same evening; the first version of this text said that the walls had been measured wrongly). The walls were measured right. The heading of robot1 had
  already drifted by 1 to 2 degrees when it saw its first wall 24 s after the start, and that drift went into its value for the direction of the walls. The six others had no value of their own yet
  and took it over; within about 30 s their headings were pulled to it. The weakness is older than this version: real1 learned -0.5, real2 0.3, ware1 -0.8 degrees.
  Fixed afterwards: every robot measures for itself, the team uses the mean ([ADR 0011](adr/0011-the-team-measures-the-wall-direction-together.md)).
  The new place correction (`wallplace.py`) did its part: the shape of the map is two times better than before, but it cannot see a common turn.
- **The near-collisions**: robot2 0.073 m from a rack (189 s, standing), robot5 0.062 m from a rack (324 s, slowly backwards). Both believed to be 0.30 and 0.39 m beside their true place, mostly from the turn.
  That it caused them is likely, not proven.
- **The end:** the round ended by the new rule "too slow" at 493 s. 95 % of the surfaces that could be finished were finished (1478 of 1550); 20 small rests were given up instead of being driven to again.
- Ran at 0.13 of real time (64 minutes). Transforms never late.

**The 3D model** from the 454 pictures (depth camera with the errors of a real one, 67 s of calculation), compared with the whole true hall, 10 cm:

| | Right | Found |
|---|---|---|
| as it is, turned by 1.1 degrees | 52 % | 57 % |
| without the common turn | 94.8 % | 93.9 % |
| for comparison, real2 with 3414 pictures | 97.3 % | 97.5 % |

About 4 m of the south wall near x = 17 m are missing. They lie behind the last rack, in an aisle of 1 m. A robot can drive through it (robot5 did in `n7_real_all1`), but the picture round never
asked for it: it only knew places where a robot can stop and turn. (Corrected the same evening; the first version said that no robot can enter.) The first correction did not work in Gazebo, see 5by.

## 5by. The same mission with the corrected wall direction and the drive through narrow aisles (n7_fast2) — GAZEBO-EXECUTED, headless, COMPLETED by itself, 9 of 9 checks, 1 near-collision, BUT THE WALL IS STILL MISSING AND THE END WAS SLOW (owner's RViz check open) (2026-12-24)
Command: `./langrobot explore --robots 7 --sensor d455 --pictures --world factory --formation wedge --distance 1.0 --time 900 --name n7_fast2` in clean_dev (commit 2f12c83). One run.
Evidence: validation_logs/20261224/sector_division/n7_fast2 (meta.txt, evidence.txt, metrics.json, part_done.json, collective_map.png, pictures/report.json, hall_3d/). `n7_fast2_nostart1` is a start that
failed because the packages had been built the wrong way (WHY.txt in it), no result. Two changes against n7_fast1, so differences cannot be given to one of them alone.

| | n7_fast1 | **n7_fast2** |
|---|---|---|
| Mission time | 516 s | **738 s** |
| of it after the end of the picture round (corrected 2026-12-25: 35 s and **226 s**; the start at 12 s had been left out) | 23 s | **214 s** |
| Way of the team | 595 m | 671 m |
| Pictures | 454 | 453 |
| Floor squares (0.5 m) driven through by two or more robots | 26.3 % | 25.4 % |
| Floor mapped (official score) | 95.63 %, failed | **98.79 %** |
| Turn of the whole map | 1.13 degrees | **0.20 degrees** |
| Error of the places, at the pictures: mean, largest | 0.29, 0.58 m | **0.08, 0.19 m** |
| Collisions, near-collisions | 0, 2 | 0, 1 |
| 3D model against the whole true hall, 10 cm: right, found | 52, 57 % | **93, 91 %** |
| the same without the common turn | 95, 94 % | 99, 93 % |

- **Fixed in Gazebo: the turned map** ([ADR 0011](adr/0011-the-team-measures-the-wall-direction-together.md)).
- **Not fixed: the wall behind the last rack.** About 4 m are missing as before (16 to 20 m along the south wall; up to 24 points per metre between 16 and 19 m, elsewhere about 1900). No robot was ever in the
  aisle. The new rule offered an aisle only when every metre of it was known. 0.6 m in its middle could not be seen from outside and stayed unknown to the end, so the rule found nothing.
  The offline test had not shown this, because the simulated camera there saw the aisle completely.
- **Slow end.** After the round the robots drove 214 s to small rests of unknown floor, most of them at the mouth of this aisle, one after another, and stood in each other's way (21 blocked goals in the whole run).
- **A hole in the floor** of the 3D model, about 2 x 1 m at (2, 3): five squares behind the start formation had no picture.
- **Near-collision:** robot2, 0.085 m from a machine (430 s), driving backward past its corner. It believed to be 0.17 m beside its true place. Same pattern as two of the three before
  (n7_fast1, n7_pictures_real1). Not changed: the margins of the planner are protected settings, and behind the robot only the ultrasonic sensors look.

### Correction afterwards — PLANNED (offline), not run in Gazebo
Evidence: validation_logs/20261224/offline_aisle (README.txt, missions/, nav2_planner_*.txt, recorded_maps.txt).

An aisle may now be unknown inside or at its far end: the robot gets a goal as far in as is known, looks, and gets the next one ([guide](features/pictures.md#when-is-a-surface-finished)). Robots do not look into it again
and again from outside, and small rests that somebody has looked at are given up when the round is over. Two squares of floor without a picture are worth a trip.

1. **Recorded maps.** In the maps of n7_fast2 the new rule finds the aisle from 300 s on, the old one never. On 1372 recorded maps of 61 runs it never failed, and every aisle it gave had room for the robot.
2. **The real Nav2 planner, without Gazebo,** on seven recorded maps of n7_fast2 (300 to 685 s), from the places where the robots really stood: 68 of 70 paths into the aisle accepted, 69 of 70
   when the robot lines up in front of it first (one was too narrow at the mouth, one far away from the aisle). Inside, all 20 drives (10 with each of two assumptions for the view) went straight on and came out
   at the far end. Four needed the short hop of 2 m: two after a refused path, two because the map showed nothing new.
3. **Whole missions** in `eval/fastsim.py`, seven robots, factory, wedge, errors of the places 0.05 m (seed 0: none). To make this test fail like Gazebo it got the option `--sees 4`: the camera sees no
   farther than 4 m. One mission per cell.

| Seed | Mission time, old -> new | After the picture round, old -> new | Photos behind the rack, old -> new | Longest piece of its 9 m wall without a photo beside it, old -> new |
|---|---|---|---|---|
| 0 | 601 -> 474 s | 143 -> 8 s | 0 -> 15 | 9.0 -> 2.6 m |
| 1 | 557 -> 558 s | 29 -> 4 s | 0 -> 21 | 9.0 -> 1.0 m |
| 2 | 535 -> 548 s | 72 -> 33 s | 0 -> 20 | 9.0 -> 1.0 m |
| 3 | 509 -> 550 s | 43 -> 29 s | 0 -> 16 | 9.0 -> 1.5 m |
| mean +/- sd | 551 +/- 39 -> 533 +/- 39 s | 72 +/- 51 -> 19 +/- 15 s | 0 -> 18 | |

   No contacts. The mission as a whole is not clearly faster (4 pairs, the difference is smaller than the spread); the end after the round is shorter. Warehouse (`depot`, one pair): 445 -> 450 s, no narrow aisle there.
4. **A fault of the first version of this correction**, found by counting the photos: with the middle still unknown the robot got the far end as its next goal, turned round, drove there outside the rack, and the aisle
   counted as done with 0 to 7 photos. Now the far end is a goal only when all of the way is known, and only metres driven inside count.

A small mission with the same trap is now part of the tests (`test_picture_round.py`); with the code of n7_fast2 it fails, because nobody drives in.

**Not tested:** whether the path follower keeps the robot on the middle line of this aisle, with the real errors of the map. That needs Gazebo.

### Review of all of it before the next run — PLANNED (offline), not run in Gazebo (2026-12-25)
Evidence: validation_logs/20261225/offline_review (README.txt, missions/, scripts/).

The offline test above was too kind: its robots knew their places exactly or nearly so. With errors of 0.1 m (`--pose-error 0.1 --sees 4`) its times come close to those of Gazebo, and it showed more faults. New options
of `eval/fastsim.py`: `--aisles refused` (the planner finds no path into a narrow aisle) and `--aisles stuck` (the path follower gives up inside).

| Fault | Seen | Now |
|---|---|---|
| Rests of 1.7 to 4.2 m of unknown floor in the aisle were never given up, only those up to 1.2 m. If the drive through had failed, the slow end would have come back | recorded maps of n7_fast2: all of them were still "work" to the end | given up after a look from each end, or when the aisle has been driven or given up; on the same maps from 300 s on |
| Only 0.9 and 1.9 m of the aisle were seen from its two ends: no aisle for the rule (2 m), and with the first correction 6 m2 of floor stayed unknown | offline | 1 m is enough when nobody knows what comes then |
| A robot that failed in an aisle kept it for ever; one without a next goal waited there for ever | reading the code | the aisle is free again, after 45 s in the second case |
| Others were sent to look into an aisle while a robot drove through it | offline | not offered to them |
| A robot that had to make way in the last phase drove back to its old region | Gazebo: 19 to 23 m, 53 to 106 s, in n7_fast1, n7_fast2, n7_pictures_real1 and _ware1 | it steps aside where it stands |
| After the round robots finished drives that nobody needed (up to 66 s), then two waits of 30 s followed each other | offline | called off; one wait of 15 s, then 10 reports |

Mission time, factory, seven robots, wedge, places 0.1 m wrong, one mission per cell (seeds 0, 1, 2):

| Aisle | Before | After the review | Floor left unknown, after |
|---|---|---|---|
| can be driven | 670, 729, 660 s (mean 686) | 622, 622, 518 s (mean 587); seed 3: 571 s | 0.00 to 0.08 % |
| path follower gives up inside, seed 2 | 565 s | 562 s | 0.87 %, all of it in this aisle |

- The aisle was driven to its far end in all four missions of the first row. No contacts. 454 to 500 photos.
- Warehouse (`depot`), seeds 0 and 1: 428 and 573 s, no contacts. No comparison with the old code under the same errors.
- An intermediate version without the "1 m" rule was faster (mean 556 s) but left up to 1.25 % of the floor unknown, all of it in this aisle. It was not kept.
- The new rule for the aisle finds more of them: on 211 late maps of recorded runs 127 more, 103 of them really passable, 23 blocked farther on (all in `depot`). In a blocked one the planner refuses or the robot stops and
  the aisle is given up.
- Three seeds are few. The difference is about as large as the spread between seeds.

## 5bz. The drive behind the last rack and the shorter end, in Gazebo (n7_fast3) — GAZEBO-EXECUTED, headless, COMPLETED by itself, 9 of 9 checks, 1 near-collision (owner's RViz check open) (2026-12-25)
Command: `./langrobot explore --robots 7 --sensor d455 --pictures --world factory --formation wedge --distance 1.0 --time 900 --name n7_fast3` in clean_dev (commit fffd912). One run.
Evidence: validation_logs/20261225/sector_division/n7_fast3 (manifest.json, evidence.txt, metrics.json, collective_map.png, pictures/, hall_3d/, analysis/ = the scripts of the numbers below).
Same world, start, sensor and seed as n7_fast2; the program differs in all corrections since then (5by, both parts), so a difference cannot be given to one of them alone.

| | n7_fast1 | n7_fast2 | **n7_fast3** |
|---|---|---|---|
| Mission time | 516 s | 738 s | **565 s** |
| of it after the end of the picture round | 35 s | 226 s | **53 s** |
| Floor mapped (official score) | 95.63 %, failed | 98.79 % | **99.86 %** |
| Right wall behind the last rack, metres with nearly no point (of 9) | not measured | 4 | **0** |
| 3D model against the whole true hall, 10 cm: right, found | 52, 57 % | 93, 91 % | **99, 95 %** |
| Turn of the whole map | 1.13 degrees | 0.20 degrees | **0.06 degrees** |
| Error of the places, at the pictures: mean, largest | 0.29, 0.58 m | 0.08, 0.19 m | **0.04, 0.14 m** |
| Drives to make way: number, way | 4, 33 m | 9, 34 m | **2, 4 m** |
| Way of the team | 595 m | 671 m | 665 m |
| Pictures | 454 | 453 | **499** |
| Floor squares (0.5 m) driven through by two or more robots | 26.3 % | 25.4 % | **31.4 %** |
| Collisions, near-collisions | 0, 2 | 0, 1 | 0, 1 |

- **Shown in Gazebo for the first time: the drive behind the last rack.** robot5 went in at x 23 at 351 s, stood about 7 s at its first goal inside (x 20), and came out at x 12 at 385 s, without a safety stop inside. The wall there has 1100 to 2000 points per metre now (n7_fast2: 0 to 100 in
  four of them). The part that was missing holds a door and a fire extinguisher. The second narrow aisle (x 29.4) was driven too. Times in this list are those of the simulation; the mission started at 12 s.
- **The hole in the floor** at (2, 3) is gone. 1.1 m2 (0.2 %) without a point are left, at (20.5, 0.9).
- **The end is shorter, not perfect.** When the round was over (524 s), robot1 drove on to a last photo place for 35 s; it had to plan again on the way. The rule that calls such drives off did not work: one piece of unknown
  floor that no robot could reach still counted as work. Then the 15 s and the 10 reports. Not corrected yet.
- **Worse than before: overlap and number of pictures.** The exploration was finished after 335 s with 16 % overlap. The picture round after it drove 228 m for 30 places (n7_fast2: 192 m for 36) and brought the
  finished surfaces from 86 to 93 %; most of the overlap comes from there. From 408 to 512 s they rose from 89 to 93 %.
- **Near-collision:** robot3, 0.05 m from the corner of a rack at (13, 4.8), 118 s, driving **forward** at 0.18 m/s round it. It believed to be exactly where it was, so the position is not the reason (the reason is below). Its
  safety stop had worked 2 s before and had let it go again.
- One run. Mission times of repeats differ by 10 to 60 s in earlier runs.

### Reasons for what is still open — from the recordings of this run, no new run (2026-12-25). Corrected in 5ca
Evidence: validation_logs/20261225/n7_fast3_reasons (trips.txt, trips.py, cut.py, model_until_*.log).

1. **Overlap: a photo place goes to the robot that has waited longest, not to the nearest one** (`dispatch_views`). At 395 s robot7 was sent 26 m to (28.8, 0.8) although robot3 stood free 3 m from it; robot3 was sent 8 m
   away one second later. In 9 of the 26 finished photo trips a free teammate, or one free within 15 s, was more than 3 m nearer, together 52 m in a straight line (n7_fast1: 8 trips, 54 m; n7_fast2: 4 trips, 19 m).
2. **Photos: the last part of the round brings little.** The 3D model built only from the photos up to a time (mission time; whole true hall, 10 cm):

   | Photos up to | Way of the team | Overlap | Photos | Right | Found |
   |---|---|---|---|---|---|
   | 335 s, end of the exploration | 431 m | 14.4 % | 393 | 99.2 % | 90.0 % |
   | 385 s, both narrow aisles driven | 526 m | 21.1 % | 448 | 99.2 % | 93.2 % |
   | 438 s | 604 m | 26.9 % | 481 | 99.0 % | 94.3 % |
   | 565 s, end | 665 m | 31.4 % | 499 | 99.0 % | 94.8 % |

3. **The useless last drive: the inside of a rack counted as unknown floor.** Through the beams the camera saw 0.6 m of the lowest shelf at (13.4, 3.9). Behind it the program saw 16.6 m2 of unknown "floor". No robot can get
   there, so none was sent, but `call_off` still took it for work and let robot1 finish its drive.
4. **Near-collision: the start drive ends too close to an obstacle.** robot3 drove straight ahead at the start until "space ends", which is only the braking distance: 0.6 m from its middle to the rack. A car that turns with a
   radius of 0.8 m cannot turn away there. It tried for 35 s with four emergency stops and then went round the corner with 0.05 m. In the factory 12 of 17 such starts ended at 0.6 m, in 7 of 8 runs; one of the 12 led to emergency stops. For driving backward the rule already
   keeps more room (`keep_clear_m`), for driving forward it does not. No protected setting has to change for it.
5. **Thin floor: seen from far away only, and the 3D program used every second row of pixels.** Of the 7122 floor cells of 25 cm, 51 (0.7 %) have less than 10 of 25 points; 1.3 % on the start side (x < 11 m), 0.2 % elsewhere.
   With five or more photos no cell is thin, with two 40 % are. Two thirds of the thin cells have their second photo more than 3.5 m away: there two rows are 0.17 m apart on the floor, every second one 0.3 m. The robots start
   at x 4 m looking forward, and hardly any comes back. (The first version of this text blamed the photo rule, which asks for one photo per square. A second photo as a rule would have caught only 7 of the 51 cells.)

## 5ca. The four open problems of n7_fast3 corrected — PLANNED (offline), not run in Gazebo (2026-12-25)
Evidence: validation_logs/20261225/n7_fast3_fixes (replay.txt, turnroom.txt, thinwhy.txt, hall_3d/, missions/, scripts/). Suite: 781 tests in 53 files, 3D program 58, command 56, ruff clean. Each new test fails with the old code.

| Problem | Correction | Shown on the recordings of the Gazebo runs |
|---|---|---|
| A photo place went to the robot that had waited longest | It goes to the robot with the shortest way. One whose teammate can be there on a way 3 m shorter leaves it for 10 s; a car that looks away needs about 5 m more | Left to a nearer teammate: 128 of 252 m in n7_fast1, 33 of 225 m in n7_fast2, 110 of 258 m in n7_fast3 |
| Space that no robot can reach kept the last drive alive | When the photo round is over, nobody explores and the free robots have found nothing for 2 ticks, the last drives are called off | n7_fast3: decided at 524 s, called off 3 s later; robot1 arrived at 559.5 s |
| The forward start drive ended 0.43 m in front of a rack | It ends with 1.2 m free in front of what is no teammate (`div_turn_room_m`) | 12 recorded ends in the factory: the body can turn away with at least 0.10 m of room from 0 of 12 before, from 12 of 12 now (least 0.16 m) |
| Thin floor in the 3D model | The floor between two sampled rows of pixels is filled where the row in the middle confirms a flat surface (`fill_m`) | Same 499 photos: thin cells 51 -> 8 of 7122, right 99.0 -> 99.0 %, found 94.8 -> 95.0 %. 4 of the 8 are in no photo |

**A second photo per square of floor was tried and not kept:** it would have caught 7 of the 51 thin cells and cost more driving.

Whole missions, kinematic model, seven robots, `--sees 4 --pose-error 0.1`, the same seeds with the old (681f38e) and the new code; mean +/- sd:

| | Factory, wedge, 8 pairs | Warehouse, diamond, 4 pairs | Better in |
|---|---|---|---|
| Time | 563 +/- 47 -> 537 +/- 40 s | 503 +/- 62 -> 473 +/- 79 s | 7 of 12 |
| Way of the team | 637 +/- 52 -> 613 +/- 50 m | 551 +/- 66 -> 511 +/- 86 m | 7 of 12 |
| Way to photo places | 320 +/- 43 -> 278 +/- 63 m | 362 +/- 99 -> 279 +/- 72 m | 10 of 12 |
| Overlap | 31.4 +/- 4.6 -> 27.5 +/- 4.9 % | 34.6 +/- 3.6 -> 32.9 +/- 5.8 % | 9 of 12 |
| Photos | 467 +/- 16 -> 459 +/- 24 | 350 +/- 34 -> 342 +/- 30 | 8 of 12 |
| Surfaces finished | 91.7 +/- 1.2 -> 91.1 +/- 0.8 % | 95.0 +/- 1.0 -> 94.3 +/- 0.6 % | 5 of 12 |

- **What this shows:** less driving to photo places. Trips by a robot that was not the nearest: 1097 -> 446 m in the 12 missions. Time and overlap are better on average, but the difference is smaller than the spread between seeds.
- Slightly fewer surfaces are finished (0.7 %). No contacts, all 24 missions completed.
- **A first version was slower in some missions:** a robot that stood near but looked away counted as the nearest and then needed two drives. Its detour counts now.
- **The model does not show the turn room:** its robots turn on the spot. That correction is shown only by the geometry of the recorded places.
- **Not tested:** all of it in Gazebo. The last part of the photo round still brings little (after 385 s of n7_fast3 1.6 % more of the hall for 139 m of way); a stricter `view_per_m` or `view_slow_s` would shorten it, at the price of
  unfinished surfaces. Replay of the three runs with `view_slow_s:=30`: end of the round 14 to 22 s earlier than recorded, 0.0 to 0.4 % less finished than with 45 s.

**Recheck, 2026-12-25 05:10 — PLANNED (offline), not finished.** Evidence: n7_fast3_fixes/recheck (start_sweep_result.txt, missions_result.txt). The numbers above were recomputed from the raw files and agree.
- Start drives of 8 formations at 4 places in both halls: robots that cannot turn away where their forward drive ends: 34 of 79 with the old code, 3 of 81 with the new code. Two of the 3 stand beside a rack, one already stood there at the start.
- Found and corrected: a robot that starts right before a wall waited 25 s for it to drive away (commit 40824d9).
- Failures, wedge in the factory: robot3 dead from 300 s: completed in 569 s; robot5 silent from 350 to 410 s: completed in 453 s. No contacts.
- **Open: the new code was slower with two other formations,** one pair each: V 499 -> 633 s (overlap 22.9 -> 34.3 %), double column 503 -> 571 s (28.7 -> 36.3 %). The exploration ended later, not the photo round (last frontier goal
  317 -> 538 s and 347 -> 424 s). Whether this is the spread between missions or an effect of the corrections is not known: it needs more seeds. **Answered in 5cb.**
- Not run after commit 40824d9: the full test suite (only test_measure.py, 30 passed).

## 5cb. Photos in one pass, every robot on its own floor (ADR 0012) — PLANNED (offline) (2026-12-25)
Evidence: validation_logs/20261225/one_pass_photos (table.txt, peak_*.txt, sub*.txt, missions/, scripts/). Commits d061a07, f02ff79. Suite: 789 + 379 tests, 3D program 59, command 56, ruff clean.
The Gazebo run is 5cc.

**The open point of 5ca.** V, three pairs: 499, 562, 498 s with the old code and 633, 577, 511 s with the corrections of 5ca: slower each time. Double column: 503, 526, 565 and 571, 550, 543 s: no clear
difference. In the slower missions free robots drove to photo places early (33, 37, 32 instead of 7, 19, 23 drives before the last exploration goal) and a few robots finished the far end alone. With
the rules of ADR 0012 the V start with seed 1 took 474 s (562 and 577 before) and double column 447 s (526 and 550). One pair each.

**Where the overlap comes from** (four Gazebo runs, truth.csv, 0.5 m squares, activity of the second robot): photo round 42 to 64 %, exploring 31 to 49 %, the rest start, making way and creeping.

| Seven camera robots, 5 pairs | Warehouse, diamond, seeds 0, 1, 2, 3 | Factory, wedge, seed 1 |
|---|---|---|
| Time, 7babda8 | 372, 541, 448, 530 s | 517 s |
| Time, f02ff79 | 470, 445, 408, 409 s | 397 s |
| Driven by two or more, 7babda8 | 24.6, 37.2, 33.5, 36.4 % | 23.3 % |
| Driven by two or more, f02ff79 | 26.0, 30.3, 18.1, 24.3 % | 11.2 % |
| Photos, 7babda8 | 300, 371, 342, 355 | 465 |
| Photos, f02ff79 | 250, 255, 249, 254 | 328 |
| Outline with one photo, with two (f02ff79) | 93, 90, 91, 93 %; 82, 79, 78, 78 % | 96 %; 79 % |

- Fewer photos in 5 of 5; less time, way and overlap in 4 of 5. The warehouse with seed 0 became 98 s longer. Five pairs are few: the size of the gain is uncertain, its direction is the same as in the parts.
- robot3 dead from 200 s: completed in 441 s. No contacts in any mission.
- Photo rule on recorded drives and the 3D model from fewer photos: tables in ADR 0012.
- Tried and not kept: `view_taken_cost` 3 (no less overlap; one of four missions took 618 instead of 481 s).
- Not tested offline with the final version: V, double column.

## 5cc. Photos in one pass, in the warehouse (n7_ware2) — GAZEBO-EXECUTED, headless, COMPLETED by itself, 9 of 9 checks, 0 near-collisions (owner's RViz check open) (2026-12-25)
Command: `./langrobot explore --robots 7 --sensor d455 --pictures --world warehouse --formation diamond --distance 1.0 --time 900 --name n7_ware2` in clean_dev (commit f02ff79, clean tree). One run.
Evidence: validation_logs/20261225/sector_division/n7_ware2 (manifest.json, evidence.txt, metrics.json, part_done.json, map.png, pictures/, hall_3d/); scripts and output of the other numbers:
validation_logs/20261225/n7_ware2_check. Same hall and start as n7_pictures_ware1 (5bw), but every change since then lies between the two, so a difference cannot be given to one of them.

| | n7_pictures_ware1 | **n7_ware2** |
|---|---|---|
| Mission time | 906 s | **393 s** |
| Way of the team | 1004 m | **436 m** |
| Pictures | 1329 | **251** |
| Floor mapped | 99.96 % | 99.55 % |
| Floor squares (0.5 m) driven by two or more robots | 47.8 % | **27.3 %** |
| Way to photo places (finished trips) | 531 m | **118 m** |
| Collisions, near-collisions | 0, 4 | **0, 0** (least gap 0.115 m) |
| Camera position error, mean | 0.148 m | **0.041 m** |
| Occupied IoU of the map | 0.12 | 0.18 |
| 3D, depth camera with errors, whole true hall (**), 10 cm: right, found | 84.6, 90.6 % (*) | **99.0, 96.6 %** |
| 3D, network, 10 cm: right, found | 58.2, 74.3 % (whole hall) | 69.0, 54.4 % (only what its own photos show) |

(*) Made with the 3D program of 2026-12-24. (**) True surfaces seen by every fifth photo of n7_pictures_ware1 or by any photo of n7_ware2.
The offline missions of 5cb took 408 to 470 s from this start.

- **Shown in Gazebo for the first time:** fewer photos with a complete 3D model, positions from walls in the warehouse, a photo place for the nearest robot (a teammate was more than 3 m nearer in 2 trips, 15 before),
  last drives called off (3 of them, 1 s after the end of the round), no near-collision at the start. One run proves no rate of near-collisions.
- **Floor of the 3D model:** 1 of 6092 squares of 25 cm is empty, 4 are thin.
- **Open: a traffic jam in the south aisle.** robot2 went to (14.7, -5.7), robot1 came the other way to (15.3, -5.2) at 285 s. Both blocked each other; two attempts to make way failed, two short moves back
  of 0.5 m freed robot2 only. **robot1 did not move again until the end, 120 s.** robot6 waited 71 s for the same aisle and gave its goal up. All 13 blocked goals and drives of the run were blocked by a teammate that stood in the way or had the route.
- **Open: 1.89 of 415.8 m2 of floor not mapped,** between the pallets round (16, -2), (13, -2.4) and (17, -3.5): the goals behind the jam. The same places are the largest gaps of the 3D model beside high parts of the walls.
- **Open: slow end.** From 306 to 386 s the team drove 55 m for 10 photos and 1.6 % more surfaces, then 18 s passed until the stop.
- **Open: overlap 27.3 %,** now more while exploring (13.9) than on photo trips (11.6).
- **Open: the network does not replace the depth camera** in this hall: half of the surfaces are missing, shelves and floor most of all. It never learned this hall.
- 9.2 % of the surfaces above 2 m are missing in the depth camera's model, 0.1 to 2.9 % below.
- **Limit of the 3D score:** the true hall is made from the photos of the runs, so a teammate in a photo would count as right. Checked separately: no solid thing stands on free floor in the models of n7_ware2, n7_fast3 and n7_pictures_ware1.

## 5cd. The problems of n7_ware2: jam, photo trips, high walls, colour-only 3D — PLANNED (offline) (2026-12-25)

No Gazebo in this section. Evidence: `validation_logs/20261225/jam_and_photo_study/` (`part2/` for the final code). Protected files were not changed.

- **Jam, cause.** The explorer reserved its route up to the end of the run-out, 0.6 m past the goal; the reservation takes the last point for the place where the robot will stand. 226 recorded
  arrivals (n7_fast2, fast3, ware2) ended at most 0.09 m past the goal. robot1 was therefore sent past a place where robot2 was not going to stand. The request now ends at the goal.
  `test_meeting.py` replays the recorded ways: the old code grants, the new code refuses. In five offline missions the case did not occur.
- **Jam, way out.** A robot that has to creep away twice at the same place backs out as far as its map is free (at most 3 m) instead of 0.5 m. Unit tests only.
- **Photos.** A second photo of a surface counts 0.34; a photo trip must bring 0.75 facets per metre, taken floor counts double; the mission ends 5 s after the round is over (15 before).
- **Height of the cameras.** The recorder wrote every camera 19 mm too low (TF has base_footprint below the floor). Corrected; runs before this one keep the error.
- **High walls.** The converter dropped everything beyond 5 m. With 7 m for what is higher than 2 m: walls between 3.5 and 5 m found 33 -> 89 %, points above 2 m within 20 cm 100 %.
- **Colour only.** With the 2D map (`upright.py`) right / found 69 / 54 -> 78.5 / 79 % on n7_ware2. The method was chosen on the same pictures; no second hall yet.

Five pairs of missions (`fastsim`, warehouse diamond seeds 1 to 3, factory wedge seeds 1 and 2; both sides with the run-out, which `fastsim` did not have before), means:

| | before | after | better in |
|---|---|---|---|
| Time [s] | 477 | 435 | 4 of 5 |
| Way, all robots [m] | 499 | 460 | 4 of 5 |
| Floor driven by two or more robots [%] | 26.8 | 23.8 | 4 of 5 |
| Photos | 302 | 224 | 5 of 5 |
| Surfaces seen once / twice [%] | 89.9 / 78.3 | 88.7 / 65.0 | - |

One factory start became 45 s slower. Two ideas for less overlap while exploring were tried on the same starts and not kept: less weight for large unknown areas (`gain_weight` 0.03: 451 s, 23.2 %)
and taken floor dearer (`taken_cost` 2: 462 s, 25.8 %). Tests: 796 + 379 + 63 + 56 passed.

## 5ce. The corrections of 5cd in the warehouse, V formation (n7_ware_v1) — GAZEBO-EXECUTED, headless, COMPLETED by itself, 9 of 9 checks, 0 near-collisions (owner's RViz check open) (2026-12-25)

Command: `./langrobot explore --robots 7 --distance 1 --formation v --world warehouse --sensor d455 --pictures --time 900 --name n7_ware_v1` in clean_dev (commit 3f59e7c, clean tree). One run.
Evidence: validation_logs/20261225/sector_division/n7_ware_v1; scripts and output of the other numbers: validation_logs/20261225/n7_ware_v1_check.
**Not a controlled comparison:** the start formation and the code both differ from n7_ware2, one run each.

| | n7_ware2 (diamond, f02ff79) | **n7_ware_v1 (V, 3f59e7c)** |
|---|---|---|
| Mission time | **393 s** | 416 s |
| Way of the team | 436 m | 448 m |
| Pictures | 251 | **198** |
| Floor mapped / not mapped | 99.55 % / 1.89 m2 | 99.47 % / 2.20 m2 |
| Floor squares (0.5 m) driven by two or more robots | 27.3 % | **20.6 %** (exploring 13.4, photo trips 6.8) |
| Blocked goals and drives; robots held beside a teammate | 13; 1 | 10; **0** |
| Collisions, near-collisions, least gap | 0, 0, 0.115 m | 0, 0, 0.103 m |
| Camera position error, mean | 0.041 m | 0.054 m |
| 3D, depth camera with errors, 10 cm: right / found (*) | 96.6 / 96.0 % | 96.7 / 93.4 % |
| the same, walls 3.5 to 5 m high: found | 89 % (33 % with the converter before 5cd) | 81 % |
| 3D, colour photos and 2D map: right / found (*) | 77.3 / 66.1 % (68.0 / 43.7 % before 5cd) | 79.5 / 65.9 % |

(*) Both runs with the present converter, against the same hall: surfaces below 5 m that any photo of the two runs or every 4th of n7_pictures_ware1 shows from up to 10 m. Against what its own
photos show, n7_ware_v1 has 97.7 / 96.4 % (depth camera) and 80.7 / 81.1 % (colour photos and map).

- **No jam.** Nobody was held beside a teammate; the one request to make way succeeded in 7 s. One run does not show how often a jam occurs. The long way back (3 m) was never needed, so it is not tested in Gazebo.
- **The map correction for colour photos holds on photos it was not chosen on,** in the same hall. Another hall is open.
- **Fewer photos cost completeness:** 53 photos fewer than n7_ware2, 2.6 points less of the hall found with the depth camera.
- **Open: unmapped floor between the pallets,** the same places as in n7_ware2 ((13, -2.4), (12, -1), (15, -3.4)). 5cc gave the jam as the reason; that was wrong. Here robots reached
  their goals 3 to 5 m away, did not see the place from there, and the allocator gave it up ("spent").
- **Open: slow end.** Last exploring goal at 345 s, last photo at 394 s, end at 428 s. The planner found no way to one last place, and nobody could reach the rest: 17 s until the round was over, 10 s until the stop.
- No robot is left in the 3D models. The object with wheels at (2.8, 1.0) belongs to the simulated hall.

## 5cf. Gaps between the pallets and the slow end of 5ce — PLANNED (offline: recorded maps and eval/fastsim.py), NOT RUN IN GAZEBO (2026-12-25)

Evidence: validation_logs/20261225/gaps_and_end (README.md there lists the files).

**What was missing.** About 1.6 m2 of real floor in each run (`n7_ware2` 1.89 m2, `n7_ware_v1` 2.20 m2 in 5cc and 5ce; the other 0.3 and 0.6 m2 are low boxes at (12.1, -1.2), (20.3, 4.1) and
(7.2, -4.7) that the true map does not have). Most of it is the cross aisle between the pallets, 0.87 m wide. Two causes:
the robots looked past the gap (a goal had to see its edge, not the floor in it), and slam_toolbox takes a picture into the map only after 0.5 m or 0.5 rad of motion, so the view at the goal was lost.
Two places were in view for 2 to 4 s and still stayed unknown: not explained.

**Changes.** (1) When a robot has nothing left to explore it gives each given-up gap one look, from a place within 3.5 m that sees most of the floor in it, and then creeps on 0.7 m
(`dispatch_gaps`, `alloc.look_into`, `alloc.pocket`). (2) The photo round ends after 30 s with less than 1 % progress (45 s before), and as soon as every robot was asked and none can reach a place.
(3) `fastsim.py`: a robot now arrives with the heading of its goal (see below).

**Gaps, on the maps recorded in Gazebo.** `continue_map.py` goes on from the last exploring goal; missing real floor [m2]. The camera is computed on the true hall, heading error sd 12 deg:

| | before the looks | old places | old places + creep | **new places + creep** | way of the looks |
|---|---|---|---|---|---|
| `n7_ware2` (291 s), range 4 / 6 m | 2.00 | 1.37 / 1.34 | 0.89 / 0.83 | **0.62 / 0.60** | 16 m |
| `n7_ware_v1` (345 s), range 4 / 6 m | 1.86 | 1.67 / 1.16 | 1.53 / 1.04 | **0.37 / 0.33** | 29 m |

Old and new: 10 repeats, but 6 for the new places of `n7_ware_v1`; with creep 5. Only the heading error differs between repeats: two maps, not ten. The replay lets every drive succeed and every
seen cell into the map, so the gain in Gazebo will be smaller.

**Whole missions, offline.** Seven starts (warehouse: diamond 3, V 1, double column 1; factory: wedge 2), old code 3f59e7c against the new one, both with the corrected fastsim:

| Mean of 7 | old | new | difference (sd) |
|---|---|---|---|
| Mission time | 399 s | 392 s | -7 s (14), 5 of 7 faster |
| Wait after the last goal | 18.8 s | 8.3 s | -10.5 s (6.4) |
| Way of the team | 413 m | 422 m | +9 m (14) |
| Overlap | 20.3 % | 21.5 % | +1.2 points (2.0) |
| Photos | 216 | 217 | +1 (4) |
| Not mapped | 9.66 m2 | 9.61 m2 | no change |
| Collisions | 0 | 0 | |

- **The missions do not show the gain at the gaps.** 18 looks were sent, 5 were refused and 1 blocked. Added up over the looks, 7.7 m2 were missing there before and 5.8 m2 at the end, but the total did not
  change. In the mission looked at in detail (V) 7.8 of 8.6 m2 are thin edges that fastsim marks as part of things, not gaps.
- **The shorter end is real, the shorter mission is not proven:** 7 s with sd 14 s. The replay of the two Gazebo runs gives 46 and 30 s, with 0.9 and 0.7 % less of the surfaces finished; 10 logs: 1.0 % less.

**fastsim was wrong until today.** Its robots arrived 69 deg off the goal heading in the median (small hall); in Gazebo it is 7 to 14 deg, 1 of 269 goals more than 40. Now 10, at most 11. Earlier
offline numbers for photos and coverage (up to 5cd) were made with that error. They are not repeated here.

**Tried and dropped:** the better places already while exploring (no more coverage, one factory start 118 to 175 s longer); finer map steps in fastsim, 0.25 m (no gain); all unknown floor within 1.2 m
as the target (80 % of it was inside the pallets).

Tests: 802 (mapping) + 379 (formation) + 63 (3D) + 56 (command) passed, ruff clean. The new tests fail on 3f59e7c, some only because it lacks the functions they call.

## 5cg. The corrections of 5cf in the warehouse, V formation (n7_ware_v2) — GAZEBO-EXECUTED, headless, COMPLETED by itself, **8 of 9 checks, 1 near-collision; robot4 had no map, so NOT a valid comparison** (owner's RViz check open) (2026-12-25)

Command: `./langrobot explore --robots 7 --distance 1 --formation v --world warehouse --sensor d455 --pictures --time 900 --name n7_ware_v2` in clean_dev (commit 6626b93, clean tree, installed code the same). One run.
The manifests of n7_ware_v1 and n7_ware_v2 differ only in commit, time and computer load.
Evidence: validation_logs/20261225/sector_division/n7_ware_v2; scripts and output: validation_logs/20261225/n7_ware_v2_check.

**robot4 was out from the first second.** Its slam_toolbox started, but never took in a scan (no "Registering sensor", no message in its log until the stop), so `map -> robot4/odom` never existed.
Nav2 refused all 22 goals it got ("no Nav2 path"), it took no photo, and its map could not be saved: that is the failed check. Its scans were published: the merger skipped 2035 of them for want of
a position. n7_fast3, n7_ware2 and n7_ware_v1 did not have this. Why slam_toolbox got nothing is **not known**; the code of 5cf does not touch it. Two faults of ours let it pass:
nothing checks at the start that every robot has a map, and the allocator went on giving goals to a robot that cannot plan.

| | n7_ware_v1 (3f59e7c, 7 robots) | n7_ware_v2 (6626b93, 6 robots at work) |
|---|---|---|
| Mission time | 416 s | 402 s |
| 95 % of the floor known after | 173 s | 198 s |
| Last exploring goal to the end | 83 s | 73 s |
| Way of the team | 448 m | 435 m |
| Pictures | 198 | 198 |
| Floor mapped / not mapped | 99.47 % / 2.20 m2 | 99.60 % / 1.65 m2 |
| Floor squares driven by two or more robots | 20.6 % | 18.6 % |
| Collisions, near-collisions, least gap | 0, 0, 0.103 m | 0, **1, 0.039 m** |
| Camera position error, mean | 0.054 m | 0.096 m |
| 3D, depth camera with errors, 10 cm: right / found (*) | 96.8 / 93.3 % | 87.2 / 89.2 % |
| 3D, colour photos and 2D map: right / found (*) | 79.5 / 65.9 % | 73.7 / 61.5 % |

(*) Same converter and same hall: as in 5ce, with the photos of n7_ware_v2 added to the hall.

- **The gap looks did not do their job.** Two were sent, both too late (392 and 394 s, the photo round ended at 395 s). One was blocked by robot2. The other succeeded at (12.2, -1.2), which is a low
  box, not floor. The 0.55 m2 less unmapped floor therefore does **not** come from the fix.
- **One cause is found** (offline replay, hog.py): `dispatch_gaps` asks one robot per second, always the one that has waited longest. When that one is too far away or a teammate is nearer, nobody
  else is asked. From 345 s on 7 to 8 given-up gaps could be reached; the rule asked 3 of 7 robots. With a queue (who was asked goes to the back) the replay gives 4 looks instead of 2, the
  first at 347 instead of 356 s. It does not explain why Gazebo had none before 392 s: the list of narrow aisles, near which no look is allowed, was not recorded.
- **Near-collision:** robot1, 270 s, reversing at 0.25 m/s on an exploring drive; its front right corner passed a thing at (17.5, 1.0) with 0.039 m (limit 0.10), for about 2 s. Not a gap look.
- **3D is worse** although the number of photos is the same: the cameras' believed positions are 0.096 instead of 0.054 m off. With that shift taken out the model without camera errors is right
  to 5 cm for 99 %. Why the positions are worse was not looked into. No robot is left in the models.

## 5ch. One plan for the whole team, short stops, and the defects of the code audit — PLANNED (offline: recorded runs, eval/fastsim.py, real ROS without Gazebo) (2026-12-25)

Evidence: validation_logs/20261225/ joint_plan (missions, cmp.py), reverse_guard, gyro_study, photo_study, loss_study, allocator_realtime, start_check. Decision: [ADR 0013](adr/0013-one-plan-for-the-team-and-short-stops.md).
Research and code audit: [report](research/team-exploration-2026-12-25/report.md).

**Corrected, each with a test that fails with the old code**

| Defect | Where it was seen | Now |
|---|---|---|
| A robot whose SLAM takes in no scan calls itself ready and gets goals | Gazebo, n7_ware_v2 robot4 (3 of 66 runs of seven robots) | its SLAM is started again before the mission; without a map it is not ready and gets no goals |
| Driving backward watched one point behind the middle | Gazebo, n7_ware_v2: 0.039 m from a post that had been on the map for 30 s | the whole outline is checked. Replay of 213 backward drives: ends that one 0.15 m before the post and 9 others, 5 of them needlessly |
| Only the robot that had waited longest was asked for a look into a gap | Gazebo, n7_ware_v2: 3 of 7 robots | every free robot in turn |
| A goal taken back before Nav2 accepted it was driven to its end | code | cancelled as soon as Nav2 answers |
| When the SLAM or the odometry stopped, the old position was sent as a new one | code | last correction and odometry; without odometry nothing |
| The start-up drive waited for ever without a scan; the team waited for ever for a robot that was not ready | code | 40 s; 60 s |
| An explorer that hangs while its position goes on kept its goal for 180 s | code | lost after 24 s |
| The photo round ended while a robot still drove to a frontier | Gazebo, n7_fast2 and n7_ware_v2 | it waits for it |
| A second robot was sent for surfaces that a teammate was on its way to | recorded runs | left out |
| A given-up frontier stayed closed when it grew | recorded: 7.5 m long, 14 m2 behind it | offered again after 1 m of growth |
| The division program ended when the leader drove back past the start | offline mission | corrected |

**Missions**, seven robots with the camera, the same four starts (factory double column and warehouse V, two seeds each), mean:

| | Before: the fixes of the first three rows only | All, without joint plan | All (N5) |
|---|---|---|---|
| Mission | 419 s | 366 s | 324 s |
| Way of all robots | 441 m | 450 m | 384 m |
| Floor squares driven by two or more robots | 23.3 % | 20.1 % | 14.8 % |
| Photos | 223 | 233 | 225 |
| Outline with at least one photo | 86.7 % | 85.7 % | 89.6 % |

0 contacts in all missions. Two more factory starts with the final code: 375 s and 18.8 % (double column, third seed), 402 s and 20.4 % (wedge).

- **The number of photos is the same.** It follows from the surfaces. The recorded runs need 13 to 14 % fewer photos at most for the same finished surfaces. Saving only photos with five or more new pieces
  would save 30 % and lose 3 to 5 points of the outline: not done.
- **Correction of 5bz:** the 31.4 % overlap of n7_fast3 was counted from every recorded position. At one position every 0.5 s, as for all later runs, it is **29.9 %**.
- **Real ROS without Gazebo:** all programs of the station and of one robot start and stop (start_check). The first version of the new allocator would not have started: it declared one setting twice, which the
  offline simulator did not notice. A test covers all programs now. The allocator needs 0.4 s per decision on average, 0.9 s at most (allocator_realtime).
- **Not tested:** SLAM errors, computing time and Nav2 together with the short stops. That needs Gazebo.
- Tests: 860 + 379 + 63 + 56 = 1358 passed (joint_plan/tests.txt), ruff clean.

## 5ci. The code of 5ch in the factory, double column (n7_fact_dc) — VOID, the simulation never started (2026-12-25)

Command: `START_TRIES=0 ./langrobot explore --robots 7 --distance 1 --formation double_column --world factory --sensor d455 --pictures --time 900 --name n7_fact_dc` in clean_dev (commit 605e6e4, clean tree).
Evidence: validation_logs/20261225/sector_division/n7_fact_dc (launch.log line 237, meta.txt). **No robot moved and no simulated time passed, so this says nothing about the code of 5ch.**

- Gazebo's controller plugin (gz_ros2_control) asks once for the description of robot1 and then waits for ever. The answer was sent before the connection to the asker was complete, and dropped:
  "failed to send response to /robot1/robot_state_publisher/get_parameters (timeout): client will not receive response". Gazebo stood still from then on (0.2 s of computing in 8 s, no clock).
- The same line is in the logs of the three earlier starts that ended like this (n7_rel_r15, n7_rgbd_wedge_w3_nostart1, n7_pictures_front2_nostart1) and in none of the other 95 logs. The code of 5ch had not run yet.
- The automatic second start was switched off for this run, because the owner allowed one run.
- **Corrected:** the run script recognises that line at once (it had waited up to 900 s; tested on the 99 recorded logs). robot1 is put into the simulation 15 s after the start instead of 5, so that the
  programs have found each other. Whether that is enough is **not proven**; that needs starts of Gazebo.

## 5cj. The factory run, second start (n7_fact_dc2) — GAZEBO-EXECUTED, FAILED: no robot ever got a job; cause found and corrected without Gazebo (2026-12-25/26)

Command: as 5ci with `--name n7_fact_dc2`, commit 5a147e9, clean tree. Stopped by hand at 374 s of simulated time.
Evidence: validation_logs/20261225/sector_division/n7_fact_dc2 (launch.log, run.json, tf_lag.csv), validation_logs/20261225/n7_fact_dc_check/dc2_live.txt (the running programs).

- **What happened:** the start of 5ci worked this time, all seven SLAM programs took in scans. The team drove 5 m in all during its start-up and then stood still. The allocator sent 0 jobs
  and wrote 0 lines: it had lost its message box (shared memory `fastrtps_port26711`, marked "(deleted)" in its own memory map). From 40 s on all seven SLAM programs refused every
  scan, although a new listener could place every scan; why that happened to all of them at the same moment is **not explained**.
- launch.log has 13 lines `Failed init_port fastrtps_port26711`. Six runs since 2026-12-22 have such lines and all six were lost; about 95 others have none. Every time the first
  errors were at the number that was free when the big group of programs started (program 25 to 38).
- **Cause, shown without Gazebo** (`eval/message_start_test.py`, Fast DDS 2.6 source): a program takes the first free number. When it inherits the number of a program that ended without
  a good-bye, those that had already sent to the old box go on sending there, and the new program hears nothing from them, without any error message. Which program left its box behind in
  the run is not known: normal ends do clean up.

| 25 programs send, a helper ends uncleanly, 60 programs start at once | Starts with a program that heard nothing |
|---|---|
| Fast DDS searches for numbers (as until now) | 5 of 5, one program each time |
| every program has a number of its own (new) | 0 of 5 |

- **Corrected:** the launch file gives every program its own number, never used twice, also after a restart (`langrobot_mapscale/dds_numbers.py`; a killed SLAM program came back with
  number 31 instead of 15). It applies to real robots too, where helpers end as well; not tried on one.
- **A lost start is seen early now:** a lost message box before the mission, or no job in its first 60 s (44 earlier runs: 20 s at the latest), ends the run (`eval/rviz_check.sh`).
- The time limit of 5bv (10 s) was tested against 3 s and 1 s: no difference. It stays. The first series of these tests was disturbed by files of my own aborted tests and is kept only as
  `tries_*_jammed_domain.txt` in validation_logs/20261226/message_start.

## 5ck. The factory run with one plan for the team (n7_fact_dc3) — GAZEBO-EXECUTED, COMPLETED, 9 of 9 checks, owner's RViz check open (2026-12-26)

Command: `START_TRIES=0 ./langrobot explore --robots 7 --distance 1 --formation double_column --world factory --sensor d455 --pictures --time 900 --name n7_fact_dc3`, clean_dev commit c636bb5, clean tree,
00:52 to 01:45, headless. Evidence: validation_logs/20261226/sector_division/n7_fact_dc3 (evidence.txt with ros2 node list, metrics.json, part_done.json, map.png, pictures, hall_3d), comparison scripts and
their output in validation_logs/20261226/n7_fact_dc3_check. First Gazebo run of the code of 5cf, 5ch and 5cj.

Same hall (same world hash), same camera, seed and end rule as n7_fast3. **Two things differ: the code and the start formation**, so the gain cannot be given to the code alone. One run each.

| | n7_fast3 (wedge, fffd912) | **n7_fact_dc3 (double column, c636bb5)** | Change |
|---|---|---|---|
| Mission time | 565 s | **385 s** | -32 % |
| Last exploring goal ended | 379 s | **296 s** | -22 % |
| 95 % of the floor known after | 246 s | **186 s** | -24 % |
| Way of all robots | 665 m | **521 m** | -22 % |
| Floor squares driven by two or more robots | 29.9 % | **20.2 %** | -9.7 points |
| Photos | 499 | **265** | -47 % |
| Floor mapped (official score) | 99.86 % | **99.95 %** | |
| Collisions, near-collisions | 0, 1 | **0, 0** | |
| Smallest distance to a thing, to a teammate | 0.05, 0.32 m | **0.16, 0.39 m** | |
| Standing at goals and planning, per robot | 81 s | **20 s** | |
| Waiting without a job, per robot | 133 s | **87 s** | |
| Error of the places at the photos: mean, largest | 0.044, 0.139 m | **0.042, 0.105 m** | |
| Outline never photographed | 24 of 1149 pieces | 59 of 1164 pieces | worse |
| 3D model, depth camera with real errors, against the whole hall, 10 cm: right, found | 96.3, 98.5 % | 97.6, 96.5 % | |
| the same, walls between 3.5 and 5 m: found | 95 % | 85 % | worse |

Both 3D models in the table are built with today's converter; n7_fast3 as built on 2026-12-25 reaches 98.9 and 90.9 % against this hall (it left the high walls out).

- **The start fault of 5cj did not come back:** 0 lost message boxes, no program attached to a deleted one, first job 14 s after the start of the mission, all seven SLAM programs took in every scan, transform
  lag -0.1 s. One good start does not prove a rate: about 6 of 100 starts failed before.
- **Short stops hold with SLAM errors:** the places are as exact as before although the robots stand still for 16 s instead of 54 s each. This was the open question of ADR 0013.
- **The price of fewer photos** is the upper part of the hall: shelves between 2.1 and 3.2 m are seen in 72 % instead of 81 % of the pieces, between 3.2 and 4.3 m in 41 % instead of 50 %.
- **A hole in the floor of the 3D model**, 1 m2 at x 1.2 to 2.7, y 7.6 to 9.0. The planner knew it: a photo place for these two squares was still on its list when the round ended because it brought too little
  per minute. 7 places were left. Rule of the end, not a fault.
- **Against the offline simulation:** it gave 330 to 375 s and 12 to 19 % for this start; Gazebo gave 385 s and 20.2 %. Slightly too good, as expected without SLAM errors and computing time.
- **What is left of the overlap** (points of the 20.2 %): photo trips 10.2, exploring 6.7, common start 3.2. After the last exploring goal come 89 s, in which each robot stands without a job for 42 s on average.
- **Colour photos alone** (network): 81.5 % right, 73.1 % found. Still no replacement for the depth camera; most is missing above 3 m.
- All 53 programs with an error at the end stopped after the signal to stop, as many as in n7_fast3.

## 5cl. Every photo kept, the few that are enough chosen after the drive, a quicker end and less overlap — PLANNED (offline: recorded photos, eval/fastsim.py), NOT RUN IN GAZEBO (2026-12-26)

Answer to what n7_fact_dc3 (5ck) left open: high walls 85 %, a hole of 1 m2 in the floor, a slow end, 20.2 % overlap. Decision: [ADR 0014](adr/0014-keep-every-photo-and-choose-at-the-end.md).
Evidence: `validation_logs/20261226/improve_study` (README; `build/` with scripts, output, missions). **UNVERIFIED IN GAZEBO.**

**3D model from recorded photos** (n7_pictures_real2, GAZEBO-EXECUTED on 2026-12-24, 3414 photos; the errors of a real camera are simulated; against the whole hall, within 10 cm):

| Photos | Right | Found | Walls between 3.5 and 5 m found |
|---|---|---|---|
| 300, chosen on the spot by the rule until now | 97.3 % | 95.0 % | 82 % |
| **340, chosen after the drive** (final setting) | 94.7 % | **98.5 %** | **98 %** |
| 246, chosen with a coarser setting | 96.1 % | 98.1 % | 96 % |
| only the first 300 s, all 1053 | 99.2 % | 78.4 % | 27 % |
| only the first 300 s, 227 chosen from them | 96.5 % | 91.7 % | 83 % |

The points are less exact than with the old rule: photos from farther away show the high walls, and their depth is less exact. The first 300 s are a drive that was not finished.
The real command (`convert --source sensor --photos chosen --camera-errors`, coarser setting) gave the same 246 photos.

**Whole missions** (seven robots, real nodes, kinematic model, `--pose-error 0.1 --sees 4`, `eval/fastsim.py`; the same six starts for each column: factory, double column, and warehouse, V; three seeds each). The simulation repeats
itself exactly, so a difference in one start comes from the code, but how large it is depends on the start:

| | Before (04dac5e) | Photos and quick end | **and the waiting rule (chosen)** |
|---|---|---|---|
| Mission, mean (sd) | 328 (29) s | 269 (30) s | **273 (29) s** |
| Last exploring goal given | 248 s | 249 s | **226 s** |
| Way of all robots | 392 m | 311 m | **277 m** |
| Floor squares driven by two or more robots | 15.3 % | 11.9 % | **9.4 %** |
| Photo trips | 31 | 4 | **3** |
| Photos taken, used for 3D | 225, 225 | 1035, - | **931, 138** |
| Floor squares without a photo | 8.7 | - | **2.3** |
| Contacts | 0 | 0 | **0** |

**The waiting rule on ten starts.** After six starts the overlap was lower but the time 4 s longer, and the rule set beforehand was "overlap lower and time not longer". So four starts more were added for both versions, also decided before
seeing them. Ten starts: time 279.6 -> 273.1 s (difference -6 +- 10 s, standard error), way 320 -> 279 m, overlap 14.0 -> 9.9 % (less in 9 of 10). Factory -27 +- 7 s, less in 5 of 5; warehouse +14 +- 15 s, less in 1 of 5.

**What the photos show of the true hall** (camera places without errors, within 10 cm; old: all saved photos, new: the chosen ones):

| Start | Photos | Whole hall | Walls between 3.5 and 5 m |
|---|---|---|---|
| Factory 1, 2, 3 | 247, 254, 263 -> 161, 163, 165 | 92.4, 92.5, 92.5 -> 92.8, 92.6, 92.5 % | 82, 83, 83 -> 84, 87, 82 % |
| Warehouse 1, 2, 3 | 189, 209, 189 -> 116, 109, 115 | 95.3, 96.4, 95.4 -> 96.2, 97.2, 96.9 % | 85, 89, 85 -> 91, 94, 92 % |

**Not solved: the high walls in the factory** (84 %, goal 90 %). The whole recorded drive above reaches 98 % because it lasted 911 s. All 1000 photos of a short mission show 84 to 89 %. The planner counts a wall as photographed from 0.6 to
4 m away, and the camera sees a wall of 5 m up to its top only from about 4.5 m. Solved offline in 5cm.

Tried and rejected:
- **Unknown floor given out as work** (every square of unknown floor belongs to the nearest place to explore, and the plan shares it out evenly): four starts, 264 -> 302 s, way 310 -> 323 m, overlap 12.0 -> 15.1 %.
- **The waiting rule with 90 s counted from the start of the waiting**: one start 76 s longer, because a robot was sent 22 m to a place that a teammate stood 3 m from.
- **Counting every photo without changing the end**: less way, but no time saved (324 -> 336 s, four starts). **Total way counted double in the plan**: worse than without.

Tests on the final code, 2026-12-26: langrobot_mapscale 882, langrobot_formation 379, langrobot_depth3d 75, langrobot_cli 56, all passed; `ruff check .` clean. Tests that fail on the code before: a robot does not go on through the hall after the end of an aisle; the round ends soon when nobody has anything to do; a waiting robot leaves a place to the teammate that is on
its way. One old test was wrong and is corrected (99dfde6): `test_record_shutdown` failed on a busy computer, because its clock stood still before the recorder had started.

Recording for RViz (`eval/rviz_check.sh`, `./langrobot replay`): tried with real ROS and a made-up mission of 12 s, no Gazebo: 1 recorder, closed 1 s after the signal, map, clock and names of the robots came back at the replay.
The RViz window was not opened.

Not covered: SLAM and computing time of the real system; changing errors of the places; the choice was tuned on one recorded drive and on these offline missions; everything in Gazebo.

## 5cm. The tops of the outer walls — PLANNED (offline: eval/fastsim.py), NOT RUN IN GAZEBO (2026-12-26)

Answer to "not solved" in 5cl: 84 % of what is higher than 3.5 m in the factory was on a chosen photo, goal 90 %. Evidence: `validation_logs/20261226/improve_study/build` (`tops.py`, `line.py`, `table.py`, `missions/`, `src_K`, `src_L`).
**UNVERIFIED IN GAZEBO** when this was written; the run of the same day is in 5cn.

**Cause.** The planner took a wall as photographed from 0.6 to 4 m away. The camera (0.35 m high, 15 degrees up, 45.7 degrees to the upper edge of the picture) shows a wall of 5 m up to the top only from 4.54 m on; beyond 6.0 m its
depth is not used any more. In two finished missions 7 and 12 % of the outer walls above 3.5 m were on no photo at all, most of it in the corners.

**Rule** (`views.Tops`, launch argument `wall_height_m`, standard 5 m). Every piece of an outer wall also needs one photo from that distance. An outer wall is one with the unknown behind it that surrounds the whole map. Photos taken in
passing count; a robot drives only for 2 m of wall or more, and for 4 m or more while the team still explores, because half of what the early trips photographed was later seen by teammates in passing.

**Six starts** (the same as in 5cl; mean; against the true hall, camera places without errors, within 10 cm):

| | Before (5cl) | Tops, always the same limit | **Tops, twice the limit while exploring (chosen)** |
|---|---|---|---|
| Walls between 3.5 and 5 m, **factory**, chosen photos | 84.3 % | 91.0 % | **90.7 %** (92, 89, 91) |
| ... warehouse | 92.3 % | 94.0 % | **94.0 %** (93, 95, 94) |
| ... factory, all photos | 86.3 % | 92.7 % | **92.7 %** |
| Whole hall, factory / warehouse | 92.6 / 96.8 % | 94.2 / 97.5 % | **93.9 / 97.5 %** |
| Mission | 273 s | 284 s | **282 s** (factory 294, warehouse 270) |
| Way of all robots | 277 m | 309 m | **291 m** |
| Floor squares driven by two or more robots | 9.4 % | 11.5 % | **10.0 %** |
| Photo trips | 3.2 | 11.5 | **8.3** |
| Photos taken, used for 3D | 931, 138 | 1082, 140 | **995, 139** |
| Contacts | 0 | 0 | **0** |

The factory pays about 23 s and 16 m for its walls; single starts differ by 25 s and more either way, so the times are not exact. One of the three factory starts stays just below the goal (89 %).

- With `wall_height_m` 0 the mission `vw3` repeats 5cl in every number: nothing else changed.
- The planner needs 0.6 to 0.9 s instead of 0.35 to 0.5 s for one round (every 3 s, final maps, this computer).
- **High things inside the hall** (racks, 17 % of what is higher than 3.5 m in the factory) are not asked for, because the flat map does not say how high they are: 77 % on a photo in the mission looked at.

Tests on the final code, 2026-12-26: langrobot_mapscale 887, langrobot_formation 379, langrobot_depth3d 75, langrobot_cli 56, all passed; `ruff check .` clean. On the first try two tests failed, rightly: with `picture_rule:=needed` the recorder threw away
the photos that robots had been sent for. The tops are now asked for only with the standard rule `all`. New: the distances against the camera model itself, only outer walls have a top, a hall that the old rule left with 37 % of its tops gets more
than 90 %, distance counts along the picture, tops count half while somebody explores. The hall test and the distance test fail with the old distances.

Not covered: everything in Gazebo; halls whose outer walls are lower or higher than 5 m (then `wall_height_m` has to be given); a wall behind things that are lower than the wall but hide it on the flat map.

## 5cn. The factory run with every photo kept, the waiting rule and the wall tops (n7_fact_dc4) — GAZEBO-EXECUTED, COMPLETED, 9 of 9 checks, owner's RViz check open (2026-12-26)

Command: `START_TRIES=0 ./langrobot explore --robots 7 --distance 1 --formation double_column --world factory --sensor d455 --pictures --time 900 --name n7_fact_dc4`, clean_dev commit 5a09d2f, clean tree, 14:25 to 15:11, headless.
Evidence: validation_logs/20261226/sector_division/n7_fact_dc4 (evidence.txt with ros2 node list, metrics.json, part_done.json, map.png, pictures, hall_3d, replay_bag), comparison scripts, their output and two pictures of the RViz replay
in validation_logs/20261226/n7_fact_dc4_check. First Gazebo run of the code of 5cl and 5cm.

Same hall, camera, seed, start formation and end rule as n7_fact_dc3 (5ck): **only the code differs.** One run each, so there is no spread; offline, single starts differ by 25 s and more.

| | n7_fact_dc3 (c636bb5) | **n7_fact_dc4 (5a09d2f)** | Change |
|---|---|---|---|
| Mission time | 385 s | **312 s** | -19 % |
| 95 % of the floor known after | 183 s | **166 s** | -9 % |
| Way of all robots | 521 m | **392 m** | -25 % |
| Floor squares driven by two or more robots | 20.2 % | **10.6 %** | -9.6 points |
| Photo trips | 56 | **24** | -57 % |
| Floor mapped (official score) | 99.95 % | 99.77 % | 1 m2 less |
| Collisions, near-collisions | 0, 0 | **0, 0** | |
| Smallest distance to a thing, to a teammate | 0.16, 0.39 m | **0.18, 0.39 m** | |
| Error of the places at the photos: mean, largest | 0.042, 0.105 m | **0.032, 0.084 m** | |
| Walls of the map: mean distance to a true wall | 0.029 m | 0.039 m (all within 10 cm) | 1 cm worse |
| Outline never photographed | 59 of 1164 pieces | **20 of 1141 pieces** | |
| Photos kept, used for the 3D model | 265, 265 | 1190, **284** | 7 % more used |
| 3D model, depth camera with real errors, against the whole hall, 10 cm: right, found | 97.6, 96.5 % | 96.7, **98.1 %** | |
| the same, walls between 3.5 and 5 m: found | 85 % | **94 %** | goal 90 % reached |
| Floor without points in the 3D model | a hole of 1 m2 | **no hole** (0.1 of 516 m2 in all) | |

- **What 5ck left open is solved in this run:** high walls, the hole in the floor, the slow end (the round closed 15 s after the last exploring goal, before 81 s) and half of the overlap.
- **The simulation was right this time:** for this start (three seeds) it gave 266 to 316 s and 7.7 to 13.2 %; Gazebo gave 312 s and 10.6 %. High walls: 89 to 92 % on a chosen photo offline, 94 % found in the 3D model here (not the same measure).
- **What is left of the overlap** (points of the 10.6 %): photo trips 3.4, exploring 3.2, common start 3.1.
- **About 20 s are still wasted at the end.** The floor was known 196 s after the start. After 244 s robot3 went for one last look into a gap at x 27, y 16: 9 s waiting for the way that robot1 had reserved into the same corner, then
  9.3 m. It took 51 s, ended 19 s after the last photo trip and showed no new floor, only the missing side of a machine. robot1 passed 0.4 m from that place 29 s before the end of the look, but backwards, with its camera away from the gap.
  Cause: 5co, correction: 5cp.
- **Fewer photos in the 3D model are possible**, from the same drive (`choose: min_gain` in `depth3d.yaml`; right, found, high walls): 6 (standard) 284 photos 96.7, 98.1, 94 %; 12: 229 photos 97.3, 97.6, 92 %; 20: 191 photos 98.2, 97.0, 89 %.
- The start had no fault: first job 15 s after the start of the mission, transform lag -0.1 s. The 56 programs that ended with an error did so after the signal to stop, when the mission was over.
- **Recording for RViz:** 8 MB, 330 s, map, seven robots, goals, ways and photo places come back (`./langrobot replay n7_fact_dc4 --speed 4`). Two faults of the replay were found with it and corrected: `--speed` counted in the time of the
  computer, 7.8 times slower than the mission, and the view showed only a corner of the factory.
- Added later: the maps of robot1 and robot7 disagree by 0.33 m, more than the 0.20 m that the score allows (`map_merge_converged` false); see 5cq. Laid on each other the two maps agree: the measure was wrong (5cr).

## 5co. The late last look of n7_fact_dc4: cause found, three rules tried, none adopted — PLANNED (offline), NOT RUN IN GAZEBO (2026-12-26)

Evidence: `validation_logs/20261226/last_look_study` (README there; `asked.py`, `looks.py`, `missions/`, `src_M`, `src_N`, `src_P`). The last rule is on the local branch `claude/last-look-rule` (fbbce25), not on GitHub.

**Cause** (recorded data of the Gazebo run). robot1 stood free 7.7 m from the gap from 237 to 246 s and was never asked for the look; robot3 went at 258 s. A robot is asked only after 2 s without anything to do, but this waiting time
starts again after every vain question for a photo place, and the places that were left belonged to teammates. On the recorded map the allocator gives robot1 the look at once when the waiting time counts on.

**Rules tried**, six offline missions (`eval/fastsim.py`, the starts of 5cl and 5cm: three in the factory, three in the warehouse; mean; the first rule was stopped after two starts):

| | As it is | 1: every free robot is asked, looks up to 20 m | 2: the same, up to 10 m | 3: only after the exploration, up to 10 m |
|---|---|---|---|---|
| Mission | 282 s | two starts: 71 and 64 s longer | 293 s | 285 s |
| Single starts against "as it is" | | | +74, +56, -25, +16, +6, -59 s | 0, +21, 0, 0, 0, 0 s |
| Way of all robots | 291 m | | 279 m | 293 m |
| Floor squares driven by two or more robots | 10.0 % | | 7.5 % | 10.1 % |
| Contacts | 0 | 0 | 0 | 0 |

- Rules 1 and 2 also acted while others still explored. In factory start 1 two more early looks changed the whole mission from 94 s on; with single differences of 25 to 74 s either way, six starts do not tell whether rule 2 is better or worse.
- Rule 3 leaves every mission as it was until the exploration is over, so its differences are no chance: four missions are the same in every event, in one the last look comes 2 s earlier and nothing is gained, and one takes 21 s longer. There
  the robot that is asked first drives 9.6 m to the look; without the rule a teammate that became free 2 s later had 4.5 m.
- **Decision:** the limit set before the last comparison was "on average no longer than before". No rule met it, so the code stays as it is. The 20 s at the end of `n7_fact_dc4` can come back. (Later the same day another rule was adopted: 5cp.)

Not covered: Gazebo; how much time rule 3 would have saved in `n7_fact_dc4` itself. Not tried: to give the look to the robot with the shortest way, also when that robot becomes free only in a few seconds.

**The tests now have a ROS network of their own.** `test_formations.py` and `test_mission_node.py` start real ROS nodes and used domain 0, the one of the runs. On 2026-12-26 between 15:55 and 15:58 the safety monitor of a running simulation
(`follow_warehouse_s1`, another task) saw them as programs that could drive the robots, and held the swarm; that run is invalid. `conftest.py` now sets a domain from 20 to 49.

Tests on this code, 2026-12-26: langrobot_mapscale 888, langrobot_formation 380, langrobot_depth3d 75, langrobot_cli 56, all passed; `ruff check .` clean. No robot code changed since 5cn.

## 5cp. The nearest free robot takes the last look: adopted — PLANNED (offline), NOT RUN IN GAZEBO (2026-12-26)

Continues 5co. Evidence: `validation_logs/20261226/last_look_study` (`pairs.py`, `debug/`, `missions/Q_*`, `R_*`, `B_*`, `src_Q`, `src_R`, `src_B`).

**Why rule 3 of 5co lost 21 s in factory start 2** (the mission repeated with every decision written down). robot5 stood free 4.5 m from the gap and was refused, because a teammate was at work beside it. When that one left, it was the turn of
robot6, 9.6 m away.

**Rule** (`allocator.dispatch_gaps`, `gap_turn`). While somebody explores nothing changes. After that, every robot that has been free for 2 s is asked for the gaps, also when all photo places that are left belong to teammates; in every step the
nearest one first and one of the others in turn.

**Ten starts**, each with the code of 5co and with the rule; four of them (factory 4 and 5, warehouse 4 and 5) had not been used for this problem before:

| | Before | With the rule | Difference, mean +- sd |
|---|---|---|---|
| Mission | 293.2 s | **290.3 s** | -2.9 +- 8.2 s |
| Way of all robots | 303.4 m | 303.3 m | -0.1 +- 5.1 m |
| Floor squares driven by two or more robots | 10.7 % | 11.1 % | +0.4 +- 0.9 |
| Floor mapped | 98.25 % | 98.24 % | -0.01 +- 0.03 |
| Contacts | 0 | 0 | 0 |

- Six missions are the same in every event. The others: factory 1 +7 s, factory 2 -3 s, warehouse 4 -23 s, warehouse 5 -10 s.
- **On average no gain is shown:** 2.9 s are within the spread. The rule was kept because it met the limit set before ("no longer than before") and because it corrects the case of the Gazebo run: on the recorded map of `n7_fact_dc4` robot1
  gets the look that it was never asked for (test; the code before fails it).
- A version with looks of at most 10 m after the exploration came first (292.6 s). It was dropped after its ten missions: the limit jumped back to 20 m whenever somebody explored again. In warehouse 5 robot2 was refused at 11 m and robot1 sent
  19 m to the same gap 2 s later. So the final rule was chosen with these ten starts known, which favours it a little.

Tests on this code, 2026-12-26: langrobot_mapscale 892, langrobot_formation 380, langrobot_depth3d 75, langrobot_cli 56, all passed; `ruff check .` clean. New: the recorded map of `n7_fact_dc4` after and during the exploration; the nearest robot
gets the look although it was asked last; after the exploration two robots are asked in every step.

Not covered: Gazebo. How much time the rule would have saved in `n7_fact_dc4` is not known.

## 5cq. The present code in the warehouse, V start (n7_ware_v3) — GAZEBO-EXECUTED, COMPLETED, 9 of 9 checks, owner's RViz check open (2026-12-26)

Command: `START_TRIES=0 ./langrobot explore --robots 7 --distance 1 --formation v --world warehouse --sensor d455 --pictures --time 900 --name n7_ware_v3`, clean_dev commit da22e99, clean tree, 18:33 to 19:15, headless.
Evidence: validation_logs/20261226/sector_division/n7_ware_v3 (evidence.txt with ros2 node list, metrics.json, part_done.json, map.png, pictures, hall_3d, replay_bag); comparison scripts and their output in validation_logs/20261226/n7_ware_v3_check.

Same hall, camera, seed, start formation and end rule as n7_ware_v1 (5ce); the launch arguments differ only in the output folder. **The difference is all code between the two runs (5cf to 5cp), not one rule.** One run each, so there is no spread.

| | n7_ware_v1 (3f59e7c) | **n7_ware_v3 (da22e99)** | Change |
|---|---|---|---|
| Mission time | 416 s | **291 s** | -30 % |
| 95 % of the floor known after | 173 s | **133 s** | -23 % |
| Way of all robots | 448 m | **326 m** | -27 % |
| Floor squares driven by two or more robots | 20.6 % | **14.1 %** | -6.5 points |
| Photo trips | 37 | **21** | -43 % |
| Floor mapped / not mapped | 99.47 % / 2.20 m2 | **99.74 % / 1.10 m2** | half as much missing |
| Collisions, near-collisions | 0, 0 | **0, 0** | |
| Smallest distance to a thing, to a teammate | 0.10, 0.51 m | **0.19**, 0.45 m | |
| Blocked goals | 10 | **3** | |
| Error of the places at the photos: mean, largest | 0.054, 0.277 m | **0.046, 0.139 m** | |
| Largest disagreement between the maps of two robots | **0.115 m** | 0.200 m | worse, see below |
| Photos kept, used for the 3D model | 198, 198 | 989, 250 | |
| 3D model, depth camera with real errors, against the whole hall, 10 cm: right, found (*) | 96.7, 93.7 % | 96.2, **97.0 %** | |
| the same, walls between 3.5 and 5 m: found (*) | 82 % | **92 %** | |

(*) Both runs with the present converter, against the same hall: surfaces below 5 m, up to 10 m away in every 4th photo of n7_pictures_ware1 and n7_ware_v3 or any photo of n7_ware2 and n7_ware_v1.

- **The end is still slow: about 48 s.** 243 s after the start 99.72 % of the floor were known; the rest of the mission added 0.02 points. robot6 was sent to a look into a gap at (14.8, -3.2). The allocator had counted 10.3 m, robot6 drove
  20.6 m in 54 s, because Nav2 took another way, round the west end of the racks. It was the only one of 60 goals that became more than 5 m longer than planned (n7_ware_v1: 2 of 79). Only after it came the last photo trip, 19 s, to a place that
  had not been in the list before.
- **The rule of 5cp is neither confirmed nor refuted.** Two looks were given after the exploration (robot2, robot5), both to the nearest free robot. The slow look of robot6 was given 7 s before the last exploring goal ended, when the rule does not act yet.
- **The maps of robot3 and robot4 disagree by 0.200 m**, just over the limit of the score (0.20 m), so `map_merge_converged` is false. The same flag was false in n7_fact_dc4 (0.33 m, robot1 and robot7), which 5cn did not say. Floor and
  walls of the merged map are not worse than in n7_ware_v1 (free IoU 0.972 and 0.970, occupied IoU 0.175 and 0.162). The cause was not known (later: the measure is wrong, the maps differ by 0.10 m at most, 5cr); robot3 believed to stand up to
  12 cm beside its true place from 180 s on, robot4 up to 4 cm on the other side.
- **A false alarm of the 3 m check, corrected.** `claims_check.json` of the run reports two goals 1.84 m apart at 157 s. The goal of robot6 in question had been called off at 113 s; `eval/check_claims.py` did not know that event. With the
  correction: 202 goals checked, smallest distance 3.11 m, no breach. The record of the run is left as it is; the new result is in the check folder (`claims/`). Test: the check before the correction fails it.
- **What is missing in the 3D model:** about 3.5 m2 of the east wall high up behind the stairs, in both runs, and 0.7 m2 of floor in small pieces, the largest 0.25 m2 (n7_ware_v1: 1.35 m2, 0.3 m2).
- Start without a fault: first goal 19 s after the start of the mission, transform lag -0.1 s. All programs that ended with an error did so after the signal to stop.
- Not covered: the owner's look in RViz (`./langrobot replay n7_ware_v3 --speed 4`), a second run, a real robot.

## 5cr. The four open points of n7_ware_v3: one cause of the slow end corrected, one wrong measure, one limit of the camera — PLANNED (offline), NOT RUN IN GAZEBO (2026-12-26)

Continues 5cq. Evidence: `validation_logs/20261226/end_study` (README there with the rule for the comparison, written before the results were read; `late*.py`, `shift.py`, `sight.py`, `missions/S_*`, `T_*`, `src_S`, `src_T`). Everything below is worked
out from the recorded data of the run or from offline missions.

**1. The slow end had two causes.**

- *The way was counted too short.* At 217 s robot6 got the look at (14.5, -5.5) for 10.3 m, through an aisle whose middle is 0.35 m from the racks at the narrowest place and in which robot4 stood. robot6 planned 22.1 m round the racks (its request to
  the route reservation, `reservation.jsonl` id 88), before it moved, and drove it. Nobody compared the two numbers. **Now** a look into a gap or a photo place carries `way_max`, the counted way + 5 m. A robot whose own plan is longer gives the
  job back before it moves (`DECLINED`, with `way_m`); the allocator counts this way for this robot for 60 s, blames neither the place nor the robot, and asks the others. Places to explore are not touched.
- *Looks into gaps counted as exploring.* While a team explores, the top of a wall counts half, because teammates will pass there. Looks into gaps were sent without saying what they are, so the photo planner took them for exploring until the last one
  ended at 270.4 s. The last photo place (7.8, 3.3) is worth 8 pieces, exactly the least that is offered. The planner replayed on the recorded maps and photos gives the recorded numbers of pieces at every time looked at, and offers
  a place for these pieces from 235 s on when tops count in full, and none when they count half; in the run it was offered at 273 s.
  robot2 had been free since 252 s. **Tried and not adopted:** these jobs say what they are (`rule2_not_adopted.patch`), see the table.

Tests: the recorded map of the run (robot6 gives the look back, a teammate gets it, robot6 goes when nobody else is near) and the robot's own check of its plan. The code before fails both.

Ten starts of 5cp, each with the code before, with the first correction, and with both. The limit, set before: on average not longer, no contact, not less floor.

| | Before | **1: jobs given back (adopted)** | 1 and 2: looks told apart (not adopted) |
|---|---|---|---|
| Mission | 290.3 s | **290.1 s** | 295.7 s |
| Difference, mean +- sd | | -0.2 +- 0.6 s | +5.4 +- 9.9 s |
| Way of all robots | 303.3 m | 302.0 m | 306.1 m |
| Floor squares driven by two or more robots | 11.1 % | 11.1 % | 11.4 % |
| Floor mapped | 98.24 % | 98.24 % | 98.24 % |
| Photo trips | 9.1 | 9.2 | 10.0 |
| Contacts | 0 | 0 | 0 |

- **The first correction** changes nothing in nine missions. In factory start 4 it stopped one drive of 23.1 m that was worth 9.7 m at most: 2 s and 13 m less. So offline it shows that nothing gets worse, and hardly any gain. The case of the
  Gazebo run is rare: 3 of 139 goals in the two warehouse runs with the V start.
- **The second** made five missions 3 to 25 s longer, one 10 s shorter, four as long as before. The last trip is given earlier, but more small trips are given too (8 pieces, the least that is offered), and several end in front of a teammate
  or without a way. So the photo planner still takes looks into gaps for exploring, and the last trip of `n7_ware_v3` (19 s) can come back.

**2. The maps of two robots do not disagree by 0.2 to 0.33 m; the measure was wrong.** `map_merge_converged` lays every map on the true walls. They are solid blocks there, so a map fits as well on the outer side of a wall, 0.15 m away. In
`n7_fact_dc4` it says 0.33 m for robot1 and robot7; the places where these robots believed to be were never more than 0.09 m wrong. New in `eval/score.py`: `robot_map_shift` and `robot_maps_agree` lay the two maps on each other, with the
same limits ([METRICS.md](../src/langrobot_mapscale/METRICS.md)). All old fields stay as they are (scored again on a copy of `n7_ware_v3`: no old value changed). 13 recorded runs:

| Run | Before: largest | Two maps on each other: largest | Believed places, two robots, largest mean difference of the errors |
|---|---|---|---|
| n7_ware_v3 | 0.200 m | **0.103 m** | 0.067 m |
| n7_fact_dc4 | 0.330 m | **0.079 m** | 0.062 m |
| n7_fact_dc3, n7_fast2, n7_fast3, n7_ware2, n7_ware_v1 | 0.094 to 0.192 m | 0.056 to 0.079 m | 0.039 to 0.084 m |
| n7_ware_v2 (one robot without a map) | none | 0.090 m | 0.135 m |
| n7_pictures_front6 | not scored | 0.177 m | 0.122 m |
| n7_pictures_real1, real2, ware1 (known bad) | 0.432, 0.303, 0.347 m | **0.325, 0.251, 0.340 m** | 0.277, 0.209, 0.319 m |
| n7_fast1 | 0.258 m | 0.079 m | 0.218 m |

- The three runs with bad maps are still found, the ten others pass. The tolerance for pairs that share one straight wall was set with these runs known (`n7_fact_dc4`, robot5 and robot7).
- It judges the maps, not where the robots believed to be: `n7_fast1` passes although two of its robots were 0.22 m apart in their errors on average. Pairs with too little in common are left out (9 of 21 in `n7_fact_dc4`).

**3. The wall behind the stairs cannot be photographed well from the floor.** Rays from 2008 places on the free floor through the 3D model of the hall, camera 0.35 m high, up to 43 degrees up, at most 65 degrees from the side: of 56 pieces of
this wall (y 0.5 to 4 m, z 2.5 to 4.75 m) 40 can be seen from at most 6 m away, 12 only from farther, 4 from nowhere. The 16 are 3.0 m2, about what is missing (3.5 m2). The depth of the D455 is used up to 7 m. A free wall beside it: 16 of 16. **Not
corrected:** it needs a higher camera, or it stays open in the model. No points are made up for it.

**4. Whether the nearest robot takes the last look (5cp)** stays open: in `n7_ware_v3` both looks after the exploration went to the nearest free robot, but it needs a run in which that is not so anyway. Only another Gazebo run can show it.

Tests on this code, 2026-12-26: langrobot_mapscale 900, langrobot_formation 380, langrobot_depth3d 75, langrobot_cli 56, all passed; `ruff check .` clean. Not covered: Gazebo, the owner's look in RViz, a real robot.

## 5cs. The last photo trips and the closed aisle of n7_ware_v3: corrected — PLANNED (offline), NOT RUN IN GAZEBO (2026-12-26)

Evidence: `validation_logs/20261226/end_study` (README with the decision rule, written before any result; `src_S` the code of 5cr, `src_Y` this code, `missions/S_*` and `Y_*` with the starts 6 to 10, `newpairs.py`).

**Two causes of lost time in the recorded data of `n7_ware_v3`:**

- **A closed aisle.** robot4 stood in a narrow aisle and got the goal (12.13, -0.88) at 207, 222 and 237 s. The planner found no path each time. The aisle was closed for the team until 252 s, and robot6 drove 20.6 m round the racks instead of
  10 m through it (the detour of 5cr). Five more robots in one other Gazebo run and three offline missions had the same; no second or third try found a path.
- **A last trip for almost nothing.** Everything was done at 275 s; robot2 then drove 19 s for 8 pieces of 1737. It was free since 252 s, but the place was offered only after the last look into a gap.

**Corrections:**

1. A robot in an aisle does not get a goal again to which no path led (within 0.5 m). When the newest map shows no other one, the aisle is free at once (`alloc.AislePass.closed`).
2. When nobody explores any more, a photo trip must end before the last other job, or bring enough for the time by which the mission becomes longer: 1 % of all pieces per 30 s, all robots together. That is the limit that already ended the
   round, no new number (`tours.worth_going_on`).
3. Looks into gaps say what they are (`kind: look`), so the last photo places are offered while they still go on. Alone this made ten missions 5 s longer (5cr); together with 2 it does not.

**Ten starts that nobody had looked at before** (`eval/fastsim.py`, five in the factory with the double column, five in the warehouse with the V), each with the code of 5cr and with this code:

| | Before | Now | Difference, mean +- sd |
|---|---|---|---|
| Mission | 293.1 s | **280.8 s** | -12.3 +- 13.6 s |
| Way of all robots | 304.6 m | 301.1 m | -3.5 +- 5.7 m |
| Floor squares driven by two or more robots | 10.6 % | 9.8 % | -0.8 +- 1.2 |
| Floor mapped | 98.27 % | 98.31 % | +0.04 +- 0.10 |
| Photo trips | 10.1 | 10.5 | +0.4 +- 1.2 |
| Pieces finished, of the possible ones | 94.98 % | 95.13 % | +0.15 +- 0.69 |
| Contacts | 0 | 0 | 0 |

- Single starts: factory 6 to 10: -28, -20, 0, +1, -13 s; warehouse 6 to 10: -15, +8, -34, -19, -3 s. Factory 7 lost 0.8 points of finished pieces, the most of all.
- The rule set before was: on average shorter, no contact, not less floor (0.05 points), at most 1 % fewer pieces. It is met, so the corrections are adopted. They were compared together; what each of them brings alone is not known.
- A goal in an aisle was repeated after "no path" four times in the ten missions before and never now.
- The first version left out robots instead of places. The unit test of the end of the round failed with it: a free robot could not take the place of a stuck teammate any more. It was replaced after three of its ten missions; the reason was the
  test, not the results (README).

Tests on this code, 2026-12-26: langrobot_mapscale 906, langrobot_formation 380, langrobot_depth3d 75, langrobot_cli 56, all passed; `ruff check .` clean. New, with the numbers of the recorded run, and failing with the code before: the goal
without a path, the last trip with nobody, a looking and an exploring teammate at work, looks not counted as exploring.

Not covered: Gazebo; other formations and halls.

## 5ct. n7_ware_v4, the Gazebo run for 5cr and 5cs — ABORTED, NO RESULT: the battery of the computer was empty (2026-12-26)

Command: `START_TRIES=0 ./langrobot explore --robots 7 --distance 1 --formation v --world warehouse --sensor d455 --pictures --time 900 --name n7_ware_v4`, clean_dev commit 5d0d50f, clean tree, started 23:12, headless.
Evidence: `validation_logs/20261226/sector_division/n7_ware_v4` (ABORTED.txt; the folder is kept).

The charger was not connected since about 22:30 (87 % at 22:36, 5 % at 23:38), and at 23:41 the computer shut down, 198 simulated seconds into the mission. Load, memory and the run lock were checked before the start, the power supply was not.

Until then the run was like `n7_ware_v3` at the same second: 429 and 430 m2 known, 252 and 250 m driven by all robots, 1427 and 1425 finished pieces, no crashed program. **This says nothing about the corrections of 5cr and 5cs:** in
`n7_ware_v3` the time was lost after that, from 207 s on. A repeated run gets a new name.

## 5cu. The corrected code in the warehouse, V start (n7_ware_v5) — GAZEBO-EXECUTED, COMPLETED, 9 of 9 checks, seen by the owner in RViz (2026-12-27)

Command: `START_TRIES=0 ./langrobot explore --robots 7 --distance 1 --formation v --world warehouse --sensor d455 --pictures --time 900 --name n7_ware_v5`, clean_dev commit bc333b1, clean tree, 00:05 to 00:48, headless. Charger connected.
Evidence: `validation_logs/20261227/sector_division/n7_ware_v5` (evidence.txt with ros2 node list, metrics.json, part_done.json, map.png, pictures, hall_3d, replay_bag); comparison scripts and their output in
`validation_logs/20261227/n7_ware_v5_check`.

Same hall, camera, seed, start formation and end rule as `n7_ware_v3` (5cq); the difference is the code of 5cr and 5cs. One run each, so there is no spread; without any change a mission differs by 10 to 60 s by chance.

| | n7_ware_v3 (da22e99) | **n7_ware_v5 (bc333b1)** | Change |
|---|---|---|---|
| Mission time | **291 s** | 297 s | +6 s |
| 95 % of the floor known after | 133 s | **116 s** | -17 s |
| All floor but 0.3 m2 known after | 238 s | **216 s** | -22 s |
| Rest of the mission after that | **53 s** | 81 s | +28 s |
| Way of all robots | **326 m** | 334 m | +2 % |
| Floor squares driven by two or more robots | 14.1 % | **13.8 %** | -0.3 points |
| Photo trips | 21 | **13** | -8 |
| Floor mapped / not mapped | 99.74 % / 1.10 m2 | **99.83 % / 0.69 m2** | |
| Collisions, near-collisions | 0, 0 | 0, 0 | |
| Smallest distance to a thing, to a teammate | **0.19**, 0.45 m | 0.16, **0.50 m** | |
| Blocked goals | 3 | **1** | |
| Error of the places at the photos: mean, largest | 0.046, 0.139 m | **0.036, 0.114 m** | |
| Photos kept, used for the 3D model | 989, 250 | 1018, **180** | |
| 3D model, depth camera with real errors, against the whole hall, 10 cm: right, found (*) | 96.3, 96.8 % | **97.1**, 96.7 % | |
| the same, walls between 3.5 and 5 m: found (*) | 91 % | 92 % | |

(*) Same converter, against the same hall: surfaces below 5 m, up to 10 m away in every 4th photo of n7_pictures_ware1, n7_ware_v3 and n7_ware_v5 or any photo of n7_ware2 and n7_ware_v1. That hall has more photos than the one of 5cq, so the
figures of n7_ware_v3 differ by 0.1 to 1 from there.

- **The slow end is not solved.** The hall was known 22 s earlier, but the end became 28 s longer. The gain of 12 s that ten offline missions gave (5cs) did not show in this run.
- **Cause: trips to gaps where nothing is.** After 216 s four trips still went to rests of unknown floor: two looks into gaps (35 and 26 s) and robot7 twice to the same spot between the racks (refused with "no Nav2 path", then 19 s). The
  allocator expected 9 to 22 m2 of new floor from each. They brought none: the free floor stayed between 419.8 and 420.1 m2. The same trips are in `n7_ware_v3` (one look, 53 s, 22 m2 expected) and at the end of `n7_fact_dc4`. The expected gain counts
  everything unknown behind the gap, also the inside of racks and the space behind walls.
- **They also follow one another.** The second look was given 23 s after the first one began, the trip of robot7 14 s after that. For the first one robot3 was sent from 6.1 m away; robot1, which stood 2.8 m from the place, had been given a photo trip 1 s before.
- **What this run says about each correction:** no robot was refused a goal inside an aisle, and no way was more than 5 m longer than counted, so the first correction of 5cs and that of 5cr had nothing to do. There was no photo trip after
  everything else: one place was left from 256 s of the log on and nobody was sent there, as the second correction intends.
- **The maps of the robots agree:** `robot_maps_agree` true, largest shift 0.079 m; the old measure (`map_merge_converged`) is true as well.
- The 3 m check: 189 goals, smallest distance 3.02 m, no breach. Transform lag at most 0.3 s. No program ended before the signal to stop.
- The owner's look in RViz (2026-12-27, replay of the recording, twice): "it look right", with two remarks. (1) Global Status showed an error: "Fixed Frame: No tf data".
  The recording holds no frames; the picture itself was right. Since then the replay gives RViz the frame, and the status is Ok (checked on `n7_ware_v3`).
  (2) Many robots work in the same area where two would do. Measured from `truth.csv`: after the first 45 s, 3 or more robots stood within 4 m of each other 36 % of the time;
  seven robots at random places in such a hall would do so 34 % of the time. Open.
- Not covered: a second run, a real robot.

## 5cv. The useless looks at the end of the mission: left out — PLANNED (offline), NOT RUN IN GAZEBO (2026-12-27)

Evidence: `validation_logs/20261227/useless_looks_study` (README with the decision rule, written before the first mission; `looks_gain`, `visible`, `table`, `late_when`, `recorded`, `crowd2` with their
results, `pairs_W.txt`). The missions are in `validation_logs/20261226/end_study/missions`: `Y_*` the code of 5cs, `W_*` this code, starts 11 to 15; the code of both in `src_Y` and `src_W`.

**The cause, in recorded Gazebo data.** In six runs 20 looks into gaps were expected to find 344 m2 of floor and found 3.7 m2. The expected gain counts every unknown cell within 5 m, also those
outside the walls and inside the racks. In 16 runs, all looks and second goals after 98 % of the floor was known (82 trips): the expected gain says next to nothing about the find (correlation 0.10
and 0.26 in the two halves of the runs), the unknown floor right behind the gap, inside the hall and up to 3 m deep, does (0.75 and 0.49). With less than 4 m2 of it 65 trips found 0.25 m2 each and took
23 s, with more 17 trips found 1.03 m2 each. The limit of 4 m2 was chosen on these runs.

**The change**, only when nobody explores any more:

1. A look into a gap is driven when 4 m2 or more lie behind it (`alloc.HiddenFloor`), or when it is over before the last other job.
2. A rest of up to 2.5 m that has been looked at once gets no second goal when less lies behind it.

Four regression tests, on the recorded maps of `n7_ware_v5` and `n7_ware_v3`; the code before fails them.

**Ten starts that nobody had looked at before** (five in the factory with the double column, five in the warehouse with the V):

| | Before | Now | Difference, mean +- sd |
|---|---|---|---|
| Mission | 290.9 s | **274.5 s** | -16.4 +- 19.4 s |
| Way of all robots | 307.8 m | 300.5 m | -7.3 +- 9.3 m |
| Floor squares driven by two or more robots | 12.2 % | 11.2 % | -0.9 +- 1.9 |
| Floor mapped | 98.36 % | 98.36 % | 0.00 +- 0.11 |
| Photo trips | 10.0 | 9.9 | -0.1 +- 1.0 |
| Pieces finished, of the possible ones | 95.06 % | 94.72 % | -0.34 +- 0.61 |
| Contacts | 0 | 0 | 0 |

Seven missions became shorter, three stayed the same, none became longer. In the factory 299.0 -> 293.8 s, in the warehouse 282.8 -> 255.2 s. The rule for the decision was: shorter on average, no contact, every mission
completed, at most 0.25 points less floor, at most 1 point fewer pieces. All hold.

Offline tests: 1422 passed, `ruff` clean (`end_study/tests_W_first.txt`, `tests_W_picture_round.txt`). In the first pass six older tests failed: they asked for a look without a map, which a mission
always has. They now say that the gap is worth the way.

**Not covered:** Gazebo, RViz, a real robot. The offline simulation has shown a gain before that one Gazebo run did not show (5cs, 5cu). Ten starts are few: the spread is as large as the gain.
Many robots in one area (the owner's remark in 5cu) is another question and still open.

## 5cw. Two small faults mended: a leader that fails at the start, and photo trips that are no longer needed — PLANNED (offline), NOT RUN IN GAZEBO (2026-12-27)

Evidence: `validation_logs/20261227/two_faults_study` (README with the decision rule, written before the first mission; `trips.py` with its results, `pairs_Z.txt`, `tests.txt`). The missions are in
`validation_logs/20261226/end_study/missions`: `W_*` the code of 5cv, `Z_*` this code, starts 16 to 20; the code of both in `src_W` and `src_Z`.

**Fault 1: the leader fails before it has divided the hall.** It was known as "the fixed areas stay" for camera robots. Reproducing it showed more: what the leader says before the start has no regions, this message became the
final division, and nobody got a goal. Hall of 16 x 9 m, 3 robots, one mission each:

| What fails at the start | Sensor | Before | Now |
|---|---|---|---|
| robot1, the leader | camera | COMPLETED after 23 s with 29 % of the floor | 184 s, 100 % |
| robot1, the leader | laser scanner | COMPLETED after 31 s with 87 % | 84 s, 99.9 % |
| only `division_leader.py` | camera | time limit, 38 % | 130 s, 100 % |
| only `division_leader.py` | laser scanner | time limit, 98 % | 69 s, 99.8 % |
| nothing | camera, laser scanner | 123 s, 68 s, 100 % | the same |

A division without regions now counts as none: one is made from the positions of the robots, after 8 s when the leader is silent and after 30 s when only its program is. Until then the mission cannot end. Robots with a
camera share the whole hall then, as in every other mission.

**Fault 2: a robot drives on to a photo that a teammate has taken meanwhile.** In four recorded Gazebo runs that was so at the end of 8 of 94 trips, for 2 to 22 s, together 60 s of robots. The photo planner now says
every 3 s what the photo of each trip still adds (`still` in `/team/views`); after two lists with nothing the allocator calls the robot back.

**Ten starts that nobody had looked at before** (five in the factory with the double column, five in the warehouse with the V). No leader fails in them, so they show only fault 2:

| | Before | Now | Difference, mean +- sd |
|---|---|---|---|
| Mission | 279.8 s | 275.9 s | -3.9 +- 12.3 s |
| Way of all robots | 297.9 m | 294.9 m | -3.0 +- 9.4 m |
| Floor squares driven by two or more robots | 10.8 % | 10.7 % | -0.2 +- 0.5 |
| Floor mapped | 98.44 % | 98.45 % | +0.01 +- 0.03 |
| Pieces finished, of the possible ones | 94.62 % | 94.41 % | -0.21 +- 0.66 |
| Contacts | 0 | 0 | 0 |

**This is no proof of a gain.** A trip was called off in two of the ten missions; the other eight are the same to the last decision, and the whole difference comes from one mission (306 -> 267 s, with 2.1 points fewer pieces).
The rule asked only whether the change does harm: no contact, every mission completed, at most 5 s longer, at most 0.25 points less floor, at most 1 point fewer pieces. All hold.

Offline tests: seven new ones for the two faults, the code before fails them; `ruff` clean. In the full run (1428 of 1429 passed) `test_the_recorder_says_what_is_missing` failed because the disk of this computer had only 2.3 GB
left. It does not depend on the disk any more, and the warning has a test of its own; that file passes, alone.

**Not covered:** Gazebo, RViz, a real robot. The failures of the leader were tried in one small hall with three robots, not with seven.

## 8. Formation assembly from scattered start: PILOT A (2026-12-18, seed 2, GAZEBO-EXECUTED) - SUPERSEDED

**Superseded** by pilot B (re-run after the stand-still fix, section 9). Kept, not deleted. Ran on the OLD stand-still check (`2c9875e`). None of these rows has been looked at by the owner: they are NOT marked verified.

Command per row (fresh session, Gazebo GUI + RViz2 open on the developer's screen, worktree `assembly_dev`, overlay import verified in each `manifest.json`):
`GUI=1 OVERLAY=~/ackermann_ws/assembly_dev/ws/install/setup.bash langrobot_bringup/scripts/validation/assembly_run.py --run-dir <run> --planned planned_recomputed.json --seed 2 --gui --master-seed pilot-1`
Run folder: `~/ackermann_ws/validation_logs/20261218/formation_assembly/pilot_seed2_a/` (`order.json`, `state.jsonl`, `sessions/*/{manifest,result}.json`).
`ros2 node list` and `ros2 topic hz /clock` (about 21-25 Hz) are stored in every `result.json` under `evidence_*`; screenshots in `sessions/*/screens/` for cross_a2 onward (diamond, double_column: none, see problems).

| Formation | Result | Evidence |
|---|---|---|
| column, two_teams | ASSEMBLED, D-03 SUCCEEDED | `sessions/column_a1*`, `two_teams_a1*` |
| diamond, cross, wedge | ASSEMBLED; direct nav NAV_REFUSED_STATIC; return-to-column + D-03 SUCCEEDED | `sessions/diamond_a1*`, `cross_a2*`, `wedge_a1*` |
| v | ASSEMBLED; nav refused; return-to-column FROZEN (no path for follower_5) | `sessions/v_a1*` |
| circle, double_column | ASSEMBLED; nav refused; return-to-column stuck in FORMATION_VERIFICATION | `sessions/circle_a1*`, `double_column_a1*` |
| row | INFEASIBLE (offline, no session) | `planned_recomputed.json` |
| cross first try | FAILED start-up (sim stalled, re-run once) | `sessions/cross_a1*` |

Not verified: RViz slot markers are visible live and in cross_a2 onward screenshots only as small overlays (window cropped); I looked at one screenshot (cross_a2 assembled). Full run NOT RUN.

## 9. Formation assembly from scattered start: PILOT B (seed 2, code = `70b3066`+, stand-still fix applied)
NOT RUN yet when this was written; the run folder and rows are added after the run. A row is marked verified only after the owner has looked at its screenshots.

## 10. Navigation results of pilots A and G are UNRELIABLE (found 2026-12-18, from the circle session of pilot G)

Every `nav` / `return_to_column.nav` value in pilot A (section 8) and pilot G (circle) is marked **UNRELIABLE**.
Not verified by the owner. Do not quote them.

Evidence (pilot G, `sessions/circle_a1_uf_assemble_warehouse_circle_2_s2/`, `result.json`, `launch.log`):
- The return-to-column transition re-anchors the column 4.0 m ahead of the leader (`anchor [4.005, 0.21, 0.054]`,
  `anchor_ahead_m 4.0`), so the leader itself drives to ~(4, 0). The D-03 goal W1 = (4.0, 0.0) is then the
  formation's own position (`leader_start [3.95, 0.194]`): the goal is reached in under a second
  (`launch.log`: "NAVIGATION GOAL 1 SUCCEEDED ... goal (9.3, 4.4)" = W1 in map, leader already inside tolerance).
- `drive()` (`probe_assembly.py`) takes the status of the newest goal on `/leader/navigate_to_pose/_action/status`
  that differs from the previous one. It does not check that the goal is the one the probe sent. A second goal,
  map (15.5, 5.4) = world (-1.6, -3.0), was accepted 20:19 (wall) and reached; it was not sent by the probe.
  The leader ended at (-1.465, -2.978), which equals that goal. Most likely a RViz "2D Goal Pose" click while the GUI
  was open; NOT proven (no log of the sender). The result `SUCCEEDED, goal_error_m 6.224` is therefore the status of a
  foreign goal, and the wall time 1309 s is the wait for it.
- The probe's wall limit for this wait was `8 * timeout_sim` = 2400 s (too long to act as a limit).
- The static refusal step (direct D-03 -> `NAV_REFUSED_STATIC`) is NOT affected: the leader moved 0.02 m and
  `launch.log` has "navigation goal cancelled: STATIC_HOLD: static formations are never driven".
- Pilot A direct D-03 on column / two_teams: real drives of 4 m from the anchor with ground-truth error 0.18 / 0.24 m,
  but the status is not goal-specific and 4 m is short; treated as UNRELIABLE until re-run with the new nav session.
- Assembly numbers (planned, executed, gaps, passes) are unaffected.

## 11. Formation assembly, one run per formation via the `assemble` CLI (2026-12-19, GAZEBO-EXECUTED, verified by the owner)

Label: **GAZEBO-EXECUTED, checked by the owner on 2026-12-19 from the Gazebo and RViz screenshots: all 8 assembled runs look right** (code at commit 16a6141; later commits
are not verified in Gazebo). Simulated, not
real-world. One run per formation = one noise draw; no ranking is claimed from it (see docs/formation/OFFLINE_SPREAD.md).

- Code: commit `16a6141` (clean tree, recorded in every `request.json` before launch), branch `feature/formation-assembly`,
  overlay `~/ackermann_ws/assembly_dev/ws` (symlink install). Gazebo Fortress, GUI + RViz open, layout 2, noise seed 2,
  7 robots, spacing 0.8 m, hold 10 s, tolerance 0.15 m.
- Command (one per formation, fresh simulation each, one at a time):
  `OUT=~/ackermann_ws/validation_logs/20261219/formation_cli_seed2_l2 SEED=2 LAYOUT=2 scripts/formation_gazebo_runs.sh <formation>`
  (= `scripts/assemble.sh --formation <f> --layout 2 --seed 2 --gui --out <OUT>`).
- Evidence per run: `<OUT>/<stamp>_<formation>_n7_sp0.8_l2/session/{manifest.json,result.json,launch.log,probe.log}`;
  `ros2 node list` and `ros2 topic hz /clock` at start / assembled are in `result.json` (`evidence_*`); screenshots
  `session/screens/{start_scattered,assembled,end}/{gazebo,rviz}.png`, SHA-256 list `results/formation/gazebo_screens_sha256.txt`.
- Table: `docs/formation/GAZEBO_RUNS.md`, `results/formation/gazebo_runs.csv`.

| Formation | End state | Assembled from request [s] (sim) | Collisions | Screenshot note (my reading, to be checked) |
|---|---|---|---|---|
| row | INFEASIBLE (no session): slot 6 clearance 0.21 m < 0.27 m | - | - | - |
| column | ASSEMBLED | 78.1 | 0 | Gazebo end: 5 of 7 in frame (rear 2 below the edge) |
| two_teams | ASSEMBLED | 78.3 | 0 | Gazebo end: 4 of 7 in frame |
| diamond | ASSEMBLED | 93.0 | 0 | 7 of 7 (last one at the edge) |
| cross | ASSEMBLED | 81.3 | 0 | 7 of 7 (last one at the edge) |
| double_column | ASSEMBLED | 76.8 | 0 | 7 of 7 |
| v | ASSEMBLED | 75.8 | 0 | 7 of 7 |
| wedge | ASSEMBLED | 79.5 | 0 | 7 of 7 |
| circle | ASSEMBLED | 82.1 | 0 | 7 of 7 |

RViz images use the default `swarm.rviz` (owner decision, 2246eeb): the Displays panel takes half the window and the
formation is partly cropped. The first attempts of cross, double_column, v, wedge and circle (13:14-13:16) were
NOT STARTED (the simulation lock was held by another session); their folders are kept and the runs were repeated
14:11-15:29 on the same commit.
