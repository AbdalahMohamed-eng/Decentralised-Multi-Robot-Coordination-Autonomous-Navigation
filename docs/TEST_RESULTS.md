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

## 4. B1 baseline evidence run, 2026-12-18 (GAZEBO-EXECUTED, GUI + RViz, commit 2c9875e + tooling-only commits)

New evidence tooling, **not** Tier 2 S01 (S01 was factory, headless): session `B1W` on **warehouse**, seed 1 = A-01 column
assembly -> B-01 60 s hold -> D-03 route W1. Folder: `docs/validation/evidence/b1_20261218/` (manifest.json has commit,
versions, package paths, world hash, file hashes). Ubuntu 22.04, ROS 2 Humble (ros-humble-desktop 0.10.0-1jammy.20261123),
Gazebo Fortress (ign gazebo 6.18.0), after the 2026-12-16 apt upgrade. Code: worktree of 2c9875e built as overlay
(`b1_dev/ws`), robot code unchanged. Command (one fresh session each):

    cd b1_dev/ackermann_robot/langrobot_bringup/scripts/validation && B1_DELAY=90 ./b1_run.sh <prefix>
    # = GUI=1 OVERLAY=b1_dev/ws/install/setup.bash ./regress.sh <prefix> 'uf_session:B1W@warehouse#1'

| Run | Start | Trial | Result | Evidence |
|---|---|---|---|---|
| attempt0 | 20:21 | all | **NOT RUN** (sim lock held by another session, exit 3, nothing started) | `attempt0_lock_busy/` |
| run1 (`b1`) | 20:31 | A-01 | **PASS** (probe): READY, sim 117.6 s / wall 539.9 s, min centre distance 0.636 m, 0 collisions | `run1/result.json`, `run1/probe.log` |
| run1 | | B-01 | **PASS** (probe): all 7 robots still, drift 0.000 m, min footprint gap 0.421 m | `run1/result.json` |
| run1 | | D-03 | **PASS** (probe): SUCCEEDED, goal error 0.169 m, max follower cross-track 0.033 m, min footprint gap 0.381 m, followers HOLDING; leader drove 2.2 m | `run1/result.json` |
| run2 (`b1r2`) | 20:52 | A-01 | **FAIL**: stuck in FORMATION_VERIFICATION ("waiting for all robots to stand still") from 21:04; probe gave up at sim 367.3 s / wall 2584 s | `run2/result.json`, `run2/launch.log` |
| run2 | | B-01, D-03 | **BLOCKED** (session start failed), not run | `run2/probe.log` |

Whole run 1: sim 198.5 s in wall 932.2 s (real-time factor ~0.21, with Gazebo GUI, RViz and screen recording running).
Node list (81 nodes incl. /leader/* Nav2, 6 followers, swarm_mission, slam_toolbox, rviz2): `ros_snapshots/node_list_ready.txt`.
`ros2 topic hz` (wall-clock Hz, sampled in the READY/hold phase of run 1 with 9 probes in parallel, so low): leader scan ~1.5,
leader odom ~4.6, follower_1/2 odom ~4.0/4.8, follower_1/2 cmd_vel_stamped ~3.5/3.3, follower_1/2 front ultrasonic ~2.5/2.2;
`/leader/cmd_vel_stamped` published nothing while holding. Files `ros_snapshots/hz_*.txt`. These rates are NOT sim-time rates.

Screenshots (run 2, Gazebo + RViz visible, RViz shows RobotModel/TF/Map/costmaps/Leader LiDAR display list): `screenshots/b1_20261218_assembly_early.png`
(scattered robots), `..._assembly_mid.png` (EXECUTION), `..._column_verification.png` and `..._verification_wait.png` (7 robots
in a column, RViz FORMATION_VERIFICATION). Video: not in git (`.gitignore` excludes `*.mp4`); 22 run-2 segments of 120 s (1280x720, 15 fps, H.264, 12-18 MB each) are in
`~/ackermann_ws/validation_logs/20261218/b1_baseline/video/` with SHA-256 in manifest.json. Segments 001-012 show Gazebo + RViz
(best: `b1r2_full_003.mp4`, assembly execution); later ones also show the Claude app window and are private.

**Limits of this evidence (read before quoting):**
* RViz confirmation: the screenshots and clip show RViz and Gazebo running; the owner has **not** yet checked the B1 route in
  RViz. Run 1's PASS rests on the probe's ground-truth metrics. There is **no screenshot or video of the hold or of the route**:
  run 1's recording was unusable (another window was in front) and run 2 never reached READY. Hold and route are therefore
  probe-only (GAZEBO-EXECUTED, no visual proof).
* 2c9875e still has the OLD stand-still check (replaced 2026-12-16 10:52, only in the live tree). Run 1 passed it (sim 36 s); run 2 never
  did. The random wait is the cause of the run 2 failure. Assembly times are not comparable with runs after the fix.
* One passing run does not show reliability: 1 PASS + 1 FAIL of 2 attempts at the same configuration. The start-up race B-27 did not occur.
* D-03 goal is (4, 0, 0) in the world frame (about (-6.7, -8.3) in the map frame); the leader drove 2.2 m, not 4 m. D-01/D-02 (factory)
  were not run; Tier 2 numbers remain as recorded on 2026-12-04.
* `topic hz` values were sampled with parallel probes and a loaded machine. Simulation, not real-robot, evidence.

## Not tested / limitations

* Moving obstacles, or obstacles appearing after the leader passed: followers have no sensors and would
  not see them.
* `double_column` layout: implemented and configurable, but **not tested in Gazebo**.
* The `odom` localization mode is not collision-free over long runs (finding f3).
* Goals that force the leader to loop back over its own 4.8 m column can be infeasible. Nav2 aborts and
  the robots stop.
* Real hardware: not tested.
