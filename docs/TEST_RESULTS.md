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
