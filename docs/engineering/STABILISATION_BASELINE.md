# LangRobot — stabilisation baseline

Recorded 2026-12-03 14:50, before any stabilisation edit. Recoverable baseline:
`~/ackermann_ws/validation_logs/20261203/source_snapshot_pre_stabilisation.tar.gz` and
`git_status_pre_stabilisation.txt`. Everything below was read from the code or measured; nothing is
taken from earlier reports without re-checking.

## 1. Workspace and environment

| Item | Value |
|---|---|
| Repository | `src/ackermann_robot`, branch `feature/langrobot-formation`, HEAD `e5237b6` |
| Uncommitted | 19 modified, 1 staged deletion (`robot_colors.py`), 36 untracked; 1418+/165− lines vs HEAD |
| Other repos | `src/navigation2` humble `3c3db59d` (clean, built from source), `src/sllidar_ros2` main `3430009` (clean) |
| Side copies (not built) | `~/ackermann_ws/formation_dev`, `~/ackermann_ws/integration` — each has a `COLCON_IGNORE` added today |
| ROS / simulator | ROS 2 Humble, Gazebo Sim (Fortress) 6.18.0, ros_gz, gz_ros2_control |
| DDS | tests and demo use `rmw_fastrtps_cpp`; the owner's login shell defaults to Cyclone DDS, which fails with ~90 participants on loopback without multicast (seen 12:05) — `langrobot_demo_env.sh` pins Fast DDS |
| Machine | 8 threads, 15 GiB, Intel Iris Xe |

## 2. Packages

| Package | Lines | Responsibility | Internal dependencies |
|---|---|---|---|
| `ackermann_description` | xacro | robot model; namespaced variant; ultrasonic sensors | — |
| `ackermann_bringup` | 1038 | single-robot launch, controllers, Nav2/SLAM configs, `twist_stamper` | description, hardware |
| `ackermann_hardware` | 1144 C++ | ros2_control plugin for ONE physical robot (serial MCU, I2C servo) | — |
| `ackermann_simulation` | 136 | single-robot Gazebo world + launch | bringup, description |
| `ackermann_msgs` | srv | `DetectObject` (agent) | — |
| `ackermann_agent` | 1594 | LLM agent, **disabled** by `COLCON_IGNORE` | msgs |
| `langrobot_msgs` | msg/srv | LeaderState, LeaderTrajectory, FollowerState, SafetyStatus, FormationStatus, FormationAssignment, SetFormation | — |
| `langrobot_formation` | 9775 | all LangRobot nodes and pure-Python logic | langrobot_msgs |
| `langrobot_bringup` | 3486 | launch, configs, worlds, RViz, validation and security scripts | all of the above |

No circular package dependencies. `langrobot_formation`'s `package.xml` declares every module it imports.

## 3. Nodes and communication (76 nodes in a 7-robot run, measured)

Per robot (×7): `robot_state_publisher`, `controller_manager` + `ackermann_controller` + `joint_state_broadcaster`,
`ultrasonic_safety` (supervisor). Per follower (×6): `follower_controller`. Leader: SLAM Toolbox, Nav2 (8 nodes),
`twist_stamper`, `leader_state_publisher`, `teammate_scan_filter`. Fleet: `fleet_monitor`, `formation_manager`,
`formation_visualizer`, `metrics_logger`, `swarm_mission` (swarm mode). Simulation only: `ultrasonic_sim_adapter`,
`sim_positioning`, `langrobot_bridge` (ros_gz).

Measured rates (simulation time, headless): leader state 20 Hz; follower states 6×~19 Hz; supervisor status
7×20 Hz; final commands 20 Hz; ultrasonic 56 topics ×15.2 Hz; leader scan 10 Hz; filtered scan 10 Hz;
joint states 25 Hz. All custom topics use reliable / volatile QoS except latched state topics
(mission phase, formation activation/assignment/status, fleet events: reliable / transient-local) and sensors
(best effort subscriptions).

Command path (verified in the graph): every `/<ns>/cmd_vel_stamped` has exactly one publisher, the robot's
`ultrasonic_safety`; Nav2 (via `twist_stamper`), follower controllers and the mission publish on
`/<ns>/cmd_vel_nominal`. The formation manager publishes offsets and at most a Nav2 goal, never velocities.

## 4. TF (measured, 161 frames)

One root `map`; no frame with more than one parent. `map → leader/odom` from SLAM Toolbox;
`map → follower_k/odom` from `sim_positioning` (simulated absolute fix); `<ns>/odom → <ns>/base_footprint`
from each Ackermann controller; static robot links from each `robot_state_publisher` (all prefixed `<ns>/`).
Followers carry unused `lidar_link` / `camera_link` frames from the shared URDF (cosmetic).

## 5. Main execution flows

1. **Formation demo** (`formation_sim.launch.py`): robots spawn on their slots; leader Nav2 goals; followers
   track the driven path; supervisors gate every command; fleet monitor holds the swarm on faults.
2. **Swarm mission** (`swarm_sim.launch.py`, operator flow): random spawn → AWAITING_FORMATION → `mission_cli
   assemble N` (validate, plan, preview, nothing moves) → `confirm` → coordinated assembly → verification
   (+ creep correction) → READY (2D Goal Pose) → `exploration_cli start|pause|resume|stop`.
3. **Safety**: obstacle stop / sensor failure per robot; software E-stop and heartbeat via the fleet monitor;
   reset + coded resume; leadership lease.

## 6. Safety architecture

Local: supervisor per robot (3 front + 5 rear ultrasonic, stopping-distance model, latched stops, reverse refused
without healthy rear sensing, leader LiDAR freshness), controller reference timeout 0.5 s (simulation config).
Fleet: heartbeat, latched E-stop, reset with blockers, coded resume, fault states, formation-integrity policy,
leadership lease. **Not safety-rated.** Direct publishing on `cmd_vel_stamped` bypasses everything in the
simulation (SROS 2 policy exists and was tested outside Gazebo only).

## 7. Known bugs at baseline (details and IDs in BUG_AUDIT.md)

* Formation manager overrides any non-0.8 m / non-column launch layout (code inspection) — B-12.
* Static-contact metric reports SLAM artefacts as contacts (run D1, follower_1 parked 3.96 m from any obstacle) — B-13.
* Correction planner can almost never re-plan one robot between neighbours 0.8 m away (offline) — mitigated by
  the creep correction (B-11), Gazebo-verified in the owner's 13:06 run.
* Hardware plugin: no stop on deactivate, no packet watchdog (code inspection, not hardware-tested) — B-14.
* Lint: 244 flake8 findings (mostly whitespace; 30 unused imports, 5 unused variables, 1 redefinition).

## 8. Test coverage at baseline

177 offline tests in `langrobot_formation/test` (175 passed at 14:4x; the B-12 regression test added later).
Gazebo scenario harness `langrobot_bringup/scripts/validation` (`regress.sh`, ~60 scenarios). Not covered:
hardware plugin (no device), Nav2 internals, RViz content (manual), physical anything.

## 9. Build and runtime status

Full workspace build: 49 packages OK (this morning, 18 min). Changed packages rebuild in ~20 s.
Runtime: seven-robot swarm demo reached READY in both worlds today (rooms 12:29, warehouse 13:20).

## 10. Performance baseline (measured during a headless swarm assembly, 30 s window)

| Item | Value |
|---|---|
| Real-time factor | 0.21 (formation, headless, probe attached); 0.33 before the rear sensors |
| Machine CPU | ~400 % of one core of 800 %; 41 % idle → not CPU-starved overall |
| Gazebo server | ~76 % of one core (single-threaded rendering of 29 GPU ray sensors) |
| Largest ROS processes | `ultrasonic_sim_adapter` 44 %, `fleet_monitor` 17 %, `leader_state_publisher` 17 %, `teammate_scan_filter` 17 %, `swarm_mission` 16 % |
| Each supervisor / follower controller | ~9 % / ~7.5 % |
| Memory | Gazebo ~680 MB, each Python node ~75 MB, total ROS ~6 GB RSS |

## 11. Uncommitted work and risks

All of today's work, plus the owner's earlier uncommitted formation work, exists only in the working tree and
the snapshots. Risk: loss on disk failure; large review diff. Running two simulations at once (as happened at
13:06) invalidates both: the scenario lock only covers the validation harness, not `demo.sh`.

## 12. Correction priorities

1. P1 B-12 formation manager initial slots. 2. P2 simulation real-time factor (Gazebo-bound; measure the
sensor share first). 3. P2/P3 metric false positive B-13. 4. P0-for-hardware B-14 (fix in code, mark NOT TESTED).
5. P3 lint cleanup of product code. 6. Regression in Gazebo of the merged formation/mission code in
non-swarm mode (not run since the merge at 12:04).
