# Test Results

**Read this first.** No test below was executed in Gazebo. The only things that have been run are
(1) unit tests and (2) a kinematic simulation of the control law, both in plain Python on a
machine without ROS 2. Gazebo, ros2_control, SLAM Toolbox, Nav2 and the ROS nodes themselves
have **not** been launched. The simulated numbers are not Gazebo results and must not be
presented as such.

## 1. What was actually executed

| Check | Command | Result |
|---|---|---|
| Unit tests of the control core | `python3 -m pytest src/langrobot_formation/test/test_formation_core.py` | 5 passed |
| Byte-compile / static lint of all Python | `python3 -m py_compile …; python3 -m pyflakes …` | clean (after removing unused imports) |
| xacro expansion (with `$(find …)` replaced by local paths), leader and follower | `xacro langrobot_robot.urdf.xacro robot_name:=leader has_lidar:=true …` | rc 0; leader has 9 links incl. `lidar_link`, follower has 8 and no lidar; `topic leader/scan`, namespace and 3 remappings present |
| Config generators on the *real* upstream YAMLs | `config_gen.make_{controllers,slam,nav2}_yaml(…)` | produced `/follower_3/controller_manager`, `/follower_3/ackermann_controller` (frames `follower_3/…`), SLAM bound to `leader/*` and `/leader/scan`, Nav2 with `leader/base_link`, `leader/odom`, `/leader/odom`, `/leader/scan`, BT path |

What these do **not** show: that the generated URDF/parameters are accepted by `gz_ros2_control`,
`controller_manager`, `slam_toolbox` or Nav2.

## 2. Offline algorithm simulation (control law only)

Script: `python3 src/langrobot_formation/test/sim_formation.py` (data: `docs/test_data/offline_formation_sim.json`).

Model: rear-axle kinematic bicycles, same limits as the URDF (δ ≤ 21.4°, steering 1 rad/s,
a_max 0.4 / brake 0.8 m/s²). Leader tracks a waypoint route with pure pursuit (stand-in for Nav2).
Perfect odometry, perfect communication at 20 Hz, no wheel slip, no actuator latency, no
LiDAR, no map. 6 followers, spacing 0.8 m, v_follower_max 0.5 m/s.

| Scenario | Leader speed | Max abs. spacing error | Max cross-track | Min consecutive distance | Collision (<0.34 m)* |
|---|---|---|---|---|---|
| Straight 10 m | 0.3 | 0.028 m | 0.00 m | 0.80 m | no |
| S-bend, R = 1.2 m | 0.3 | 0.052 m | 0.052 m | 0.76 m | no |
| S-bend, R = 0.8 m | 0.4 | 0.065 m | 0.102 m | 0.72 m | no |
| Straight, comms lost at t = 15 s | 0.3 | 0.025 m (before loss) | 0.00 m | 0.80 m | no |

\* Distance is rear-axle to rear-axle between consecutive robots; 0.34 m is the chassis length, a
crude proxy, not a geometric collision check. Spacing error is measured against the leader's
executed trail after a 5 s settling time. "Settled" error at the end of the runs is
−1.4 cm (straight) … −5.5 cm (tight bend), i.e. followers stop slightly closer than the nominal slot.

Communication loss (`comm_timeout` 0.5 s): all six followers reached zero speed 0.72 s after the
loss while the leader kept driving; spacing between followers stayed 0.80 m. Gap to the leader
then grows without bound by design (5.4 m / 2.0 m for follower 1 / 6 after 30 s).

## 3. Required validation checklist — status

| # | Required demonstration | Status |
|---|---|---|
| 1 | Seven robots successfully spawn | **NOT RUN** |
| 2 | All seven robots have independent namespaces | **NOT RUN** (generated configs/URDF are namespaced; not confirmed in a running graph) |
| 3 | Leader's LiDAR publishes sensor data | **NOT RUN** |
| 4 | One SLAM instance generates a map | **NOT RUN** (one instance is launched by construction) |
| 5 | Leader navigates toward a goal | **NOT RUN** |
| 6 | Six followers move behind the leader | **NOT RUN** in Gazebo; control law only: see §2 |
| 7 | Formation maintained on straight paths | Offline model only (§2); **NOT RUN** in Gazebo |
| 8 | Formation maintained on curved paths | Offline model only (§2); **NOT RUN** in Gazebo |
| 9 | Followers stop when leader communication is lost | Offline model only: 0.72 s to full stop (§2); **NOT RUN** in Gazebo |
| 10 | No robot collisions in tested scenarios | **NOT RUN** (offline: no collision proxy hits) |
| – | Formation error / inter-robot distance measured | Offline only; `formation_metrics` is written but **never run** |

## 4. Gazebo results

*(empty — to be filled with measured results from `SIMULATION_GUIDE.md` §3F.)*

| Scenario | Max spacing error | Max cross-track | Min distance | Stop latency | Notes |
|---|---|---|---|---|---|
| straight | | | | | |
| curve | | | | | |
| comms loss | | | | | |

## 5. Milestone status

| Milestone | Code | Verified |
|---|---|---|
| A. Existing single robot reviewed | audit written (`CODEBASE_AUDIT.md`) | static only |
| B. Two robots + basic following | written | control law only |
| C. Seven robots | written (launch loops over `num_followers`) | no |
| D. One LiDAR + one SLAM on the leader | written | no |
| E. Leader navigation + curved-path tracking | written | control law only |
| F. Full validation | procedure + metrics node written | no |
