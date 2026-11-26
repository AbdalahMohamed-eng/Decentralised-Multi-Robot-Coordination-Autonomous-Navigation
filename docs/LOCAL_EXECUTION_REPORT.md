# LangRobot — local execution report

Date: 2026-11-25 · Workspace: `~/ackermann_ws` · Repository: `src/ackermann_robot`
(remote `sseifsalama/ackermann_robot`) · Branch: **`feature/langrobot-formation` (local only; nothing
committed, pushed or merged)**

## 0. Starting point (important)

The brief assumed a seven-robot implementation (`langrobot_msgs`, `langrobot_formation`,
`langrobot_bringup`, `LeaderState.msg`, `formation_sim.launch.py`, docs) already on GitHub. It was
**not there**. `origin/main` (d900d7f, last push 2026-05-06) contains only the original single-robot
project, the remote has no other branch, its only fork has no newer commits, and none of those files
existed on disk. After confirming with the owner, the formation was implemented on a new local branch
on top of the existing, working single-robot simulation. The existing robot model, controllers, SLAM
and Nav2 configuration were reused.

## 1. Environment

| Item | Value |
|---|---|
| OS | Ubuntu 22.04.5 LTS, kernel 6.8.0-138, GNOME on Wayland (Qt apps on XWayland) |
| Hardware | 8 threads, 15 GiB RAM, Intel Iris Xe (+ NVIDIA MX350 without driver tools) |
| ROS 2 | Humble (apt), Python 3.10.12 |
| Simulator used | **Gazebo Sim Fortress** (`ign gazebo` 6.18.0, libignition-gazebo6) via `ros_gz` 0.244.26 |
| Also installed, unused | Gazebo Classic 11.10.2 + `gazebo_ros_pkgs` 3.9.0 |
| ros2_control | `controller_manager` 2.54.3, `ros2_controllers` 2.54.1 (ackermann_steering_controller), `gz_ros2_control` 0.7.21 (apt) |
| SLAM / localization | `slam_toolbox` 2.6.10, `robot_localization` 3.5.4 (apt) |
| Nav2 | **built from source** in the workspace (`src/navigation2`, branch humble @ 3c3db59d). The apt nav2 packages present (`nav2_common`, `nav2_map_server`, `nav2_msgs`, `nav2_util` 1.1.20) are overlaid by it |
| Other | `robot_state_publisher` 3.0.3, `xacro` 2.1.1, `rviz2` 11.2.29 (apt); `sllidar_ros2` (source) |
| Pre-existing COLCON_IGNORE | `src/ackermann_robot/ackermann_agent/COLCON_IGNORE` (untracked; left as found) |

## 2. Files

Modified (existing):

| File | Change |
|---|---|
| `ackermann_description/urdf/robot.xacro` | opt-in args `namespace`, `frame_prefix`, `enable_lidar`, `enable_camera`, `lidar_topic`, `controllers_file`, `ground_truth_pose` (Gazebo OdometryPublisher for evaluation) |
| `ackermann_description/urdf/sensors.xacro` | camera / LiDAR Gazebo sensors made conditional; LiDAR topic and frame id parametrised |
| `ackermann_description/urdf/control.xacro` | namespaced `gz_ros2_control` block used when `namespace` is set; the original block is unchanged and used otherwise |

With default args the generated URDF is identical to the original for both `hardware:=false` and
`hardware:=true` (diffed; only XML comments differ). The original single-robot launch is unaffected.

New:

```
langrobot_msgs/      msg/LeaderState.msg, msg/LeaderTrajectory.msg, msg/FollowerState.msg
langrobot_formation/ leader_state_publisher.py  follower_controller.py  trajectory.py
                     teammate_scan_filter.py    sim_positioning.py      metrics_logger.py
                     formation_visualizer.py    goal_sender.py          test/test_trajectory.py
langrobot_bringup/   launch/formation_sim.launch.py  launch/leader_nav.launch.py
                     config/formation.yaml  config/leader_nav2_params.yaml  config/leader_nav2_bt.xml
                     config/test_scenarios.yaml  rviz/formation.rviz  scripts/run_scenarios.sh
docs/                LEADER_FOLLOWER_ARCHITECTURE.md  SIMULATION_GUIDE.md  TEST_RESULTS.md
                     LOCAL_EXECUTION_REPORT.md
```

Not modified: `ackermann_bringup/config/{controllers.yaml, nav2_amcl.yaml, nav2_bt.xml, slam.yaml}`.
The leader's Nav2 file is generated from `nav2_amcl.yaml`, and its header lists every difference.

## 3. Dependencies installed

**None.** Everything needed was already installed (apt) or built in the workspace.

## 4. Build

`colcon build --symlink-install` (whole workspace): **49 packages finished**, no errors. colcon prints its
override warning because the repository's `ackermann_msgs` overlays the apt `ros-humble-ackermann-msgs`.
This is pre-existing and harmless.

## 5. Base single-robot simulation (verified first)

`ros2 launch ackermann_simulation sim.launch.py`:
* robot spawned; `joint_state_broadcaster` and `ackermann_controller` active;
* `/scan` valid (336/360 finite returns, ~7.4 Hz wall);
* `/odom` valid; TF `odom → lidar_link` valid;
* a `/cmd_vel` arc command drove the robot to (1.38, 1.43) with heading ≈ 98°.

## 6. Launch commands

```bash
cd ~/ackermann_ws && source /opt/ros/humble/setup.bash && colcon build --symlink-install && source install/setup.bash
ros2 launch langrobot_bringup formation_sim.launch.py              # Gazebo + RViz + everything (~45 s to ready)
# then in RViz: "2D Goal Pose" → the leader navigates, the 6 followers follow
```

Headless: `... formation_sim.launch.py gui:=false rviz:=false`. Scripted tests: see SIMULATION_GUIDE.md.

## 7. Gazebo results

Seven robots (`leader`, `follower_1` … `follower_6`) visible in the warehouse world in their initial
column. They were seen moving, turning, stopping, and passing a spawned obstacle box. The GUI was
captured during the runs. Each robot has its own controller manager in `/<ns>`, and spawning is serial.
RTF is ≈ 0.5 with the GUI and RViz on this laptop, ≈ 1.0 headless.

## 8. RViz2 results

Fixed frame `map`. The SLAM map renders (window captured), Global Status OK. Live publishers with RViz
subscriptions were confirmed for: `/map`, `/leader/scan`, TF, all 7 robot models, `/leader/plan`, both
leader costmaps, the leader's driven path, the goal topics and the formation markers (reference slots and
actual positions). Goals from the **2D Goal Pose** tool (`/leader/goal_pose`) reach `bt_navigator`
(verified: "Goal succeeded"). Mesa prints a cosmetic GLSL warning; the map still renders.

## 9. ROS topic verification

See TEST_RESULTS.md, "Communication verification". Leader state 20 Hz, trajectory 10 Hz, follower states
6 × 20 Hz. 0 sequence gaps in 200 messages, 30–50 ms age on receipt. Every follower showed live tracking
status (not just a subscription).

## 10. Leader navigation

SLAM Toolbox (one instance, `/map`) uses the leader's LiDAR (filtered of teammates). Nav2 runs in
`/leader` with the existing SmacPlannerHybrid and MPPI tuning, made forward-only for the column. In the
final run, 11 of 11 navigation goals SUCCEEDED, plus one intentional cancel; the leader travelled 50.7 m.
The leader detoured around a spawned obstacle.

## 11. Follower formation

Path-history tracking on the leader's **driven** trajectory, with arc-length spacing of 0.8 m and pure
pursuit under the Ackermann steering limit. Speed is reduced in curves and when gaps or cross-track error
grow, and followers stop on stale leader data. Final run: cross-track error mean 0.017 m, max 0.114 m;
along-track mean 0.076 m (max 0.61 m outside the deliberate comm-loss catch-up); closest pair 0.593 m;
0 collisions.

## 12. Test scenario results

All of A, B, C, D, E, F, G and H passed in one continuous Gazebo session. Details, the development
failures and their fixes, and the offline tests (10/10, offline only) are in **TEST_RESULTS.md**.

## 13. Remaining issues and limitations

1. **Followers are blind.** They are only as safe as the leader's path at the moment it passed. Nothing
   detects an obstacle that enters the path later. Their safety stops use teammate poses, not sensors.
2. **Follower localization uses simulated positioning by default** (noisy Gazebo pose, a stand-in for
   UWB, RTK or motion capture). With pure wheel odometry (`follower_localization:=odom`) drift reached
   0.25 m in about 30 m and two followers touched. A real deployment needs a real absolute positioning
   source, or relative sensing between robots.
3. Forward-only Ackermann robots in a 4.8 m column cannot do tight loops. Goals that require the leader
   to cross its own column can be infeasible (Nav2 aborts, the robots stop). An earlier version of TEST D
   failed this way before its goal was moved.
4. Pre-existing: the controller's odometry reference point (rear axle) does not match `base_footprint`
   (0.13 m). This is corrected or absorbed in the formation, but **not fixed in the original
   single-robot configuration**.
5. The `double_column` layout is implemented but not tested in Gazebo.
6. RTF ≈ 0.5 with the GUI and RViz on this laptop.

## 14. Reproduce

```bash
cd ~/ackermann_ws
git -C src/ackermann_robot checkout feature/langrobot-formation
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch langrobot_bringup formation_sim.launch.py
# second terminal, after "LangRobot: all robots up" + ~10 s:
source ~/ackermann_ws/install/setup.bash
for s in straight left_turn left_turn_west right_turn multi; do ros2 run langrobot_formation goal_sender --scenario $s; sleep 15; done
ros2 run langrobot_formation goal_sender --goal 4.0 -1.5 0.0 --cancel-after 6; sleep 12
ros2 run langrobot_formation goal_sender --goal 4.0 -1.5 0.0
ros2 run langrobot_formation goal_sender --goal 5.0 3.0 1.5708 &  sleep 8; ros2 run langrobot_bringup run_scenarios.sh comm_loss 5; wait
ros2 run langrobot_bringup run_scenarios.sh spawn_obstacle 1.5 3.5
ros2 run langrobot_formation goal_sender --goal -2.5 3.5 3.1416
cat $(ls -d ~/.ros/langrobot_metrics/* | tail -1)/summary.json
```
