# LangRobot leader–follower architecture

One leader and six followers of the existing `ackermann_robot` model drive as a column in Gazebo Sim.
The leader navigates autonomously (LiDAR + SLAM Toolbox + Nav2). The followers have no sensors and track
the path the leader actually drove.

```
                    Gazebo Sim (Fortress, gz-sim 6) — world: ackermann_simulation/worlds/warehouse.sdf
   ┌──────────────────────────────┬─────────────────────────────────────────────────────────────┐
   │ model "leader"  (LiDAR)      │ models "follower_1" … "follower_6"  (no LiDAR, no camera)   │
   │ gz_ros2_control /leader      │ gz_ros2_control /follower_k                                 │
   └──────┬───────────────────────┴───────────────┬─────────────────────────────────────────────┘
          │ /leader/scan (bridge)                 │ /<ns>/odom, TF <ns>/odom→<ns>/base_footprint
          ▼                                       │ (ackermann_steering_controller, 30 Hz)
  teammate_scan_filter ──► /leader/scan_filtered ─► slam_toolbox ──► /map, TF map→leader/odom
          │  └► /leader/teammates_cloud (follower footprints) ─┐
          ▼                                                     ▼
  Nav2 (/leader): bt_navigator · planner_server (SmacPlannerHybrid, DUBIN) · controller_server (MPPI,
  Ackermann) · velocity_smoother → /leader/cmd_vel → twist_stamper → /leader/cmd_vel_stamped
          │
  leader_state_publisher ──► /langrobot/leader_state       (LeaderState, 20 Hz)
                         ──► /langrobot/leader_trajectory  (LeaderTrajectory, 10 Hz, driven path)
                         ──► /langrobot/leader_trajectory_path (nav_msgs/Path, RViz)
          │
          ▼  (every follower)
  follower_controller (×6) ──► /<ns>/cmd_vel_stamped (TwistStamped → ackermann_controller)
                           ──► /langrobot/follower_states (FollowerState, 20 Hz, shared topic)
          ▲
  sim_positioning ──► /langrobot/<ns>/map_to_odom + TF map→<ns>/odom   (followers only)
  metrics_logger, formation_visualizer (RViz markers)
```

## Packages

| Package | Type | Content |
|---|---|---|
| `langrobot_msgs` | ament_cmake | `LeaderState.msg`, `LeaderTrajectory.msg`, `FollowerState.msg` |
| `langrobot_formation` | ament_python | `leader_state_publisher`, `follower_controller`, `teammate_scan_filter`, `sim_positioning`, `formation_visualizer`, `metrics_logger`, `goal_sender`; `trajectory.py` (ROS-free control law + offline tests) |
| `langrobot_bringup` | ament_cmake | `formation_sim.launch.py`, `leader_nav.launch.py`, `config/formation.yaml`, `config/leader_nav2_params.yaml`, `config/leader_nav2_bt.xml`, `config/test_scenarios.yaml`, `rviz/formation.rviz`, `scripts/run_scenarios.sh` |
| `ackermann_description` (existing) | — | `robot.xacro` gained opt-in multi-robot args. With default args the URDF output is unchanged (verified by diff). |

## Namespaces, frames, controllers

* Robot `<ns>` ∈ {`leader`, `follower_1` … `follower_6`}: Gazebo model `<ns>`, ROS namespace `/<ns>`,
  TF frame prefix `<ns>/` (`robot_state_publisher` `frame_prefix`). There is one shared `/tf` tree.
* Each robot has its own `gz_ros2_control` controller manager `/<ns>/controller_manager` with
  `joint_state_broadcaster` and `ackermann_controller`. The per-robot parameter files are generated at
  launch from `ackermann_bringup/config/controllers.yaml`, using fully qualified node keys and prefixed
  frame ids (`<ns>/odom`, `<ns>/base_footprint`). `reference_timeout` is 0.5 s, so a robot whose command
  source dies stops.
* Robots are spawned **strictly one after another**. Robot *i+1* is created only after robot *i*'s
  controllers are active. Loading `ackermann_controller` in two controller managers of the same Gazebo
  process at the same time fails ("parameter '' has invalid type"). This was observed on the first launch.
* `map` is SLAM Toolbox's frame. It equals the leader's start pose (the world origin with the default spawn).

## Communication

| Topic | Type | Rate (sim time) | Publisher → subscribers |
|---|---|---|---|
| `/langrobot/leader_state` | `LeaderState` | 20 Hz | leader_state_publisher → 6 follower_controllers, metrics, visualizer, goal_sender |
| `/langrobot/leader_trajectory` | `LeaderTrajectory` | 10 Hz | leader_state_publisher → 6 follower_controllers |
| `/langrobot/follower_states` | `FollowerState` | 20 Hz × 6 | each follower → other followers (gap check), scan filter, metrics, visualizer |
| `/langrobot/<ns>/map_to_odom` | `TransformStamped` | 20 Hz | sim_positioning → follower_controller |
| `/<ns>/cmd_vel_stamped` | `TwistStamped` | 20 Hz | follower_controller → ackermann_controller |

`LeaderState` carries the pose, speed, curvature and `distance_travelled`, the leader's monotonic arc
length. `LeaderTrajectory` carries the driven path, oldest point first, with the **absolute** arc length
of each point. The leader trims old points, and absolute arc lengths keep every follower's along-path
coordinate continuous across trims.

**Stale-data detection.** Each follower stops (status `COMM_LOST`, v = 0) in any of these cases:
* the last `LeaderState` arrived more than `stale_timeout` (0.5 s) ago,
* the stamp of the last state is older than 0.5 s,
* the trajectory is older than 1.0 s.

Sequence gaps are counted. The follower resumes automatically when data returns.

## Follower control law (`trajectory.follower_control`)

1. **Projection.** The follower is projected onto the leader's driven trajectory. The search window is
   [s_prev − 0.5, s_prev + 1.5] m, which keeps it on the correct branch if the path crosses itself.
2. **Slot.** The slot sits at arc length `s_leader − path_offset` (path_offset = k × 0.8 m), optionally
   shifted `lateral_offset` to the left. Spacing is measured **along the driven path**. A fixed body-frame
   offset from the leader would cut every corner.
3. **Steering.** Pure pursuit to a lookahead point on the trajectory ahead of the projection
   (0.35–0.8 m, speed dependent). Curvature is clamped to tan(21.4°)/0.235 m (minimum radius ≈ 0.60 m).
4. **Speed.** `v = v_leader + 0.9·e_along`, forward only. It is then limited by:
   * the curvature of the next 1 m: `v_max/(1 + 0.25·κ)`,
   * cross-track error: half speed above 0.25 m, **stop** above 0.5 m,
   * gap to the nearest teammate in a 0.9 m corridor ahead: scaled down below 0.65 m, **stop** below 0.5 m,
   * acceleration 0.6 m/s² and deceleration 1.5 m/s².
5. **Hold.** When the leader is stopped and the follower is within 8 cm of its slot, it holds.

Offline unit tests: `langrobot_formation/test/test_trajectory.py` (10 tests). These are offline Python
tests with an ideal bicycle model. They are not Gazebo results.

## Localization of the followers

The followers have no exteroceptive sensors. Two modes are available (launch argument `follower_localization`):

* `external` (default): `sim_positioning` takes each follower's Gazebo pose, adds Gaussian noise
  (σ = 2 cm, 0.01 rad, 10 Hz) and publishes a low-pass-filtered `map → <ns>/odom` correction, as AMCL
  would. It stands in for a UWB, RTK or motion-capture positioning system. Wheel odometry still provides
  the high-rate motion.
* `odom`: a static `map → <ns>/odom` at the spawn pose. Pure dead reckoning.

**Why `external` is the default.** In the Gazebo run with `odom`, wheel-odometry drift (slip in turns)
grew to 0.04–0.25 m over about 30 m. follower_5's estimate put it 0.79 m behind follower_6 while the two
were really 0.35 m apart. They touched (TEST E, odometry mode, see TEST_RESULTS.md).

**Pre-existing frame mismatch.** `ackermann_steering_controller` integrates the motion of the **rear axle**
(`base_link`) but publishes it as `odom → base_footprint`. `base_footprint` is 0.13 m ahead of the rear
axle. The odometry pose therefore drifts from the true footprint by R(ψ)·o − R(ψ₀)·o, which is 0.17–0.19 m
after a 90° turn (measured). In `odom` mode the follower corrects this analytically (`odom_reference_offset`).
In `external` mode the map→odom correction absorbs it. The original single-robot setup has the same
mismatch, and it is not changed here.

## Leader navigation (Nav2 in `/leader`)

`config/leader_nav2_params.yaml` is generated from the existing `ackermann_bringup/config/nav2_amcl.yaml`.
It keeps the same SmacPlannerHybrid and MPPI tuning, and the original file is untouched. The changes:

| Change | Reason |
|---|---|
| Forward only: MPPI `vx_min 0`, Smac `DUBIN` (was `REEDS_SHEPP`), smoother min vx 0, no BackUp behaviour (BT uses `Wait`) | follower_1 is 0.8 m behind the leader; reversing would hit it |
| `vx_max 0.35` (was 0.4) | wheel limit is about 0.5 m/s; followers need speed headroom to close gaps |
| `robot_radius 0.20` about `base_footprint` | `base_footprint` is the chassis centre. The original 0.16 m about `base_link` (rear axle) left the front 0.14 m uncovered |
| Obstacle layers also read `/leader/teammates_cloud` (follower footprints) | the LiDAR plane (~0.21 m) passes **above** the followers' 0.155 m chassis and only sees a 7 cm cylinder each. In Gazebo the leader drove into follower_6 before this change |
| Global costmap scan raytrace 6 m (was 4) | clears the cells left behind by tail followers up to 4.8 m back |
| Smac `max_planning_time 5 s` | an infeasible request otherwise searched for 25–30 s while the leader executed a stale path |
| frames `leader/…`, topics `/leader/scan`, `/leader/odom`, `/map` | namespacing, one shared map |

`leader_nav.launch.py` declares the Nav2 nodes itself instead of including `navigation_launch.py`. The
Humble launch file remaps `/tf → tf`, which under the `leader` namespace would split TF into `/leader/tf`.

## SLAM and the teammate filter

SLAM Toolbox uses the existing `ackermann_bringup/config/slam.yaml` with frame and topic overrides. Its
input is `/leader/scan_filtered`: beams ending within 0.35 m of a follower are set to +inf, so the six
followers are not written into the map. The filter holds scans back until all followers have reported a
pose. It falls back to `leader/odom` until the `map` frame exists. SLAM, the filter and Nav2 start only
after all robots are up. Started earlier, they wrote follower_1 into the first map update (observed).

## Safety limitations (read before trusting the column)

* **Followers do not perceive obstacles.** They are safe only while they stay on the leader's driven path,
  which the leader verified free with its LiDAR at the time it passed. A new or moving obstacle that
  enters the path after the leader has passed is not detected by any follower.
* Follower safety stops rely on teammate poses (shared topic) and on cross-track error. These are not sensors.
* With `follower_localization:=odom`, localization drifts; see above. `external` assumes an absolute
  positioning system that a real deployment would have to provide.
* Forward-only Ackermann robots in a 4.8 m column cannot do tight loops. The leader treats its own column
  as an obstacle, so a goal that requires looping back over the column can be infeasible. Nav2 then
  aborts. The robots stop; they do not collide.
