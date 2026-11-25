# Leader–Follower Architecture (first prototype)

> **Status: implemented but NOT run in Gazebo.** The follower control law is tested in a
> ROS-free kinematic simulation (`TEST_RESULTS.md`). Everything involving ROS 2, Gazebo,
> ros2_control, SLAM Toolbox and Nav2 was written without access to a machine that has them
> and is **unverified**.

## Scope

One leader (LiDAR, one SLAM Toolbox instance, Nav2) and N followers (default 6, no sensors)
driving as a column. Followers do not detect obstacles; they only follow the path the leader
has already driven. This is **not** swarm collision avoidance (see Limitations).

## Provenance and what is reused

The robot is the existing `sseifsalama/ackermann_robot` (kept as an unmodified git submodule
under `src/`). Nothing in it was edited. New code lives only in three new packages:

| Package | Contents |
|---|---|
| `langrobot_msgs` | `LeaderState.msg` |
| `langrobot_formation` | ROS-free core, leader state publisher, follower controller, metrics, goal sender, config generators |
| `langrobot_bringup` | xacro wrapper, `formation_sim.launch.py` |

Reused unchanged: `ackermann_description/urdf/base.xacro` (geometry, joints, limits),
`ackermann_steering_controller` configuration (`controllers.yaml`), the LiDAR link/joint/sensor
parameters (copied into `lidar.xacro` with only topic/frame names changed), `slam.yaml`,
`nav2_amcl.yaml` + `nav2_bt.xml` (Nav2 tuning: SmacPlannerHybrid + MPPI Ackermann), the
`twist_stamper.py` node, the world `warehouse.sdf`. Config files are **loaded and rewritten at
launch time** (`config_gen.py`) instead of copied. The hardware package is untouched.

Not reused on purpose: the camera and the IMU (no IMU sensor exists in the upstream simulation
URDF, and the task asks for no sensors on followers), the LLM agent, AMCL (SLAM is used instead).

## Block diagram

```
                         /clock, /leader/scan  (ros_gz_bridge)
 Gazebo (warehouse.sdf) ───────────────────────────────┐
   7 models: leader, follower_1..6  (gz_ros2_control, one per model, namespaced)
        │ /<r>/odom  /<r>/joint_states  /tf (frames prefixed "<r>/")   ▲ /<r>/cmd_vel_stamped
        ▼                                                                │
 ┌──────────────────────── LEADER ────────────────────────┐   ┌──── FOLLOWER i (i = 1..6) ────┐
 │ slam_toolbox (only one)  ── /map, map→leader/odom      │   │ follower_controller            │
 │ Nav2 (planner/MPPI/BT)  ── /leader/cmd_vel             │   │  • pose = own odom ⊕ spawn pose│
 │ twist_stamper ── /leader/cmd_vel_stamped               │   │  • project onto leader trail   │
 │ leader_state_publisher ── /formation/leader_state ─────┼──▶│  • pure pursuit → steering     │
 │   trail (executed path) + plan + pose + speed          │   │  • slot spacing → speed        │
 └────────────────────────────────────────────────────────┘   │  • safety gap / stale → stop   │
                                                              │ /<ri>/formation/state ──▶ next │
                                                              └────────────────────────────────┘
```

## Frames

* Every robot's frames are prefixed with its name: `leader/odom`, `leader/base_footprint`,
  `leader/base_link`, `leader/lidar_link`, `follower_3/odom`, … (robot_state_publisher
  `frame_prefix`, controller `base_frame_id`/`odom_frame_id`, lidar `gz_frame_id`).
* `map` is shared and produced by the single SLAM instance: `map → leader/odom` (slam_toolbox),
  `leader/odom → leader/base_footprint` (leader's ackermann controller), then the URDF tree.
* Followers' odom frames are separate and each starts at the robot's spawn pose. The
  **formation frame is `leader/odom`**. A follower maps its own odometry into it with the known
  spawn offset `(-i·spacing, 0, 0)`. This is dead reckoning: it works in simulation because the
  spawn poses are known, and it **will drift** (see Limitations). A real system needs a common
  localisation.

## Leader responsibilities

1. LiDAR scan → SLAM Toolbox → `/map`.
2. Nav2 goal → collision-free plan and velocity commands (`/leader/cmd_vel`, Twist) →
   `twist_stamper` → `/leader/cmd_vel_stamped` → `ackermann_controller`.
3. `leader_state_publisher` (the leader's communication node) builds the executed-path trail
   (5 cm breadcrumbs, with a straight "virtual tail" so followers have a path from t = 0),
   transforms Nav2's `/plan` into the formation frame, and publishes `LeaderState` at
   `publish_rate` (20 Hz default).

## Follower responsibilities

`follower_controller` (one per follower, in its namespace), every `1/control_rate` s:

1. Own pose in the formation frame; leader trail from the latest `LeaderState`.
2. `s_self` = arc length from its projection on the trail to the leader. Desired
   `s = slot · spacing`; spacing error `e_s = s_self − slot·spacing` (positive = lagging).
3. Pure-pursuit steering toward the point `L_d` ahead on the trail.
4. Speed `v = clip(v_leader + k_gap·e_s, 0, v_max)`, limited by lateral acceleration,
   by the straight-line gap to the robot ahead, and by acceleration/brake limits.
5. If leader data is older than `comm_timeout`, or the robot ahead is closer than `min_gap`,
   brake to zero.
6. Output `(v, ω)` with `ω = v·tan(δ)/L` on `cmd_vel_stamped` (the Humble
   `ackermann_steering_controller` takes speed and yaw rate and derives the steering angle).

Details: `FORMATION_CONTROL.md`.

## Communication layer

Single shared topic `/formation/leader_state` (`langrobot_msgs/LeaderState`), plus
`/<robot>/formation/state` (nav_msgs/Odometry in the formation frame) from each follower so the
next one can keep a safe distance. Followers only subscribe; the layer is a plain publish/subscribe
bus so it can later be replaced by peer-to-peer messages for decentralised coordination.
`ros2 service call /leader_state_publisher/set_enabled std_srvs/srv/SetBool "{data: false}"`
silences the broadcast to emulate communication loss.

## Deviations from the brief

* **Reference trajectory = leader's executed trail, not Nav2's plan.** The followers sit
  *behind* the leader, i.e. on ground the leader has already driven and cleared with its LiDAR;
  the plan lies ahead of the leader and cannot give "k·spacing behind". The plan is still
  transmitted (`plan` field) for visualisation and future look-ahead use.
* Odometry reference point is assumed to be the rear-axle centre (what the Ackermann
  controller integrates about) even though the URDF frame `base_footprint` is ~0.13 m ahead of
  it. Unverified; affects only a constant offset in formation geometry.

## Limitations (first prototype)

* **No collision avoidance for followers.** Only the leader has a LiDAR. Followers trust the
  leader's path and the safety gap to the robot ahead. Obstacles not seen by the leader, a
  leader that reverses, or a follower that leaves the path are not handled. Do not read this as
  swarm collision avoidance.
* Nav2's recovery behaviours (BackUp 0.25 m, in the upstream BT) make the leader reverse. The
  trail is frozen while reversing, so the followers stop at their slots; with `spacing=0.8` the
  leader can back to within ~0.55 m of follower 1, close to `min_gap=0.5`.
* The leader plans for a single robot footprint (`robot_radius 0.16`); the convoy's swept path
  is slightly wider than that on tight bends.
* Follower odometry is dead-reckoned and mapped with spawn offsets (see Frames).
* Communication loss is handled by timeout only; there is no re-sync behaviour besides resuming
  when messages return.
* Whole-system behaviour in Gazebo has not been observed.
