# ROS Topics, Services, Frames

> Derived from the launch/xacro/config files and node code. **Not** checked with
> `ros2 topic list` (no ROS runtime was available). Verify with the commands at the end.

`<r>` ∈ {`leader`, `follower_1`, …, `follower_6`}.

## Per robot (all seven)

| Topic | Type | Producer → consumer |
|---|---|---|
| `/<r>/robot_description` | `std_msgs/String` | `robot_state_publisher` → `ros_gz_sim create` |
| `/<r>/joint_states` | `sensor_msgs/JointState` | `joint_state_broadcaster` → `robot_state_publisher` |
| `/<r>/cmd_vel_stamped` | `geometry_msgs/TwistStamped` | `twist_stamper` (leader) or `follower_controller` → `ackermann_controller` (remapped from `~/reference`) |
| `/<r>/odom` | `nav_msgs/Odometry` | `ackermann_controller` (remapped from `~/odometry`), in `<r>/odom` |
| `/tf` | `tf2_msgs/TFMessage` | `ackermann_controller` (`<r>/odom → <r>/base_footprint`), `robot_state_publisher` (prefixed URDF tree) |
| `/tf_static` | `tf2_msgs/TFMessage` | `robot_state_publisher` |
| `/<r>/controller_manager/*`, `/<r>/ackermann_controller/*` | ros2_control | spawners |

`/tf` is deliberately **global**; uniqueness comes from frame-name prefixes, not from per-robot TF topics.

## Leader only

| Topic / interface | Type | Notes |
|---|---|---|
| `/leader/scan` | `sensor_msgs/LaserScan` | Gazebo gpu_lidar 10 Hz → `ros_gz_bridge`; frame `leader/lidar_link` |
| `/map` | `nav_msgs/OccupancyGrid` | `slam_toolbox` (the only SLAM instance); frame `map` |
| `map → leader/odom` | TF | `slam_toolbox` |
| `/leader/cmd_vel` | `geometry_msgs/Twist` | Nav2 `velocity_smoother` → `twist_stamper` |
| `/plan` | `nav_msgs/Path` | Nav2 `planner_server` → `leader_state_publisher` |
| `navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | goal interface (RViz 2D goal or `goal_sender`) |
| `/clock` | `rosgraph_msgs/Clock` | `ros_gz_bridge` |

## Formation layer

| Topic / interface | Type | Notes |
|---|---|---|
| `/formation/leader_state` | `langrobot_msgs/LeaderState` | leader → all followers, 20 Hz |
| `/<follower>/formation/state` | `nav_msgs/Odometry` | follower pose in the formation frame; consumed by the next follower (`predecessor_topic`) |
| `/leader_state_publisher/set_enabled` | `std_srvs/srv/SetBool` | `data:false` = emulate communication loss |

### `langrobot_msgs/LeaderState`

```
std_msgs/Header header          # frame_id = formation frame ("leader/odom")
uint32 seq                      # +1 per message; a gap indicates loss
geometry_msgs/Pose pose         # leader reference point
geometry_msgs/Twist twist       # linear.x forward speed, angular.z yaw rate
float32 steering_angle          # rad (bicycle model from v, ω)
nav_msgs/Path trail             # executed path, oldest → newest
nav_msgs/Path plan              # Nav2 global plan ahead (may be empty)
```

## Nodes

`/leader/robot_state_publisher`, `/follower_i/robot_state_publisher`,
`/<r>/controller_manager`, `/<r>/ackermann_controller`, `/<r>/joint_state_broadcaster`,
`/leader/twist_stamper`, `/slam_toolbox`, `/controller_server`, `/planner_server`,
`/smoother_server`, `/behavior_server`, `/bt_navigator`, `/waypoint_follower`,
`/velocity_smoother`, `/lifecycle_manager_navigation`, `/leader_state_publisher`,
`/follower_i/follower_controller`, (`/formation_metrics`, optional).

## Verification commands (run on the simulation machine)

```bash
ros2 node list
ros2 topic list -t
ros2 topic hz /leader/scan ; ros2 topic hz /formation/leader_state ; ros2 topic hz /follower_3/odom
ros2 run tf2_tools view_frames       # expect one tree: map → leader/odom → leader/base_footprint → …
ros2 run tf2_ros tf2_echo map leader/base_link
ros2 topic echo --once /formation/leader_state --field seq
```

## Multi-robot compatibility notes

All new interfaces are namespaced or prefixed. Still global by design: `/tf`, `/tf_static`,
`/clock`, `/map`, `/plan`, `/formation/leader_state`, and the Nav2 nodes (single leader navigation
stack).
