# LangRobot formation — simulation guide

## Requirements (as installed on the test machine)

Ubuntu 22.04, ROS 2 Humble, Gazebo Sim **Fortress** (`ign gazebo` 6.18) with `ros_gz` 0.244 and
`gz_ros2_control` 0.7.21, `slam_toolbox` 2.6.10, `ros2_controllers` 2.54 and `robot_localization` from apt.
Nav2 (humble branch) is built from source in this workspace (`src/navigation2`). No new dependencies were
installed for the formation.

## Build

```bash
cd ~/ackermann_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install          # or: --packages-select langrobot_msgs langrobot_formation langrobot_bringup ackermann_description
source install/setup.bash
```

## Run: one command

```bash
ros2 launch langrobot_bringup formation_sim.launch.py
```

This starts Gazebo (warehouse world) and spawns the leader and the six followers one by one. The column
is 0.8 m apart along +x behind the leader at the origin. When all seven controllers are active, it starts
SLAM Toolbox, the teammate scan filter, the leader state publisher and Nav2 for the leader. RViz2 opens
with the fixed frame `map`. Everything is up after about 45 s.

**Send a goal:** in RViz press **2D Goal Pose** and click and drag on the map. The tool publishes on
`/leader/goal_pose`. The leader plans and drives, and the six followers follow its path.

Launch arguments:

| Argument | Default | Meaning |
|---|---|---|
| `gui` | `true` | Gazebo GUI (`false` → server only, about 2× faster here) |
| `rviz` | `true` | start RViz2 |
| `nav` | `true` | start Nav2 for the leader |
| `follower_localization` | `external` | `external`: simulated positioning (noisy Gazebo pose); `odom`: wheel odometry only (drifts) |
| `formation_config` | `config/formation.yaml` | spacing, layout (`column` / `double_column`), gains, leader spawn |
| `world` | warehouse.sdf | world file |
| `metrics` | `true` | ground-truth metrics → `~/.ros/langrobot_metrics/<time>/{metrics.csv,summary.json}` |

## Scripted goals and tests (second terminal)

```bash
source ~/ackermann_ws/install/setup.bash
ros2 run langrobot_formation goal_sender --goal 4.0 0.0 0.0           # x y yaw in map
ros2 run langrobot_formation goal_sender --scenario left_turn         # see config/test_scenarios.yaml
ros2 run langrobot_formation goal_sender --goal 4 -1.5 0 --cancel-after 6   # stop test
ros2 run langrobot_formation goal_sender --cancel                     # cancel everything
ros2 run langrobot_bringup run_scenarios.sh comm_loss 5               # mute leader state for 5 s
ros2 run langrobot_bringup run_scenarios.sh spawn_obstacle 1.5 3.5    # 0.5 m box
ros2 param set /leader_state_publisher publish_enabled false          # manual comm-loss
```

The scenarios in `test_scenarios.yaml` are meant to be run in this order: straight → left_turn →
left_turn_west → right_turn → multi. Each one starts where the previous one ended.

## What you see

**Gazebo:** the warehouse, the leader (the robot with the LiDAR, front of the column) and six followers.

**RViz2:**

| Display | Topic |
|---|---|
| Map (SLAM) | `/map` |
| Global / local costmap | `/leader/global_costmap/costmap`, `/leader/local_costmap/costmap` |
| Leader LiDAR | `/leader/scan` |
| TF | all frames, `<ns>/` prefixed |
| Model leader, follower_1…6 | `/<ns>/robot_description` |
| Leader plan (Nav2) | `/leader/plan` (green) |
| Leader driven path | `/langrobot/leader_trajectory_path` (orange) |
| Goal (RViz) / Goal (script) | `/leader/goal_pose`, `/langrobot/leader_goal` |
| Formation markers | `/langrobot/formation_markers` |

Formation markers: a green sphere is a follower's reference slot. The cylinder is its actual position,
coloured by status: blue TRACK, green HOLD, red COMM LOST, orange SAFETY STOP, grey WAIT. A yellow line
joins actual to reference.

## Useful checks

```bash
ros2 topic hz /langrobot/leader_state                         # 20 Hz (sim time)
ros2 topic info -v /langrobot/leader_state                    # 1 publisher, 6 followers + metrics + visualizer
ros2 topic echo /langrobot/follower_states --field status     # 1 TRACK, 2 HOLD, 3 COMM_LOST, 4 SAFETY
ros2 control list_controllers -c /follower_3/controller_manager
cat $(ls -d ~/.ros/langrobot_metrics/* | tail -1)/summary.json
```

## Notes and troubleshooting

* **Real-time factor.** On the test laptop (i7 Tiger Lake, Iris Xe, 16 GB) it is about 0.5 with the
  Gazebo GUI and RViz, and about 1.0 headless (`gui:=false rviz:=false`). Everything runs on sim time, so
  behaviour is the same, only slower.
* **RViz GLSL message.** RViz prints `GLSL link result: active samplers with a different type refer to the
  same texture image unit` (Mesa/Intel). The map still renders; the message is cosmetic.
* **Stopping.** Ctrl-C in the launch terminal stops everything. If Gazebo survives:
  `pkill -f "ign gazebo"`. Stale Gazebo processes break the next launch.
* **One robot at a time.** Robots come up one after another, about 4 s each. Don't shorten this: parallel
  controller loading fails in gz_ros2_control.
* **Goal choice.** The column is 4.8 m long and the robots only drive forward (R ≥ 0.8 m). Goals that need
  the leader to loop back over its own column, or to turn tightly next to walls, may be rejected or
  aborted by Nav2. The robots then stop safely.
