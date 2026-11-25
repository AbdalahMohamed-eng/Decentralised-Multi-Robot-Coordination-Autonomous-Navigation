# Simulation Guide

> **None of this has been executed.** It was written on a machine without ROS 2/Gazebo. Expect
> to debug the first launch. The "Most likely first failures" section lists what to check first.

## 0. Prerequisites

Environment audited in `CODEBASE_AUDIT.md`: Ubuntu 22.04 (inferred), ROS 2 Humble, Gazebo
(Harmonic per upstream README; installed version not confirmed), Nav2 humble built from source in
the workspace.

Needed in the workspace/underlay (all already used by the existing stack): `ros_gz_sim`,
`ros_gz_bridge`, `gz_ros2_control` (humble), `ackermann_steering_controller`,
`joint_state_broadcaster`, `slam_toolbox`, `nav2_*`, `xacro`, `python3-yaml`. No new third-party
dependency was added.

## 1. Provenance / forking

`src/ackermann_robot` is a third-party repository (`sseifsalama/ackermann_robot`) and is
included here as an **unmodified submodule**. Nothing in this work edits it. If you later need to
change it, fork it on GitHub and repoint `.gitmodules`, so changes are version-controlled.

## 2. Build

The upstream README's ARM instructions left `COLCON_IGNORE` files in
`ackermann_simulation` and `ackermann_agent`. The simulation package must be buildable:

```bash
cd ~/ackermann_ws
rm src/ackermann_robot/ackermann_simulation/COLCON_IGNORE        # keep ackermann_agent ignored
# add the new packages to the workspace (they live in this repo under src/langrobot_*)
cp -r <path-to-this-repo>/src/langrobot_msgs <path-to-this-repo>/src/langrobot_formation \
      <path-to-this-repo>/src/langrobot_bringup src/
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to langrobot_bringup
source install/setup.bash
```

(Or clone this repo with `git clone --recurse-submodules` and build it as the workspace.)

## 3. Milestone-by-milestone validation

### A. Single robot (existing stack, baseline)

```bash
ros2 launch ackermann_simulation sim.launch.py
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}, angular: {z: 0.3}}"
ros2 topic hz /scan ; ros2 topic echo --once /odom
```

Confirms the unmodified upstream simulation works before adding anything. Stop it afterwards.

### B. Two robots (leader + 1 follower), no SLAM/Nav needed to see following

```bash
ros2 launch langrobot_bringup formation_sim.launch.py num_followers:=1
# in another terminal, drive the leader by hand:
ros2 topic pub -r 10 /leader/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}, angular: {z: 0.0}}"
ros2 topic echo /follower_1/cmd_vel_stamped
```

Note: with Nav2 running, `velocity_smoother` also publishes `/leader/cmd_vel`; for a manual test
stop it or publish via `/leader/cmd_vel_stamped` directly.

### C. Seven robots

```bash
ros2 launch langrobot_bringup formation_sim.launch.py          # 1 leader + 6 followers
ros2 node list | grep -c controller_manager                     # expect 7
ros2 topic list | grep -E "/(leader|follower_[1-6])/odom"        # expect 7
```

Initial positions: robots are spawned in a line behind the leader, `spacing` apart, heading
`leader_yaw`. Check that the warehouse has ~5 m of free floor behind the leader's spawn point,
otherwise move it: `leader_x:=… leader_y:=… leader_yaw:=…`.

### D. LiDAR + exactly one SLAM

```bash
ros2 topic hz /leader/scan                      # ~10 Hz
ros2 node list | grep -c slam_toolbox           # expect 1
ros2 topic list | grep scan                     # expect only /leader/scan
ros2 run tf2_tools view_frames                  # one connected tree rooted at map
```

### E. Leader navigation + curved-path formation

```bash
# RViz: Fixed Frame = map, add Map, LaserScan(/leader/scan), TF, and use "2D Goal Pose"
ros2 launch langrobot_bringup formation_sim.launch.py rviz:=true
# or scripted goals (flat x y yaw list, map frame)
ros2 run langrobot_formation goal_sender --ros-args -p use_sim_time:=true \
     -p goals:="[3.0, 0.0, 0.0,  5.0, 2.0, 1.57]"
```

### F. Full validation, with measurements

```bash
ros2 launch langrobot_bringup formation_sim.launch.py metrics:=true     # CSV in ~/langrobot_results/
# comms-loss test while the convoy is moving:
ros2 service call /leader_state_publisher/set_enabled std_srvs/srv/SetBool "{data: false}"
ros2 service call /leader_state_publisher/set_enabled std_srvs/srv/SetBool "{data: true}"
```

`formation_metrics` prints (on Ctrl-C) the max spacing error, max cross-track error and minimum
consecutive distance. Record the numbers in `TEST_RESULTS.md` — only real ones.

## 4. Configurable parameters

Launch arguments: `num_followers`, `spacing`, `world`, `leader_x/leader_y/leader_yaw`,
`spawn_delay`, `ctrl_delay`, `metrics`, `rviz`. All other formation parameters are in
`src/langrobot_formation/config/formation.yaml` (see `FORMATION_CONTROL.md`).

## 5. Most likely first failures (read before debugging blindly)

1. **gz_ros2_control and namespaces.** The xacro sets `<ros><namespace>`, `robot_param_node`
   (`/<r>/robot_state_publisher`) and remappings on the plugin. If `/<r>/controller_manager`
   never appears, this is the first suspect (check the gz_ros2_control `humble` branch
   supports these SDF tags in your installed version).
2. **World plugins.** `warehouse.sdf` uses `ignition::gazebo::systems::*` plugin names (Fortress
   style) while the README says Harmonic. If the world loads without sensors/physics, port the
   plugin names (`gz::sim::systems::*`) in a copy of the world and pass `world:=`.
3. **Fuel download.** The world pulls the `Depot` model from Gazebo Fuel on first load.
4. **Timing.** 7 spawns × controller start can overload a laptop. Increase `spawn_delay` /
   `ctrl_delay`. The upstream launch warns about the same race.
5. **Odometry reference point.** Formation geometry assumes odometry is at the rear axle.
   If the followers' spacing is off by a constant ~0.13 m, that is why.
6. **Nav2 BackUp recovery** can move the leader toward follower 1 (see limitations).
7. **Leader not moving after a goal:** check `ros2 lifecycle get /controller_server`,
   `ros2 topic echo /leader/cmd_vel`, and that `map → leader/odom` exists (SLAM needs the leader to
   move a few tens of centimetres before it publishes).
8. **Parameter types:** formation parameters are declared as doubles; pass `1.0`, not `1`, on the
   command line.
