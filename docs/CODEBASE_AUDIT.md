# LangRobot — Codebase Audit

Audit date: 2026-11-25. Scope: `/home/abdalah/ackermann_ws` (workspace on the developer's machine).

## 0. Method and limits — read this first

This audit was a **static audit**. The audit session could list and copy files from the workspace but had **no shell on the machine**. Nothing was executed.

- No `ros2 topic list`, `ros2 node list`, `tf2_tools`, `gz sim` or `colcon` command was run.
- The simulation was **not launched**. Every "works / does not work" statement below is therefore either (a) *read from source/config* or (b) *read from the colcon build logs*. Neither counts as "verified".
- Where the task asks for "actual commands and test outputs", the only real outputs available are the colcon build logs (Section 1). Section 12 lists the commands the developer needs to run to turn each "not verified" item into a verified one.
- The OS, Gazebo version, C++ compiler, GPU and the full list of installed ROS packages could **not** be read (no `lsb_release`, `gz sim --version`, `g++ --version`, `nvidia-smi`, `dpkg -l`).

Classification used below: **V** implemented and verified (only used for the build logs); **I** implemented, not verified; **P** partially implemented; **N** not implemented; **B** blocked/inconsistent.

## 1. Environment overview

| Item | Finding | Source |
|---|---|---|
| Machine | Linux, x86_64, hostname `abdalah` | desktop app device info |
| ROS 2 | **Humble** at `/opt/ros/humble` | `install/setup.sh`, colcon `events.log` (`ROS_DISTRO`, `AMENT_PREFIX_PATH`) |
| Python | **3.10** | build logs |
| Ubuntu | 22.04 **inferred** (Humble + Python 3.10 matches Jammy); not read directly | inference |
| Gazebo | **Unknown.** README targets Gazebo Harmonic with `ros_gz_sim` / `gz_ros2_control` (humble branch) | `ackermann_robot/README.md` |
| C++ compiler / GPU | Unknown | — |
| Workspace | `~/ackermann_ws` with `src/`, `build/`, `install/`, `log/`; isolated (non-merged) `--symlink-install` layout | `.colcon_install_layout`, log |
| Last build | `build_2026-10-24_01-06-11`: 37 jobs, **all exit code 0**. `ackermann_bringup`, `ackermann_description`, `ackermann_hardware`, `ackermann_msgs`, `nav2_bringup`, `nav2_graceful_controller`, `nav2_system_tests`, `sllidar_ros2` were *unselected* in that run (a partial build) | `events.log` |
| Build history | 15 build logs between 2026-10-17 and 2026-10-24; none after | `log/` |

Observations about the build state:

- `ackermann_agent` and `ackermann_simulation` currently contain a `COLCON_IGNORE` (created 2026-10-24 by the developer, following the README's "robot / ARM" instructions). **colcon will not rebuild either package**, although `install/` still holds an older install of both. If `colcon build` is run again, `sim.launch.py` will disappear from the install tree.
- Nav2 is built **from source** (Nav2 `humble` branch, ~35 packages) in the workspace and overlays `/opt/ros/humble`. This is a version-skew risk against the apt Nav2 packages.

## 2. Repository structure

GitHub repo: `AbdalahMohamed-eng/Decentralised-Multi-Robot-Coordination-Autonomous-Navigation` (branch `main`). It currently contains only `README.md`, `.gitignore`, `.gitmodules` and three **submodule pointers**:

| Path | Upstream | Branch | What it is |
|---|---|---|---|
| `src/ackermann_robot` | `sseifsalama/ackermann_robot` | `main` @ `d900d7f` | The robot: description, bringup, sim, hardware, LLM agent. **Not authored by the project owner**; the local git log has a single entry, `clone: from https://github.com/sseifsalama/ackermann_robot.git`, i.e. no local commits |
| `src/navigation2` | `ros-planning/navigation2` | `humble` @ `3c3db59` | Full upstream Nav2 (≈270 MB incl. `.git`) |
| `src/sllidar_ros2` | `Slamtec/sllidar_ros2` | `main` @ `3430009` | Slamtec LiDAR driver |

Anything the developer changed locally and did not commit inside those three repos is **not** in the GitHub repo. This could not be checked (needs `git status` in each).

`src/ackermann_robot/` packages:

| Package | Type | Role |
|---|---|---|
| `ackermann_description` | ament_cmake | xacro model (`robot`, `base`, `sensors`, `control`), STL meshes |
| `ackermann_bringup` | ament_cmake | configs (controllers, EKF, SLAM Toolbox, Nav2, AMCL), launch files, two saved maps, helper scripts |
| `ackermann_simulation` | ament_cmake | Gazebo world(s), `gz_bridge.yaml`, `sim.launch.py` (**COLCON_IGNORE**) |
| `ackermann_hardware` | ament_cmake (C++) | `ros2_control` `SystemInterface` for the physical robot (UART motor/encoder/IMU MCU, I²C PCA9685 steering servo) |
| `ackermann_msgs` | ament_cmake | one service, `DetectObject.srv` |
| `ackermann_agent` | ament_python | Gemini/Ollama LLM agent (terminal + HTTPS web UI + Whisper STT), Grounding-DINO service (**COLCON_IGNORE**) |

Also present: `assets/ADAPTATION_GUIDE.md`, drawio diagrams, and `ackermann_agent/.../certs/{cert,key}.pem` (self-signed web-UI certificate; ignored by the upstream `.gitignore`, so it is not committed).

## 3. Existing system architecture

```
                                   (dev machine / sim)                         (robot or sim)
 LLM agent (Gemini/Ollama) ──NavigateToPose──►  Nav2 (SmacHybrid + MPPI-Ackermann)
   ▲  voice (Whisper)  │                          │  /cmd_vel (Twist)
   │  DetectObject srv │                          ▼
 Grounding-DINO       twist_stamper.py ──/cmd_vel_stamped──► ackermann_steering_controller
                                                                  │ (ros2_control, 30 Hz)
        SLAM Toolbox (online_async) / AMCL  ◄── /scan             ▼
        map→odom                                   GazeboSimSystem (sim)  |  AckermannHardwareSystem (real)
        ▲                                           ├ rear wheel velocity, front steering position
 robot_localization EKF (real robot only): wheel odom vx + IMU yaw-rate ──► /odom
```

Key design facts (from source):

- **One robot, global names.** Everything is un-namespaced and absolute: `/cmd_vel`, `/cmd_vel_stamped`, `/odom`, `/scan`, `/camera/...`, `/tf`.
- **Sim and hardware share the same xacro**, switched by `hardware:=true|false`. Sim differs in: `gz_ros2_control` plugin, controller reading `gz_control_sim_time.yaml` (`use_sim_time: true`, `enable_odom_tf: true`).
- **Odometry paths differ**: in sim the controller's odometry is remapped straight to `/odom` and publishes `odom→base_footprint` TF itself. On hardware the EKF fuses wheel linear velocity and IMU yaw rate and `/odometry/filtered` is remapped to `/odom`; the controller TF is disabled (`enable_odom_tf: false`) and the EKF publishes the transform.
- Nav2 uses `twist` (not `TwistStamped`) so `twist_stamper.py` adapts `/cmd_vel` → `/cmd_vel_stamped` (Humble `ackermann_steering_controller` requires stamped, `use_stamped_vel: true`).
- Nav2 has no `map_server`/AMCL in `nav2.launch.py`; it runs `navigation_launch.py` only, so SLAM or AMCL must be launched separately for the `map→odom` transform.

## 4. Robot model analysis (`ackermann_description`)

| Property | Value | Notes |
|---|---|---|
| Wheelbase | 0.23529 m | scale: RC-car class, ~0.34 m long chassis collision box |
| Rear track | 0.18179 m | |
| Front pivot track | 0.12 m | kingpins closer together than rear wheels |
| Wheel radius / width | 0.0325 m / 0.026 m | |
| Masses | chassis 0.328 kg, wheel 0.031 kg | chassis inertia (0.03, 0.03, 0.05) looks far too large for 0.33 kg (see §8) |
| Steering | 2 revolute joints (front L/R), position-controlled, limit ±0.3733 rad (21.4°) | one command; the Ackermann controller computes both angles |
| Drive | rear L/R continuous joints, velocity-controlled, max 15.38 rad/s (~0.5 m/s) | |
| Frames | `base_footprint → base_link` (offset x −0.13 m, so the footprint is at the rear axle region), `camera_link`, `camera_optical_frame`, `lidar_link`, `imu_link` | |
| LiDAR (sim) | `gpu_lidar`, 360 samples, 0.15–12 m, 10 Hz, σ=0.01 m, mounted at (0.125, 0, 0.195) yawed π | |
| Camera (sim) | RGB only, **1920×1080 @ 20 Hz**, FOV 80°, at (0.23, 0, 0.1) | **no depth** |
| IMU | declared as a `ros2_control` sensor, `imu_link` at (0.117, 0.06, 0.05) | **no Gazebo IMU sensor in the xacro** (see §8) |
| Controller | `ackermann_steering_controller/AckermannSteeringController` + `joint_state_broadcaster` + `imu_sensor_broadcaster` | controller geometry matches the xacro numbers |
| Min turning radius | ≈ wheelbase / tan(21.4°) ≈ 0.60 m. Nav2 MPPI is set to `min_turning_r: 0.65` | consistent |

Implementation status:

- Chassis, steering, drive, LiDAR: **I** (complete in source, not run).
- Camera: **P** — RGB only; the camera `optical_frame_id` is `camera_link_optical` but the URDF frame is `camera_optical_frame`.
- IMU in sim: **P/B** — see §8.
- Depth / RGB-D: **N**.

## 5. Simulation analysis

Launch: `ros2 launch ackermann_simulation sim.launch.py` (currently excluded from builds by `COLCON_IGNORE`).

Sequence in `sim.launch.py`: `robot_state_publisher` → `ros_gz_bridge` (config `gz_bridge.yaml`) → `gz_sim` with `warehouse.sdf` → after 3 s `ros_gz_sim create` spawns the robot as `my_robot` at z=0.1 → on spawn exit + 12 s `joint_state_broadcaster` → then `ackermann_controller` and `twist_stamper`. RViz is started with `display.rviz`.

- Bridged topics (GZ→ROS only): `/clock`, `/camera/camera_info`, `/camera/image_raw`, `/scan`. Odometry and joint states come from `gz_ros2_control`. There is **no** bridge for IMU, `/cmd_vel`, or `/odom`.
- Worlds: `warehouse.sdf` (default; depot model with box walls ~30 m × 15 m, loaded from **Gazebo Fuel** `OpenRobotics/models/Depot` — needs internet on first load) and `empty.sdf`.
- World plugins are named `ignition::gazebo::systems::*` with `libignition-gazebo-*` file names (Gazebo Fortress naming), whereas the README says Gazebo Harmonic. Whether this loads under the installed Gazebo is **unverified**.
- A 3 s / 12 s timer chain is used to avoid races. It is fragile on slower machines and, in multi-robot form, would need to be rewritten per robot.
- Maps provided: `warehouse` (matches the world) and `innovation`. `amcl.launch.py` defaults to `maps/reception.yaml`, which **does not exist**.

Behaviour questions the task asks about, and what could be determined:

| Question | Answer |
|---|---|
| Can the robot move in sim? | Unknown (not run). Control chain is wired in source. |
| Does steering work? | Unknown. Geometry in xacro and controller agree. |
| Does SLAM work? | Unknown. `slam_toolbox` online_async with Ackermann-friendly params; depends on `/scan` + `odom→base_footprint` TF. |
| Localization (AMCL) | Unknown. Default map path is broken (see above). |
| Nav2 | Configured: SmacPlannerHybrid (Reeds-Shepp), MPPI `Ackermann` motion model (`vx` ±0.4 m/s, `min_turning_r` 0.65), Savitzky-Golay smoother, custom BT with costmap clears + backup/drive-on-heading recoveries. Unknown whether it executes goals. |
| Autonomous navigation | Upstream author reports it works (video in upstream README). **Not verified here.** |

## 6. ROS 2 communication analysis

Expected interfaces (derived from config/launch files, **not** from `ros2 topic list`):

| Interface | Type | Producer → consumer | Notes |
|---|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | gz bridge or rplidar → SLAM, AMCL, both costmaps | absolute topic in 4 places |
| `/odom` | `nav_msgs/Odometry` | controller (sim) or EKF (hw) → Nav2 | |
| `/tf`, `/tf_static` | | controller (sim), EKF (hw), RSP, SLAM/AMCL (`map→odom`) | global, un-prefixed frames |
| `/cmd_vel` | `geometry_msgs/Twist` | Nav2 → `twist_stamper` | |
| `/cmd_vel_stamped` | `TwistStamped` | `twist_stamper` → controller | |
| `/joint_states` | | `joint_state_broadcaster` | |
| `/imu_broadcaster/imu` | `sensor_msgs/Imu` | hardware only (sim has no IMU broadcaster spawned) | |
| `/camera/image_raw`, `/camera/camera_info` | | gz bridge | sim only |
| `/camera/image/compressed`, `/camera/trigger` | | `camera_compressor.py`/agent | hardware path; the agent expects these, sim does not publish them |
| `navigate_to_pose` | Nav2 action | agent → Nav2 | |
| `detect_object` | `ackermann_msgs/DetectObject` | agent → Grounding-DINO | needs GPU |
| `/amcl_pose`, `/voice_commands` | | | agent inputs |

No frequency measurements were possible. Bridge/SDF show LiDAR 10 Hz, camera 20 Hz, controller 30 Hz, EKF 30 Hz.

Multi-robot compatibility problems found (all by inspection):

1. No namespaces anywhere. Seven instances would collide on `/scan`, `/odom`, `/tf`, `/cmd_vel`, `/cmd_vel_stamped`, `/joint_states`, `/controller_manager`.
2. Absolute remappings in the xacro (`/ackermann_controller/odometry:=/odom`, `…/reference:=/cmd_vel_stamped`, `…/tf_odometry:=/tf`) prevent a clean `PushRosNamespace`.
3. Frame names are not prefixed (`base_footprint`, `odom`, `map`, `lidar_link`); every robot would publish the same TF tree into one `/tf`.
4. Nav2 params hard-code `/scan`, `/odom`, `base_link`; AMCL uses `base_footprint`. Costmap `robot_base_frame: base_link` vs EKF/controller `base_footprint` — consistent today, must be parametrised per robot.
5. `gz_bridge.yaml` and the spawn call use fixed names (`my_robot`, `scan`).
6. `gz_ros2_control` loads `controllers.yaml` with a hard-coded node name (`controller_manager`); a per-robot namespace needs rewriting of the parameter file or `RewrittenYaml`.
7. Default DDS is Cyclone (README recommendation); seven robots × 1920×1080 raw images at 20 Hz is a bandwidth problem on one host.
8. The LLM agent is built around a single robot (`navigate_to_pose`, `/amcl_pose` global).

## 7. Existing feature inventory

| Capability | Status | Evidence / notes |
|---|---|---|
| Robot simulation (Gazebo) | **I** | world + launch present; package currently COLCON_IGNOREd |
| Ackermann steering control | **I** | `ackermann_steering_controller`, geometry consistent |
| LiDAR perception | **I** (sim `gpu_lidar`), **I** (hardware: but launch uses `rplidar_ros`, see §8) | |
| Camera perception | **P** | RGB only, large resolution, frame-id mismatch |
| Depth / RGB-D | **N** | |
| IMU | **P** | hardware path complete; sim path questionable |
| Odometry / EKF | **I** | hardware EKF; sim uses raw controller odom |
| SLAM (single robot) | **I** | `slam_toolbox` online_async + tuned `slam.yaml` |
| Localization (AMCL) | **P** | config present; default map file missing |
| Nav2 navigation | **I** | SmacHybrid + MPPI Ackermann, custom BT |
| Obstacle avoidance | **I** | Nav2 costmaps + MPPI; no local reactive layer such as collision_monitor |
| Real-robot interface | **I** | C++ `AckermannHardwareSystem`; only testable on the physical robot |
| LLM agent (single robot) | **I** | Gemini/Ollama tools: navigate, save/list locations, camera query, DINO search; web UI + Whisper |
| VLM (object detection) | **P** | Grounding-DINO service, hardware only, GPU required |
| VLA | **N** | no action-generating model; the "agent" does language→Nav2 goal only |
| Robot-to-robot communication | **N** | |
| Multi-robot support | **N** | see §6 |
| Shared / merged mapping | **N** | |
| Formation control | **N** | |
| Cooperative exploration (frontier etc.) | **N** | |
| Task allocation | **N** | |
| Fault tolerance | **N** | single-robot Nav2 recoveries only |
| Monitoring / visualization | **P** | one RViz config for one robot |
| Automated tests / CI / docker | **N** | README: "To be implemented" |

## 8. Problems and limitations

Severity: **H** blocks the project plan, **M** will bite soon, **L** hygiene.

| # | Sev | Finding | Detail |
|---|---|---|---|
| 1 | H | No multi-robot design | See §6 — namespaces, TF prefixes, controller naming, bridge names, spawn names |
| 2 | H | Project depends on a third-party repo you do not control | `ackermann_robot` is `sseifsalama`'s; the developer's changes cannot be preserved or reviewed unless there is a fork |
| 3 | H | Simulation is excluded from builds | `COLCON_IGNORE` in `ackermann_simulation` and `ackermann_agent`; a rebuild loses `sim.launch.py` from `install/` |
| 4 | M | World/Gazebo version mismatch risk | SDF uses `ignition::gazebo::systems::*` plugin names; README says Harmonic. Needs checking against the installed `gz sim --version` |
| 5 | M | Sim has no IMU data | URDF declares the `imu_sensor` in `ros2_control` but `sensors.xacro` has no Gazebo `<sensor type="imu">`; `sim.launch.py` never spawns `imu_broadcaster` nor the EKF. Sim therefore runs on raw controller odometry, which differs from the hardware pipeline |
| 6 | M | `amcl.launch.py` default map `reception.yaml` does not exist | maps present: `warehouse`, `innovation` |
| 7 | M | `lidar.launch.py` uses `rplidar_ros` (`rplidar_composition`) but the workspace builds `sllidar_ros2` (executable names differ) | README step 3 clones `sllidar_ros2`; `install/` has `sllidar_ros2`, not `rplidar_ros` |
| 8 | M | README references package `ackermann_camera` which does not exist (camera launch is in `ackermann_bringup`) | docs bug |
| 9 | M | Camera frame id mismatch | sensor `optical_frame_id=camera_link_optical` vs URDF `camera_optical_frame` → TF lookups for image-based work will fail |
| 10 | M | Camera 1920×1080 @ 20 Hz in sim | far too heavy ×7; no depth stream, so RGB-D requirement is unmet |
| 11 | M | Chassis inertia (0.03, 0.03, 0.05 kg·m²) for a 0.328 kg body | about 10–20× larger than a uniform box of that size gives (≈0.0013 / 0.0013 / 0.0037); likely makes yaw response sluggish in sim |
| 12 | M | Nav2 built from source into the same workspace as apt Nav2 | version skew; and `nav2_system_tests` (64 MB of meshes) is built |
| 13 | M | Fuel model download at world load | no offline reproducibility |
| 14 | M | Timer-chained spawning (3 s, 12 s) | race-prone; will not scale to seven robots |
| 15 | L | Two near-duplicate Nav2 param files (`nav2_amcl.yaml`, `nav2_params_amcl.yaml`) | only `nav2_amcl.yaml` is referenced by launch files |
| 16 | L | Nav2 params carry `use_sim_time: false` | works only because `nav2_bringup` rewrites it from the launch arg; `amcl.launch.py`/`nav2.launch.py` default to `false` while `slam.launch.py` defaults to `true` |
| 17 | L | Agent model IDs (`gemma-4-31b-it`, `gemma-3-27b-it`) are hard-coded, and the agent needs an API key | not verified; configuration smell |
| 18 | L | `ackermann_agent` has a `certs/key.pem` on disk | correctly git-ignored upstream; keep it out of the new repo |
| 19 | L | No tests, CI, docker | |
| 20 | L | `nav2_mppi_controller` limits `vx_max 0.4 m/s`, costmap `robot_radius 0.16` while the chassis box is 0.34 m long | footprint is a circle approximation of a long thin vehicle; wasteful in tight spaces |

## 9. Reusable components

Keep as-is:

- `ackermann_description` geometry and the sim/hardware xacro switch (after fixing #9, #11).
- `ackermann_steering_controller` configuration and `twist_stamper.py`.
- The Nav2 setup for **one** Ackermann robot: SmacPlannerHybrid + MPPI(Ackermann) + custom BT.
- `slam.yaml` as the baseline single-robot SLAM configuration.
- `ackermann_hardware` for the physical-robot path (do not touch unless real robots are built).
- The `ackermann_agent` tool-calling pattern as the *seed* for a high-level language interface.
- `ackermann_msgs/DetectObject.srv`.

## 10. Missing functionality (relative to the LangRobot vision)

| Capability | Exists | Reusable | Needs change | To be developed | Depends on |
|---|---|---|---|---|---|
| Independent robot autonomy | one robot, full Nav2 stack | launch + Nav2 params | namespacing, per-robot `RewrittenYaml`, frame prefixes | per-robot bringup launcher | — |
| LiDAR navigation | yes | everything | `/scan` etc. → relative names | — | namespacing |
| RGB-D perception | RGB only | camera link | add depth camera, lower resolution, fix frame ids | depth bridge, point cloud/semantic layer | sim sensor update |
| Collaborative mapping | none | `slam_toolbox` per robot | — | map merge (e.g. `multirobot_map_merge`) or decentralized SLAM; shared representation | namespaces, TF prefixes, comms |
| Decentralized communication | none | — | — | peer discovery, state broadcast, DDS domain/QoS plan, failure detection | namespaces |
| Cooperative exploration | none | — | — | frontier detection + decentralized assignment | shared map, comms |
| Leader–follower formation | none | Nav2 follower pieces (reuse `navigate_to_pose`) | — | formation controller respecting Ackermann limits (min radius ≈ 0.6 m) | multi-robot odom/TF |
| Distributed task allocation | none | — | — | CBBA-style allocator over relative topics | comms |
| Fault tolerance | none | Nav2 BT recoveries | — | heartbeat, task reallocation, dropout handling | comms, allocation |
| VLM/VLA | Grounding-DINO service (HW only) + text LLM | `DetectObject.srv` | make sim-capable | high-level language→task decomposition, then (optionally) VLA | exploration, per-robot camera |
| Monitoring | single RViz | `display.rviz` | per-robot displays | fleet dashboard, metrics logging for the evaluation chapter | all |

## 11. Proposed target architecture

Keep conventional robotics for autonomy and use AI only above it:

```
 L4  Language / VLM layer        (task intent → task list; later VLA)         [off critical path]
 L3  Swarm coordination          exploration planner · task allocation · formation · fault monitor   (decentralised, per-robot node)
 L2  Shared world model          per-robot SLAM map + merged map + peer poses (relative topics /robot_N/...)
 L1  Single-robot autonomy       Nav2 (SmacHybrid + MPPI) · AMCL/SLAM · EKF      (existing, namespaced)
 L0  Platform                    ackermann controller · Gazebo/gz_ros2_control · sensors
```

Design rules for the multi-robot refactor: one `robot_name` argument drives `PushRosNamespace`, a TF prefix, per-robot param rewriting, and unique Gazebo entity names; a single launch file spawns N robots; cross-robot data goes only through explicit, namespaced topics (`/shared/…`) so the decentralised claim can be measured (bytes/s per robot).

## 12. Recommended implementation roadmap

Do not start any of this until reviewed.

**Milestone 0 – Verify the baseline (no code changes).** Run the commands below, capture outputs into this document, and fix nothing yet.

**Milestone 1 – Own the code and make the single robot reproducible.** Fork `ackermann_robot`, remove `COLCON_IGNORE` from `ackermann_simulation`, resolve findings #3–#6, #9 and #11, re-run Section 12 commands and record real results.

**Milestone 2 – Namespacing and N-robot spawn (target 2, then 7).** Findings #1, #14; relative topic names; `RewrittenYaml` per robot; unique TF prefixes; single multi-robot launch; reduce camera resolution and add depth.

**Milestone 3 – Shared mapping + decentralised exploration** (map merge, frontier exploration, communication metrics), followed by task allocation, formation, fault tolerance and the VLM layer, in that order (matching the project instruction not to skip foundational validation).

### Commands to run to verify the baseline (not executed in this audit)

```bash
lsb_release -a; uname -a; echo $ROS_DISTRO; python3 --version; g++ --version | head -1
gz sim --version; echo $RMW_IMPLEMENTATION; nvidia-smi | head -5
ros2 pkg list | grep -E "ackermann|nav2_bringup|slam_toolbox|robot_localization|ros_gz|gz_ros2_control|rplidar|sllidar"
cd ~/ackermann_ws && git -C src/ackermann_robot status --short && git -C src/ackermann_robot log --oneline origin/main..HEAD
find src/ackermann_robot -name COLCON_IGNORE
# simulation (needs the COLCON_IGNORE in ackermann_simulation removed first, or use the existing install)
source install/setup.bash && ros2 launch ackermann_simulation sim.launch.py
ros2 node list; ros2 topic list -t; ros2 service list | head -40; ros2 action list
ros2 topic hz /scan; ros2 topic hz /odom; ros2 topic echo --once /odom
ros2 run tf2_tools view_frames
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}, angular: {z: 0.3}}"
ros2 launch ackermann_bringup slam.launch.py use_sim_time:=true
ros2 launch ackermann_bringup nav2.launch.py use_sim_time:=true
```
