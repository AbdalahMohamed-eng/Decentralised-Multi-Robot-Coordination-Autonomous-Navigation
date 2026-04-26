# Adapting This Project to Your Own Hardware

This guide walks you through every layer of the stack that needs to change when porting this project from the current robot to **your own custom Ackermann-steered platform**. Each section maps to a specific package or config file, explains what the current implementation does, and tells you exactly what to modify.

---

## Table of Contents

1. [Architecture Overview](#architecture-overview)
2. [Adapting the URDF (ackermann_description)](#1-adapting-the-urdf)
3. [Adapting the Hardware Interface (ackermann_hardware)](#2-adapting-the-hardware-interface)
4. [Adapting the Controllers (ackermann_bringup/config)](#3-adapting-the-controllers)
5. [Adapting Sensor Fusion & EKF](#4-adapting-sensor-fusion--ekf)
6. [Replacing Sensors (LiDAR, IMU, Camera)](#5-replacing-sensors)
7. [Adapting SLAM](#6-adapting-slam)
8. [Adapting Localization (AMCL)](#7-adapting-localization-amcl)
9. [Adapting Navigation (Nav2)](#8-adapting-navigation-nav2)
10. [Adapting Simulation (Gazebo)](#9-adapting-simulation-gazebo)
11. [Adapting the AI Agent Layer](#10-adapting-the-ai-agent-layer)
12. [Checklist](#checklist)

---

## Architecture Overview

The repository is split into modular ROS 2 packages:

| Package | Purpose |
|---|---|
| `ackermann_description` | URDF/Xacro model, meshes, sensor frames |
| `ackermann_hardware` | `ros2_control` hardware interface (serial + I2C to real actuators/sensors) |
| `ackermann_bringup` | Launch files, controller YAML, Nav2 params, SLAM config, EKF config |
| `ackermann_simulation` | Gazebo Harmonic world files and sim-specific configs |
| `ackermann_agent` | High-level autonomy (SLAM exploration, Grounding DINO, LLM agent) |
| `ackermann_msgs` | Custom message definitions |

When adapting, you will work in this order: URDF first, then hardware comms, then controllers, then navigation tuning.

---

## 1. Adapting the URDF

`ackermann_description/urdf/`

The URDF is split into three Xacro files included by `robot.xacro`:

| File | What It Defines |
|---|---|
| `base.xacro` | Chassis, wheels, steering links/joints, physical dimensions |
| `sensors.xacro` | LiDAR, camera, and IMU link/joint placements |
| `control.xacro` | `ros2_control` hardware plugin selection (sim vs. real) and joint interface declarations |

### 1.1 Physical Dimensions (`base.xacro`)

These properties at the top of `base.xacro` define the entire kinematic model. **Measure your robot and replace every value:**

```xml
<!-- Current values — replace with YOUR measurements -->
<xacro:property name="track" value="0.18179"/>            <!-- Rear wheel center-to-center distance -->
<xacro:property name="front_pivot_track" value="0.12"/>    <!-- Front steering pivot center-to-center -->
<xacro:property name="wheelbase" value="0.23529"/>         <!-- Front axle to rear axle distance -->
<xacro:property name="pivot_wheel_offset_y" value="0.0325"/> <!-- Offset of wheel from steering pivot -->
<xacro:property name="wheel_offset_z" value="0.0131"/>    <!-- Height of wheel center above chassis origin -->

<xacro:property name="wheel_radius" value="0.0325"/>
<xacro:property name="wheel_width" value="0.026"/>
<xacro:property name="wheel_mass" value="0.031"/>
<xacro:property name="chassis_mass" value="0.328"/>
```

> [!IMPORTANT]
> The `wheelbase`, `track`, `front_pivot_track`, and `wheel_radius` values **must be consistent** between the URDF, the controller YAML (`controllers.yaml`), and the Nav2 params. A mismatch will cause odometry drift or incorrect path planning.

### 1.2 Steering & Drive Limits

```xml
<xacro:property name="steering_max" value="0.373302"/>      <!-- Max steering angle in radians -->
<xacro:property name="wheel_velocity_max" value="15.38"/>    <!-- Max wheel angular velocity rad/s -->
<xacro:property name="wheel_effort_max" value="0.206"/>      <!-- Max torque in Nm -->
```

Derive `steering_max` from your physical steering linkage limit. Derive `wheel_velocity_max` from your desired top speed: `v_max / wheel_radius`.

### 1.3 Meshes

The current robot uses two STL files in `meshes/` (`chasis.stl`, `wheel.stl`). Replace these with your own CAD exports. The mesh origin and orientation must match the URDF link origins — adjust the `<origin>` tag inside `<visual>` if needed.

### 1.4 Inertia Values

The current values are rough estimates. For accurate simulation, either:
- Compute inertia from your CAD software, or
- Use the standard cylinder/box formulas with your measured mass and geometry.

---

## 2. Adapting the Hardware Interface

`ackermann_hardware/`

This is the `ros2_control` **SystemInterface** plugin that bridges ROS 2 controllers to your physical actuators and sensors. The current implementation talks to two buses:

| Bus | What It Controls | Current Hardware |
|---|---|---|
| **Serial (UART)** | Drive motors + encoder reads + IMU reads | MCU over `/dev/ttyAMA1` |
| **I2C** | Steering servo | PCA9685 PWM driver on `/dev/i2c-1` |

### 2.1 Understanding the Current Architecture

```
ros2_control controller_manager
        │
        ▼
AckermannHardwareSystem (ackermann_system.cpp)
        │
        ├── SerialComms  ──►  MCU (motors + encoders + IMU)
        │     • set_motor_values(left_vel, right_vel)
        │     • read_sensor_values(l_enc, r_enc, imu_data[6])
        │
        └── I2CComms  ──►  PCA9685 (steering servo)
              • set_servo_duty(channel, pwm_counts)
```

**Joint interfaces exported:**

| Joint | Command | State |
|---|---|---|
| `rear_left_wheel_joint` | velocity | position, velocity |
| `rear_right_wheel_joint` | velocity | position, velocity |
| `front_left_steering_joint` | position | position |
| `front_right_steering_joint` | position | position |
| `front_left_wheel_joint` | — | position, velocity (dummy, for RViz) |
| `front_right_wheel_joint` | — | position, velocity (dummy, for RViz) |
| `imu_sensor` | — | accel xyz, gyro xyz, orientation xyzw |

### 2.2 What to Change

**If your comms protocol is different** (e.g., CAN bus, EtherCAT, USB HID, different serial protocol):
- Replace or rewrite `serial_comms.hpp` and `i2c_comms.hpp` with your own communication classes.
- Keep the same public API shape (`connect()`, `disconnect()`, `connected()`, read/write methods) or update `ackermann_system.cpp` to use your new API.

**If your motor controller expects different commands** (e.g., PWM duty cycle instead of velocity, or a single motor instead of two):
- Modify the `write()` method in `ackermann_system.cpp`.

**If your steering is not servo-based** (e.g., stepper motor, second DC motor with encoder):
- Replace the `SteeringWheel` class and its `get_servo_duty_cycle()` lookup table.
- If you have a steering encoder, you can read actual position instead of simulating it in `update()`.

**If your encoder resolution is different:**
- Change `enc_counts_per_rev` in `hardware.yaml` (and the default in `robot.xacro`). The current value is `2464` (616 PPR × 4 quadrature).

**If you don't have an IMU:**
- Remove IMU-related state interfaces from both `ackermann_system.cpp` and `control.xacro`.
- Remove the `imu_broadcaster` from `controllers.yaml`.
- Update `ekf.yaml` to remove the `imu0` sensor input.

### 2.3 Steering Calibration (steering_wheel.hpp)

**Note on Ackermann Geometry:** The `ackermann_steering_controller` theoretically commands the left and right steering joints as separate motors. Because the physical robot uses a single central steering servo, the hardware interface resolves this by averaging the commanded left and right angles before applying the lookup table (LUT). This ensures steering accuracy and trajectory similarity.

The **lookup table (LUT)** maps commanded steering angles (radians) to PCA9685 PWM counts. Due to the lack of geometric data about the robot's linkage, LUT was calibrated by:

1. Commanding a fixed PWM value.
2. Driving the robot at a known velocity to trace a circle.
3. Measuring the circle radius with tape.
4. Back-calculating the steering angle from Ackermann kinematics.

You will need to build your own mapping if using a steering linkage — either through a similar process, or analytically if you have geometric data about your linkage.

### 2.4 Hardware Parameters (`control.xacro`)

The hardware plugin parameters are passed through the URDF. Update these to match your wiring:

```xml
<param name="serial_device">/dev/ttyAMA1</param>     <!-- Your serial port -->
<param name="baud_rate">115200</param>                 <!-- Your baud rate -->
<param name="i2c_device">/dev/i2c-1</param>            <!-- Your I2C bus -->
<param name="i2c_address">64</param>                   <!-- Your I2C address (decimal) -->
<param name="servo_channel">0</param>                  <!-- Your PCA9685 channel -->
<param name="enc_counts_per_rev">2464</param>          <!-- Your encoder CPR -->
```

These can also be overridden at launch time via `hardware.yaml` in `ackermann_bringup/config/`.

---

## 3. Adapting the Controllers

`ackermann_bringup/config/controllers.yaml`

The project uses three `ros2_control` controllers:

| Controller | Type | Purpose |
|---|---|---|
| `joint_state_broadcaster` | JointStateBroadcaster | Publishes `/joint_states` for RViz and TF |
| `ackermann_controller` | AckermannSteeringController | Converts `/cmd_vel_stamped` → individual wheel velocities + steering angles |
| `imu_broadcaster` | IMUSensorBroadcaster | Publishes `/imu_broadcaster/imu` from hardware state interfaces |

### 3.1 Ackermann Controller Geometry

These values **must match your URDF** exactly:

```yaml
ackermann_controller:
  ros__parameters:
    wheelbase: 0.23529          # Must match URDF
    rear_wheel_track: 0.18179   # Must match URDF 'track'
    front_wheel_track: 0.12     # Must match URDF 'front_pivot_track'
    front_wheels_radius: 0.0325 # Must match URDF 'wheel_radius'
    rear_wheels_radius: 0.0325  # Must match URDF 'wheel_radius'
    max_steering_angle: 0.373302 # Must match URDF 'steering_max'
```

### 3.2 Controller Rate

```yaml
controller_manager:
  ros__parameters:
    update_rate: 30  # Hz — match to your hardware's serial update rate
```

If your MCU can handle faster communication, increase this. If you experience serial buffer overflows, decrease it.

---

## 4. Adapting Sensor Fusion & EKF

`ackermann_bringup/config/ekf.yaml`

The project uses `robot_localization`'s Extended Kalman Filter to fuse wheel odometry with IMU data.

### Current Sensor Configuration

| Source | What's Used | Why |
|---|---|---|
| Wheel odometry (`/ackermann_controller/odometry`) | Linear X velocity only | No steering encoder → yaw from odometry is unreliable |
| IMU (`/imu_broadcaster/imu`) | Yaw angular velocity only | The IMU provides reliable turn-rate data |

**Note on Steering Feedback:** Due to the lack of a physical steering encoder on the real robot, the steering position feedback sent from the hardware interface is "faked" (the commanded position is simply echoed back). Because this faked feedback makes odometry-derived yaw unreliable in the real world, the IMU is solely responsible for controlling the whole yaw feedback in the sensor fusion loop.

### What to Change

**If you have a steering encoder** (and thus reliable odometry yaw):
```yaml
# Enable yaw velocity from odometry as well
odom0_config: [false, false, false,
               false, false, false,
               true,  false, false,
               false, false, true,   # ← Enable yaw velocity
               false, false, false]
```

**If you don't have an IMU**, remove the `imu0` block entirely and rely solely on odometry. Your localization will be less accurate during turns.

**If you have additional sensors** (e.g., GPS, visual odometry), add them as `odom1`, `imu1`, etc. following the `robot_localization` documentation.

---

## 5. Replacing Sensors

`ackermann_description/urdf/sensors.xacro`

### 5.1 LiDAR

**Current hardware:** RPLidar A1 

**To replace with a different LiDAR:**

1. **Update `sensors.xacro`** — change the `lidar_link` visual geometry and the `lidar_joint` origin to match your sensor's physical mounting position on the chassis.

2. **Install the appropriate ROS 2 driver** for your LiDAR.

3. **Update the scan topic** if your driver publishes on a different topic. Check:
   - `slam.yaml` → `scan_topic`
   - `nav2_params_amcl.yaml` → `amcl.scan_topic` and costmap `observation_sources`
   - Launch files that remap `/scan`

4. **Update range parameters** in SLAM and Nav2 configs to match your sensor's min/max range.

### 5.2 Camera

**Current hardware:** USB camera (on real robot), simulated camera (in Gazebo).

To swap to a different camera, install its ROS 2 driver and ensure it publishes on the expected topic (`camera/image_raw`). Update the `camera_joint` origin in `sensors.xacro` to match your mounting position.

### 5.3 IMU

**Current hardware:** MPU6050, connected through the MCU (data read via serial alongside encoder data).

If your IMU is a standalone I2C/SPI sensor with its own ROS 2 driver (e.g., BNO055, ICM-20948):
- Remove the IMU state interfaces from `control.xacro` and `ackermann_system.cpp`.
- Remove the `imu_broadcaster` from `controllers.yaml`.
- Launch your IMU driver node separately and update `ekf.yaml` to subscribe to its topic.

---

## 6. Adapting SLAM

`ackermann_bringup/config/slam.yaml`

The project uses **SLAM Toolbox** in `mapping` mode. Key parameters to tune for your robot:

```yaml
slam_toolbox:
  ros__parameters:
    base_frame: base_footprint      # Must match your URDF root frame
    scan_topic: /scan               # Must match your LiDAR topic
    resolution: 0.05                # Map grid resolution (m/cell) — decrease for finer maps
    min_laser_range: 0.2            # Your LiDAR's minimum range
    max_laser_range: 10.0           # Your LiDAR's maximum range
    minimum_travel_distance: 0.5    # Min distance before inserting a new scan node
    minimum_travel_heading: 0.5     # Min rotation (rad) before inserting a new scan node
```

---

## 7. Adapting Localization (AMCL)

`ackermann_bringup/config/nav2_params_amcl.yaml` (under `amcl:`)

AMCL is used when navigating a **pre-built map**. Key tuning parameters:

```yaml
amcl:
  ros__parameters:
    robot_model_type: "nav2_amcl::DifferentialMotionModel"  # Works well for Ackermann
    min_particles: 500
    max_particles: 2000
    laser_max_range: 10.0       # Match your LiDAR
    laser_min_range: 0.2        # Match your LiDAR
    max_beams: 60               # More beams = more accurate but slower
    
    # Motion model noise — tune these based on how much your robot slips
    alpha1: 0.1   # Rotation noise from rotation
    alpha2: 0.2   # Rotation noise from translation
    alpha3: 0.3   # Translation noise from translation
    alpha4: 0.3   # Translation noise from rotation
```

> Although the robot uses Ackermann steering, AMCL's `DifferentialMotionModel` works well in practice because the EKF already outputs clean fused odometry. If your robot has significant mechanical slip or backlash, increase the `alpha` values.

---

## 8. Adapting Navigation (Nav2)

`ackermann_bringup/config/nav2_params_amcl.yaml`

### 8.1 Path Planner (SmacPlannerHybrid)

The planner generates kinematically-feasible paths using a **Reeds-Shepp** motion model. Key parameter:

```yaml
planner_server:
  ros__parameters:
    GridBased:
      minimum_turning_radius: 0.80  # In meters — must be >= your robot's physical minimum
      motion_model_for_search: "REEDS_SHEPP"  # Allows forward + reverse
```

Measure your robot's actual minimum turning radius and set this value **slightly larger** than reality to give the planner safe margin.

### 8.2 Path Controller (MPPI)

The MPPI controller is specifically configured for Ackermann kinematics:

```yaml
FollowPath:
  plugin: "nav2_mppi_controller::MPPIController"
  motion_model: "Ackermann"           # Critical — do NOT change to "DiffDrive"
  AckermannConstraints:
    min_turning_r: 0.65               # Minimum turning radius in meters
  vx_max: 0.4                         # Max forward speed (m/s)
  vx_min: -0.4                        # Max reverse speed (m/s)
  wz_max: 0.67                        # Max yaw rate (rad/s) — derived from vx_max / min_turning_r
```


### 8.3 Costmap Footprint

```yaml
local_costmap:
  local_costmap:
    ros__parameters:
      robot_radius: 0.16   # Simple circular footprint — replace with your robot's radius
      # Or use a polygon footprint for more accuracy:
      # footprint: "[[0.32, 0.10], [0.32, -0.10], [-0.06, -0.10], [-0.06, 0.10]]"
```


### 8.4 Velocity Smoother

```yaml
velocity_smoother:
  ros__parameters:
    max_velocity: [0.4, 0.0, 0.67]    # [vx, vy, wz] — vy is always 0 for Ackermann
    min_velocity: [-0.4, 0.0, -0.67]
    max_accel: [0.4, 0.0, 0.8]
    max_decel: [-0.4, 0.0, -0.8]
    deadband_velocity: [0.03, 0.0, 0.0]  # Below this, command is zeroed
```


---

## 9. Adapting Simulation (Gazebo)

`ackermann_simulation/` and `ackermann_description/urdf/control.xacro`

The simulation path uses `gz_ros2_control` with Gazebo Harmonic. When `hardware:=false` (default), the URDF loads the `GazeboSimSystem` plugin instead of the real hardware plugin.

### What to Change

- **World files:** Replace the Gazebo world in `ackermann_simulation/worlds/` with an environment that matches your testing space.
- **Sensor simulation:** The Gazebo sensor plugins in `sensors.xacro` (camera, gpu_lidar, IMU) simulate the sensor data. Update their parameters (FOV, resolution, range, noise) to match your real sensors.
- **Physics tuning:** If your simulated robot behaves differently from reality, tune friction (`mu1`, `mu2`) and contact parameters in the `<gazebo>` tags within `base.xacro`.


---

## 10. Adapting the AI Agent Layer

`ackermann_agent/`

The high-level autonomy layer is largely **hardware-agnostic** — it communicates through standard ROS 2 topics and actions (Nav2 goals, camera images, etc.). You typically don't need to modify it when changing hardware, unless:

- **You change the camera topic name** → update the image subscriber in the Grounding DINO node.
- **You change the Nav2 action server name** → update the navigation client in the agent node.

---

## Checklist

Use this checklist when porting to new hardware:

- [ ] **Measure** your robot's wheelbase, track widths, wheel radius, and max steering angle
- [ ] **Update `base.xacro`** with your physical dimensions and inertia values
- [ ] **Replace STL meshes** in `meshes/` with your own CAD exports
- [ ] **Update `sensors.xacro`** with your sensor mounting positions
- [ ] **Implement your communication layer** (replace `serial_comms.hpp` / `i2c_comms.hpp`)
- [ ] **Update `ackermann_system.cpp`** if your joint layout differs
- [ ] **Calibrate steering** — build a new LUT in `steering_wheel.hpp` or implement analytic mapping
- [ ] **Update `hardware.yaml`** with your serial/I2C device paths and encoder resolution
- [ ] **Update `controllers.yaml`** geometry to match URDF
- [ ] **Update `ekf.yaml`** sensor configuration based on available sensors
- [ ] **Install your LiDAR driver** and update scan topics across all configs
- [ ] **Tune `slam.yaml`** laser range and travel thresholds for your robot's speed/size
- [ ] **Tune `nav2_params_amcl.yaml`** — turning radius, velocity limits, costmap footprint
- [ ] **Test in simulation first** before deploying to real hardware
- [ ] **Verify odometry** — drive in a circle with teleop and check the `/odom` trail in RViz
