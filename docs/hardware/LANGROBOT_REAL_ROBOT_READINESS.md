# LangRobot — real-robot readiness

**Verdict: SIMULATION VALIDATED ONLY (partially).** Not ready for controlled hardware testing of the
swarm. No physical hardware was available or tested; every hardware row below is NOT TESTED.

## 1. What exists today for hardware

* `ackermann_hardware`: a ros2_control plugin for **one** robot: serial link to a motor MCU (36-byte
  encoder + IMU packet with checksum, ASCII wheel-speed commands), PCA9685 servo over I2C for steering,
  steering angle estimated (no sensor).
* `sllidar_ros2` driver package; single-robot launch files in `ackermann_bringup`.
* This PC has no `/dev/ttyAMA*` / `ttyUSB*` device; nothing was exercised.

### Defects found by reading the hardware plugin (not tested)

| Severity | Finding (`ackermann_hardware/src/ackermann_system.cpp`, `serial_comms.hpp`) |
|---|---|
| Critical | No communication watchdog: if encoder packets stop, `read()` keeps returning OK with old values. |
| Critical | `on_deactivate` centres the servo but never commands zero wheel speed. |
| Critical | Nothing in this repository shows the motor MCU stops when commands stop arriving; the firmware is not in the repository. |
| High | `timeout_ms` is stored but not used; serial open/write errors are not handled (an exception would take down the controller manager). |
| High | `controllers.yaml` has `reference_timeout: 2.0` s (the simulation formation uses 0.5 s). |
| Medium | The I2C multiplexer address and channel are hard-coded (0x70, 0). |
| Medium | Controller odometry integrates the rear axle but is published as `base_footprint` (0.13 m offset). |

## 2. Gap analysis

| Item | Simulated | Required for hardware | State |
|---|---|---|---|
| Onboard computer ×7 | one PC | e.g. Raspberry Pi 4/5 8 GB for followers; x86 or Jetson-class for the leader (SLAM + Nav2) | not selected/tested |
| Drive + steering | gz_ros2_control | namespaced multi-robot version of the plugin, MCU watchdog, zero-on-fault | single robot only |
| Wheel encoders / IMU | Gazebo | calibration per robot; `robot_localization` EKF | partial (plugin reads them) |
| LiDAR (leader) | gpu_lidar | RPLidar via `sllidar_ros2`, extrinsics, freshness monitor (implemented) | NOT TESTED |
| Ultrasonic 3 front + 5 rear per robot (56) | ray cones; **rear cones derived from one ideal beam** | drivers publishing `sensor_msgs/Range` with real measurement stamps, trigger scheduling to avoid cross-talk, self-detection checks | **no driver exists** |
| Absolute positioning of followers | Gazebo pose + noise (`sim_positioning`) | UWB + IMU fusion, motion capture, or per-robot LiDAR localisation in a shared map; must report validity | **no implementation** |
| Battery / BMS | none | monitor, `sensor_msgs/BatteryState`, low-battery policy | **missing** |
| Wireless | loopback | dedicated AP; measured latency, loss, roaming | NOT TESTED |
| Hardware E-stop | none | safety-rated wireless E-stop, safety relay / controller, drive STO or validated safe stop | **missing** |
| Protective sensing | ultrasonic (ideal) | safety-rated scanner or an assessed alternative; 2-D LiDAR on every robot recommended | missing |
| Independent watchdog | controller timeout (sim) | MCU-level command watchdog + hardware watchdog on the computer | missing / unknown |

## 3. Sensor suitability

| Sensor | Assessment for this swarm |
|---|---|
| 2-D LiDAR on every robot | Strongly recommended: removes ultrasonic blind wedges, enables localisation, avoidance and leader takeover. Still sees only one plane. |
| 3-D LiDAR | Leader only if overhangs/low objects matter; cost and compute high for small robots. |
| Depth camera | Useful for low obstacles and people; limited field of view, light sensitive. |
| RGB camera | Classification only; not a protective device. |
| IMU + wheel encoders | Mandatory; drift alone caused follower contact in simulation (0.25 m in 30 m). |
| UWB | Practical indoor absolute fix (typ. 0.1–0.3 m): too coarse alone for 0.46 m bumper gaps; fuse and validate. |
| GPS/RTK | Outdoors only. |
| Ultrasonic | Close-range backup only: misses soft, angled and thin objects; cross-talk between 56 transducers. |

## 4. Rear protection — limits that remain

* Five simulated rear cones; the ideal-geometry check stops before 1.5 cm posts across the swept footprint,
  but real ultrasonic acoustics are not modelled.
* Layouts with only three parallel rear sensors miss posts beside the body in turns (unit test).
* All rear sensors reporting plausible-but-wrong "clear" readings cannot be detected.
* **Front** sensors (3) have not been put through the same coverage standard and have blind wedges.
* Sensor heights see only objects crossing about 0.09 m.

## 5. Safety standards

No compliance with ISO 3691-4, ISO 13849, IEC 61508 or any machinery directive is claimed or assessed.
A qualified risk assessment is required before operating near people. The ROS software stop is not an
emergency stop.

## 6. Required order of work before any swarm motion

1. Hardware E-stop and motor-drive stop function; MCU watchdog; fix plugin defects of section 1.
2. One robot on blocks (wheels off the ground): command path, watchdogs, E-stop, odometry signs.
3. Ultrasonic drivers and per-sensor acceptance tests with real targets; measure stopping distances; re-derive `ultrasonic.yaml`.
4. Follower positioning source with measured accuracy and failure behaviour.
5. Namespaced multi-robot bring-up, time sync, SROS 2, network measurements.
6. Two robots, low speed, fenced area, a person holding the hardware E-stop. Then three, then seven.
7. Independent safety assessment before supervised operation.
