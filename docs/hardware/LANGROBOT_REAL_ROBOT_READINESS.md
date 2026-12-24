# LangRobot — real-robot readiness

**Verdict: SIMULATION VALIDATED ONLY (partially).** Not ready for controlled hardware testing of the
swarm. No physical hardware was available or tested; every hardware row below is NOT TESTED.

## 1. What exists today for hardware

* `ackermann_hardware`: a ros2_control plugin for **one** robot: serial link to a motor MCU (36-byte
  encoder + IMU packet with checksum, ASCII wheel-speed commands), PCA9685 servo over I2C for steering,
  steering angle estimated (no sensor).
* `sllidar_ros2` driver package; single-robot launch files in `ackermann_bringup`.
* This PC has no `/dev/ttyAMA*` / `ttyUSB*` device; nothing was exercised.

### State of the hardware plugin (updated 2026-12-22, code reading and tests without a robot)

| Was | Finding (`ackermann_hardware`) | Now |
|---|---|---|
| Critical | No communication watchdog: old values were used when encoder packets stopped | FIXED in code: `write()` commands zero speed when the last valid packet is older than `timeout_ms` |
| Critical | `on_deactivate` never commanded zero wheel speed | FIXED in code |
| Critical | A serial fault (cable pulled, device missing) threw an exception and ended the controller manager, also while closing the port | FIXED 2026-12-22: reported as an error, activation refused; gtest `test_serial_comms` against a pseudo terminal, 5 tests pass |
| High | Steering write errors were ignored | FIXED 2026-12-22: zero wheel speed while the servo cannot be written |
| **Critical** | **Nothing shows that the motor MCU stops when commands stop arriving; the firmware is not in the repository** | **OPEN: check on the robot, wheels off the ground:** `python3 ackermann_hardware/tools/mcu_watchdog_check.py /dev/ttyUSB0 --wheels-off-ground` |
| High | `hardware.yaml` `timeout_ms` is 1000 ms: 0.45 m of travel at 0.45 m/s | OPEN: the same tool measures the packet rate and prints the value to set (5 packet periods) |
| High | `controllers.yaml` `reference_timeout` 2.0 s | OPEN for the single-robot launch; `mode:=robot` of langrobot_mapscale generates 0.5 s |
| Medium | I2C multiplexer address and channel hard-coded (0x70, 0) | OPEN |
| Medium | Odometry integrates the rear axle but is published as `base_footprint` (0.13 m offset) | OPEN |

None of this was tried on a robot. `mcu_watchdog_check.py` was tested against a simulated motor controller on a pseudo terminal only
(`ackermann_hardware/test/test_mcu_watchdog_check.py`, 5 tests): it turns the wheels slowly for 2 s, goes silent and times how long they keep
turning. Exit status 0 = they stopped within 0.5 s. A FAIL means: do not put this robot on the ground before the firmware has a watchdog.

### Exploration software for physical robots (2026-12-22)

`langrobot_mapscale/launch/mapscale.launch.py mode:=robot|station` (see that package's README). The launch description is unit
tested; the same nodes ran in Gazebo; **it has never run on a robot**. Before the first drive:

1. Ultrasonic sensors: `ultrasonic_serial.py` (start with `ultrasonic_port:=/dev/ttyUSB1`) reads any small board that sends the text lines
   described in `langrobot_mapscale/usonic.py`. **Without fresh lines the supervisor keeps the robot stopped**; do not switch it off. Sensors and
   board are not chosen (2026-12-22), the firmware is not written, the node was tested against a simulated board only. What the choice must meet:
   - 8 sensors per robot (3 front, 5 rear), range at least 0.03 to 2.5 m;
   - the board tells "no echo" from "sensor does not answer" (HC-SR04 type: echo line stays high until its time-out / never goes high);
   - sensors fire in 5 slots of 30 ms, one front and one rear together (`usonic.SLOTS`): one after the other takes 240 ms, too close to
     `stale_timeout` 0.3 s. Each sensor then measures every 150 ms, not every 67 ms as assumed for `latency` 0.15 s in `ultrasonic.yaml`: measure
     the real delay and raise `latency`;
   - 5 V sensors on a 3.3 V board need level conversion on the echo lines (check the data sheets).
2. A hardware emergency stop and the MCU check above.
3. `config/sensors.yaml`: pose, field of view and range of the real sensor (camera: [CAMERA.md](CAMERA.md)); `ultrasonic.yaml`: measured stopping distances.
4. Time synchronisation (chrony) between all computers, a measured network, the same `ROS_DOMAIN_ID`. CycloneDDS needs
   `MaxAutoParticipantIndex` raised, or use `RMW_IMPLEMENTATION=rmw_fastrtps_cpp` (docs/TEST_RESULTS.md 5p).
5. Start poses measured to a few centimetres and degrees: the shared map depends on them.
6. One robot, `nav_speed:=0.2`, a person at the emergency stop. Then two.

## 2. Gap analysis

| Item | Simulated | Required for hardware | State |
|---|---|---|---|
| Onboard computer ×7 | one PC | e.g. Raspberry Pi 4/5 8 GB for followers; x86 or Jetson-class for the leader (SLAM + Nav2) | not selected/tested |
| Drive + steering | gz_ros2_control | namespaced multi-robot version of the plugin, MCU watchdog, zero-on-fault | single robot only |
| Wheel encoders / IMU | Gazebo | calibration per robot; `robot_localization` EKF | partial (plugin reads them) |
| LiDAR (leader) | gpu_lidar | RPLidar via `sllidar_ros2`, extrinsics, freshness monitor (implemented) | NOT TESTED |
| Ultrasonic 3 front + 5 rear per robot (56) | ray cones; **rear cones derived from one ideal beam** | drivers publishing `sensor_msgs/Range` with real measurement stamps, trigger scheduling to avoid cross-talk, self-detection checks | driver for a serial board written, tested with a simulated board; **sensors, board and firmware missing** |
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

**The 2-D LiDAR sees one plane, 0.214 m above the floor.** In Gazebo (2026-12-22, docs/TEST_RESULTS.md 5ab, 5ad) pallets reached up to 0.15 m
further out than the crates on them, and stairs were not seen at all in their front part; the front ultrasonic sensors did not see them either.
Before a robot drives in a real hall: walk its area, close off stairs, forks and table tops, and measure how far objects stick out below
the LiDAR plane. A forward depth camera in addition to the LiDAR would see most of these; the software supports one or the other, not both.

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
