# Drive-command ownership

2026-12-03. Evidence: `validation_logs/20261203/S01_drive_ownership/result.json` and `sros_*.log`
(ROS-level test with the real `ultrasonic_safety` node and the real final topic name, no Gazebo).

## The gap

`/<ns>/cmd_vel_stamped` is the drive controller's reference. In plain ROS 2 any process in the same DDS
domain can publish on it. In Gazebo (runs G1/G2/G3 `estop_fault`) a probe publishing there moved
follower_6 0.12–0.15 m **during a latched E-stop**. The fleet monitor detects such a publisher within
0.5 s and holds the swarm, but detection cannot undo the motion. Renaming or hiding the topic changes
nothing: discovery lists every topic.

## What enforces ownership: SROS 2 (DDS Security, Fast DDS 2.6 in Humble)

`langrobot_bringup/scripts/security/`:

| File | Purpose |
|---|---|
| `drive_policy.py` | writes the access-control policy |
| `make_keystore.sh <dir> [robots]` | keystore + per-enclave certificates and signed permissions (refuses a path inside the repository) |
| `test_drive_ownership.py <out.json>` | the test below |

Enclaves: `/langrobot/supervisor/<ns>` is the only identity allowed to publish `/<ns>/cmd_vel_stamped`;
`/langrobot/drive` (controller) may subscribe to it; `/langrobot/general` (Nav2, followers, assembly,
formation manager, operator tools) may use every other topic, but publishing the drive references is
explicitly denied. All participants run with `ROS_SECURITY_ENABLE=true`, `ROS_SECURITY_STRATEGY=Enforce`.

| ID | Case | Expected | Result |
|---|---|---|---|
| S0 | control run **without** security | rogue reaches the drive (reproduces the gap) | reproduced: 100 rogue messages |
| S1 | authorised supervisor commands | delivered | PASS (60/60) |
| S2 | rogue without credentials | nothing delivered | PASS (0) |
| S3 | rogue with a valid identity of the general enclave | refused | PASS: the publisher cannot even be created |
| S4 | rogue with certificates of another authority | rejected | PASS (0) |
| S5 | E-stop with rogues active | zero commands only | PASS (160/160 zero) |
| S6 | supervisor crash | no reference at all (the controller's reference timeout stops the drive) | PASS (0 messages) |
| S7 | supervisor restart during E-stop | stays zero | PASS |
| S8 | reset without resume | stays zero | PASS |
| S9 | explicit resume | commands again | PASS |
| S10 | network partition (heartbeat lost) | zero | PASS |
| S11 | reconnection without operator | stays zero | PASS |
| S12 | reconnection after operator resume | commands again | PASS |
| S13 | duplicate supervisor with the **valid** identity | both delivered — DDS cannot distinguish them | LIMITATION confirmed |
| S14 | stolen supervisor private key | accepted — keys must be protected by the OS | LIMITATION confirmed |

The test used a subscriber in place of `ackermann_steering_controller`, so S6 relies on the controller's
reference timeout (0.5 s in the formation simulation, **2.0 s** in the single-robot `controllers.yaml`).

## Status and limits

* **Not integrated in the Gazebo launch.** `gz_ros2_control` runs inside the Gazebo process; giving it its
  own enclave and securing all ~90 simulation participants is open work. The Gazebo regression therefore
  still runs without security and the bypass remains possible there.
* Security only helps if each robot's supervisor key is readable only by that robot's supervisor account,
  keys never leave the robot, and every participant enforces security (no permissive strategy).
* Freshness: the supervisor forwards a nominal command only if it is younger than 0.25 s and never replays a
  command received while stopped. The controller does not check message age beyond its reference timeout.
* A duplicate process holding the real supervisor identity is detected by the fleet monitor's duplicate-node
  check, not prevented.

## Required for physical robots (independent of any software)

The software E-stop and SROS 2 are **not** safety functions. Each robot needs: a safety-rated wireless
E-stop receiver and a safety relay (or safety controller) that removes drive power through the motor
drive's STO input or an equivalently validated stop; a motor-MCU command watchdog that stops the wheels
when references stop arriving; and a risk assessment by a qualified person.
