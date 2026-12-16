# LangRobot — architecture (current implementation and real-world target)

Status 2026-12-03. Everything described as *implemented* exists in this working tree and is exercised in
Gazebo only. Nothing here has run on seven physical robots.

## 1. Robot identities (permanent, `langrobot_bringup/config/robots.yaml`)

| ID | Namespace | Role | Sensors (simulated) |
|---|---|---|---|
| 1 | /leader | navigation leader | 2-D LiDAR, 3 front + 5 rear ultrasonic |
| 2–7 | /follower_1 … /follower_6 | followers | 3 front + 5 rear ultrasonic |

IDs come from the registry, never from colour or list order (unit tested). Colour is cosmetic.

## 2. Inventory

Packages: `langrobot_msgs`, `langrobot_formation`, `langrobot_bringup` (formation system);
`ackermann_description`, `ackermann_bringup`, `ackermann_simulation`, `ackermann_hardware`,
`ackermann_msgs` (single-robot base); `ackermann_agent` (disabled by a `COLCON_IGNORE`);
external: `navigation2` (built from source), `sllidar_ros2`.

Nodes (formation): `leader_state_publisher`, `follower_controller` ×6, `ultrasonic_safety` ×7,
`fleet_monitor`, `swarm_mission` (swarm mode), `teammate_scan_filter`, `formation_visualizer`,
`metrics_logger`, `goal_sender`, `fleet_cli`; simulation only: `ultrasonic_sim_adapter`,
`sim_positioning`. Third party per leader: SLAM Toolbox, Nav2 (planner, controller, smoother, behaviors,
BT navigator, waypoint follower, velocity smoother, lifecycle manager); per robot: `robot_state_publisher`,
`controller_manager` (`ackermann_steering_controller`, `joint_state_broadcaster`).

| Topic | Type | Publisher → consumers | QoS now |
|---|---|---|---|
| /langrobot/leader_state, /leader_trajectory | LeaderState, LeaderTrajectory | leader → followers, monitor | reliable, volatile, depth 10 |
| /langrobot/follower_states | FollowerState | followers → all | reliable, volatile |
| /\<ns\>/cmd_vel_nominal | TwistStamped | Nav2/stamper, follower controller, mission → supervisor | reliable |
| /\<ns\>/cmd_vel_stamped | TwistStamped | **supervisor only** → drive controller | reliable |
| /\<ns\>/safety_status | SafetyStatus | supervisor → monitor, mission, RViz | reliable |
| /\<ns\>/ultrasonic/\<name\> | sensor_msgs/Range | driver (sim adapter) → supervisor | publisher reliable, subscriber best effort |
| /langrobot/safety_state, /leader_wait, /leadership, /fleet_status, /fleet_events | String | monitor → supervisors, followers, operator | reliable (events latched) |
| /langrobot/operator_command, /langrobot/estop | String, Bool | operator → monitor, supervisors | reliable, volatile |
| /langrobot/coordinator_heartbeat, /mission_phase, /formation_activation | String | mission | phase/activation latched |
| /langrobot/\<ns\>/map_to_odom, /ground_truth | sim only | Gazebo / sim positioning | |

Actions/services used: `/leader/navigate_to_pose`, `/leader/compute_path_to_pose`,
`…/navigate_to_pose/_action/cancel_goal`, `controller_manager` services.
TF: single tree rooted at `map`; `map → <ns>/odom → <ns>/base_footprint → …`; every frame prefixed.

## 3. Command path (implemented)

```
 Nav2 ─► velocity_smoother ─► twist_stamper ─┐
 follower_controller ────────────────────────┼─► /<ns>/cmd_vel_nominal ─► ultrasonic_safety ─► /<ns>/cmd_vel_stamped ─► ackermann_controller
 swarm_mission (assembly / column backup) ───┘                              ▲  front + rear ultrasonics, odometry        (0.5 s reference watchdog)
                                                                            ▲  leader: LiDAR freshness, "wait for column"
                                          /langrobot/estop (direct) ────────┤
                                          fleet_monitor safety_state (heartbeat)
```

Nothing in ROS prevents another node from publishing on `cmd_vel_stamped`; the monitor only detects it.
Real robots need SROS 2 access control, a private controller topic, and a hardware stop.

## 4. Architecture questions (verified in code)

| Question | Answer |
|---|---|
| Central or distributed? | Centralised mission and navigation; distributed local protection (each robot's supervisor). |
| Which computer controls the mission? | Whichever runs `swarm_mission` and `fleet_monitor`. In simulation, one PC. |
| Is the leader the coordinator? | No. Coordinator identity (fleet monitor instance) and navigation leader (robot ID in the leadership lease) are separate. |
| Can a replacement leader be selected? | Selection logic exists; **handover is unsupported**: no follower has LiDAR, SLAM or Nav2. Outcome is SAFE_STOP. |
| Followers safe without the leader? | They stop (stale/unauthorised leader data, heartbeat). They cannot continue. |
| Independent navigation? | No. Followers only track the leader's driven path. |
| Independent obstacle detection? | Yes for stopping (ultrasonics). No independent detour planning. |
| Stop without the coordinator? | Yes: heartbeat loss latches a local stop. |
| Reorganise after a failure? | No. The swarm holds; slot reassignment around a dead robot is not implemented. |
| Single points of failure | leader (LiDAR/SLAM/Nav2), fleet monitor (fails safe: all stop), the network (fails safe), positioning source |

## 5. Safety supervisor state machine (per robot, evaluated at 20 Hz and on every command)

```
                    sensor stale/invalid/old stamp                 8 consecutive good readings
   CLEAR/OBSTACLE ───────────────────────────────► SENSOR_FAILURE ───────────────────────────────► (re-evaluate)
        │  free distance < stopping distance                (front: all motion; rear: reverse only; LiDAR: leader)
        ▼
   SLOWING_DOWN ─► EMERGENCY_STOP (latched per direction) ── path clear ≥ 0.5 s ──► CLEAR
   any state ── software stop gate latched ──► REMOTE_STOP (see 6)
```

## 6. Software E-stop (NOT a safety-rated emergency stop)

```
 SafetyAuthority (fleet_monitor)                      StopGate (each supervisor)
 RUN ──estop──► ESTOP ──reset <operator>──► HELD      waiting (no heartbeat yet): no motion
  │ fault ─► HELD            │                        OPEN ──estop topic / state≠RUN / heartbeat > 0.6 s──► LATCHED
  ◄──resume <operator> <code>┘                        LATCHED ──RUN with a HIGHER resume counter, same authority instance──► OPEN
 reset/resume refused while: any robot silent, unlocalised, sensor or motor fault, moving,
 not yet verified, estop input asserted, leadership not recoverable, coordinator silent.
```

The operator code is a guard against accidental resumption, not authentication. On a latched stop the
leader's goals are cancelled and the last goal is preserved; it is sent again only on `regoal`.

## 7. Fleet health state per robot (`fleet_logic.FleetHealth`)

| State | Entered when | Swarm effect |
|---|---|---|
| HEALTHY | all reports fresh and good | — |
| DEGRADED | obstacle/gap stop, lag > 1.2 m, report older than 0.3 s | formation policy (8) |
| COMMUNICATION_LOST | no state or supervisor status > 1.0 s | latched hold |
| LOCALISATION_INVALID | robot reports NOT_LOCALIZED (leader: transform older than 1 s) | latched hold |
| SENSOR_FAILURE | front ultrasonic or leader LiDAR: latched hold; rear only: reverse refused, blocks reset | |
| MOTOR_FAILURE | commanded ≥ 0.08 m/s, still for 2 s, or odometry silent; cleared only by `clear <robot>` | latched hold |
| EMERGENCY_STOPPED | software stop latched / swarm not running | stopped |
| RECOVERING | returned or newly started, until good for 2 s | blocks reset/resume |

A silent robot is never removed: its last pose is retained, marked stale, with uncertainty
0.05 m + 0.45 m/s × 0.6 s ≈ 0.32 m. Followers enlarge their gap check by 0.3 m for stale teammates; the
leader's costmap footprint of a stale teammate is enlarged likewise. SLAM scan filtering keeps masking
the last known position and never withholds scans because a follower went silent (at start-up it waits at
most 30 s for all followers).

## 8. Formation-integrity state machine

```
 INTACT ──a follower stopped / lag > 1.2 m / gap > 2.0 m for 0.5 s──► WAITING (leader waits)
 WAITING ──clear 1 s──► REFORMING (leader still waits) ──all lag ≤ 0.3 m, cross ≤ 0.25 m──► INTACT
 WAITING / REFORMING ──episode > 20 s or reforming > 60 s──► HOLD (latched, operator)
 WAITING ──only if allow_degraded, only the tail robot, after 5 s──► DEGRADED (leader continues ≤ 3 m) ──► HOLD
```
Robot failures (section 7) bypass this and hold at once. Parameters: `formation.yaml` → `fleet_monitor`.

## 9. Leadership protocol

One authority publishes `epoch | instance | leader_id | state`. Followers keep a lease (0.6 s) and
consume leader state and trajectory only from the authorised robot ID; older epochs are ignored; two
leaders in one epoch means follow nobody. On leader ineligibility the epoch increments and the
assignment is revoked at once; after 1 s the arbiter proposes an eligible robot (health, LiDAR,
navigation capability, communication; battery is not monitored). Today only robot 1 is eligible, so the
result is SAFE_STOP. The original leader returns only through an operator resume. A second authority
instance latches every robot.

## 10. Target real-world deployment (design, not implemented)

```
 Ground station: mission, fleet monitor, operator UI, RViz ── wired ── dedicated Wi-Fi 6 AP (5 GHz, own SSID/VLAN, no internet)
 Robot k (onboard computer): drivers, drive controller + watchdog, supervisor, localisation, follower or Nav2
 Independent hardware chain: wireless safety-rated E-stop transmitter ─► per-robot safety relay ─► motor drive STO
```
* Addressing: static DHCP leases; hostname = namespace; one `ROS_DOMAIN_ID` for the swarm;
  `ROS_LOCALHOST_ONLY=0`. Prefer Cyclone DDS or Fast DDS with an explicit peer list / discovery server
  rather than multicast discovery over Wi-Fi. Keep onboard high-rate topics off the air.
* Time: chrony on every robot against the ground station; stale-data checks compare stamps, so offset
  must stay well below 50 ms and be monitored.
* Security: SROS 2 enclaves; only the supervisor may publish the drive reference; only the operator
  station may publish `operator_command`.

| Data | Recommended QoS for Wi-Fi |
|---|---|
| leader state (20 Hz), follower state | best effort, depth 1, deadline 100 ms, liveliness 500 ms |
| trajectory (10 Hz, growing) | reliable, depth 1; send increments instead of the full history |
| mission commands, formation assignment, leadership | reliable, transient local, depth 1, plus periodic repetition |
| safety state heartbeat | best effort, depth 1, repeated at ≥ 10 Hz (loss must mean stop) |
| E-stop request | reliable, transient local, repeated — and never the only stop mechanism |
| sensor data | stays onboard; best effort |
| health / events | reliable, depth 10 |

The current code still uses reliable/volatile for most of these; changing QoS is open work and needs
measurement on real Wi-Fi.

## 11. Hardware abstraction

```
 mission / fleet / formation logic (pure Python modules)
              │  ROS interfaces of section 2 (unchanged)
 robot interface: cmd_vel_nominal ► supervisor ► drive reference; odom; Range ×8; scan; map→odom
              │
   Gazebo backend                                   Real backend (to be written and tested)
   gz_ros2_control, ros_gz_bridge,                  ackermann_hardware (exists for ONE robot, not namespaced for 7),
   ultrasonic_sim_adapter, sim_positioning          ultrasonic drivers, LiDAR driver, localisation, battery, E-stop I/O
```
