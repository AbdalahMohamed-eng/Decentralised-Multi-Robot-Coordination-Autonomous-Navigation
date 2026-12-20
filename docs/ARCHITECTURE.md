# LangRobot architecture

Scope: the implementation on branch `feature/formation-assembly`. All behaviour described here has been
exercised in **Gazebo simulation only** (labels: [EVALUATION.md](EVALUATION.md#evidence-labels)). Deeper
per-topic documents are linked at the end of each section.

## 1. Layers and responsibilities

```
 L3  Mission / coordination   swarm_mission, formation_manager, fleet_monitor      (centralised)
 L2  Planning                 formation_catalog → feasibility → assignment → Hybrid A* → schedule
 L1  Per-robot autonomy       leader: SLAM Toolbox + Nav2        follower: trail tracking
 L0  Safety and drive         ultrasonic_safety supervisor → ackermann_steering_controller → Gazebo
```

Design rules that the code follows:

- ROS-free logic lives in pure Python modules with unit tests; ROS nodes are thin wrappers
  (`formation_logic`, `fleet_logic`, `mission_logic`, `ultrasonic_logic`, `trajectory`, `leader_election`).
- Every robot has a permanent ID in `langrobot_bringup/config/robots.yaml` (1 = `/leader`, 2 to 7 =
  `/follower_1` to `/follower_6`). IDs come from the registry, never from list order or colour.
- Per-robot namespace and TF prefix (`follower_3/base_footprint`); relative topic names; one global `/tf`
  tree rooted at `map`.
- The vendor `ackermann_*` packages and upstream Nav2 / `sllidar_ros2` are not edited. Their YAML is rewritten
  at launch time (`config_gen.py`), so nothing third-party is forked.

## 2. Nodes

| Node | Count | Role |
|---|---|---|
| `leader_state_publisher` | 1 | Publishes `LeaderState` (20 Hz) and `LeaderTrajectory` (10 Hz, the leader's driven path with absolute arc length) |
| `follower_controller` | 6 | Tracks a slot `path_offset` metres of arc length behind the leader on the driven path; stops on stale leader data |
| `ultrasonic_safety` | 7 | Per-robot supervisor between the nominal command and the drive controller |
| `ultrasonic_sim_adapter` | sim | Turns Gazebo ranges into 3 front and 5 rear ultrasonic `Range` topics per robot |
| `sim_positioning` | sim | Ground truth plus seeded Gaussian noise, low-pass filtered, published as `map→odom` per follower |
| `teammate_scan_filter` | 1 | Masks follower footprints out of the leader's LiDAR before SLAM; publishes them as a teammate cloud for the costmaps |
| `swarm_mission` | 1 | Assembly coordinator: collects start poses, plans in a background thread, tracks the schedule, freezes on faults |
| `formation_manager` | 1 | Formation requests, transitions between shapes |
| `fleet_monitor` | 1 | Fleet health, safety authority (E-stop state), coordinator heartbeat, leadership lease, formation integrity |
| `formation_visualizer`, `metrics_logger`, `goal_sender`, `fleet_cli`, `formation_cli`, `mission_cli` | | RViz markers, ground-truth metrics, operator tools |
| Per leader (third party) | | SLAM Toolbox, Nav2 (SmacPlannerHybrid, MPPI with Ackermann motion model, custom BT) |
| Per robot (third party) | | `robot_state_publisher`, `controller_manager` with `ackermann_steering_controller` and `joint_state_broadcaster` |

## 3. Interfaces

| Topic or service | Type | Producer → consumer |
|---|---|---|
| `/langrobot/leader_state` | `LeaderState` | leader → followers, monitor |
| `/langrobot/leader_trajectory` | `LeaderTrajectory` | leader → followers |
| `/langrobot/follower_states` | `FollowerState` | followers → all (gap check, monitor) |
| `/<ns>/cmd_vel_nominal` | `TwistStamped` | Nav2 / follower controller / mission → supervisor |
| `/<ns>/cmd_vel_stamped` | `TwistStamped` | **supervisor only** → `ackermann_steering_controller` |
| `/<ns>/safety_status` | `SafetyStatus` | supervisor → monitor, mission, RViz |
| `/<ns>/ultrasonic/<name>` | `sensor_msgs/Range` | driver → supervisor |
| `/langrobot/safety_state`, `/leader_wait`, `/leadership`, `/fleet_status`, `/fleet_events` | `String` | monitor → supervisors, followers, operator |
| `/langrobot/operator_command`, `/langrobot/estop` | `String`, `Bool` | operator → monitor, supervisors |
| `/langrobot/coordinator_heartbeat`, `/mission_phase`, `/formation_activation` | `String` | mission → all |
| `/leader/navigate_to_pose`, `/leader/compute_path_to_pose` | Nav2 actions | operator / goal sender → Nav2 |

Message definitions are in `langrobot_msgs/msg` and `srv`. Stale-data checks compare header stamps, so clock
offset between machines must stay well below the 50 ms scale in a real deployment (design note in
[architecture/LANGROBOT_REAL_WORLD_ARCHITECTURE.md](architecture/LANGROBOT_REAL_WORLD_ARCHITECTURE.md)).

### Command path

```
 Nav2 → velocity_smoother → twist_stamper ─┐
 follower_controller ──────────────────────┼→ /<ns>/cmd_vel_nominal → ultrasonic_safety → /<ns>/cmd_vel_stamped → ackermann_steering_controller
 swarm_mission (assembly, column backup) ──┘                          ▲ ultrasonics, odometry; leader: LiDAR freshness     (0.5 s reference watchdog)
                         /langrobot/estop, safety_state heartbeat ────┘
```

Nothing in ROS prevents another node from publishing on `cmd_vel_stamped`; the fleet monitor only detects it.
A real deployment needs SROS 2 access control, a private controller topic and a hardware stop
([hardware/LANGROBOT_REAL_ROBOT_READINESS.md](hardware/LANGROBOT_REAL_ROBOT_READINESS.md)).

## 4. What is and is not decentralised

| Question | Answer |
|---|---|
| Who runs the mission? | One `swarm_mission` and one `fleet_monitor`, on one machine in simulation. Centralised. |
| Is the leader the coordinator? | No. Coordinator identity (monitor instance) and navigation leader (robot ID in the lease) are separate. |
| Independent navigation per robot? | No. Followers only track the leader's driven path. |
| Independent obstacle detection? | Yes for stopping (ultrasonics). No independent detour planning. |
| Stop without the coordinator? | Yes. Heartbeat loss latches a local stop in every supervisor. |
| Replacement leader? | Selection logic exists; handover is unsupported, because only robot 1 has LiDAR, SLAM and Nav2. The outcome is SAFE_STOP. |
| Reorganise around a dead robot? | No. The swarm holds. Slot reassignment is not implemented. |
| Single points of failure | Leader (LiDAR, SLAM, Nav2), fleet monitor (fails safe: all stop), network (fails safe), positioning source. |

This is the main gap against the project vision of decentralised cooperative exploration; closing it is the
core research contribution still ahead (see [README](../README.md#roadmap)).

## 5. Follower tracking

Follower `k` holds a slot at arc length `k · spacing` behind the leader **along the leader's driven
trajectory**, not along Nav2's plan (the plan lies ahead of the leader). The trajectory is the reference, so a
follower drives through space the leader has already cleared. The controller:

- takes pose from wheel odometry plus a `map→odom` correction (`localization:=external`, the default, from
  `sim_positioning`; `odom` mode drifts and was shown unsafe on long runs, finding f3);
- compensates the 0.13 m offset between the rear axle the controller integrates and the published
  `base_footprint` (`odom_reference_offset`);
- commands zero speed when leader data is older than `stale_timeout` (0.5 s) and refuses `map→odom`
  corrections that jump more than `max_correction_jump`;
- widens its gap check by 0.3 m for teammates that went silent (`stale_peer_after`, `stale_peer_margin`).

Kinematic limits used throughout: wheelbase 0.23529 m, steering ±0.3733 rad (21.4°), so the minimum turning
radius is about 0.60 m; speed ≤ 0.5 m/s.

## 6. Assembly planner (scattered start → formation)

```
 layout (1..5)  →  formation_catalog.build        shape: slots relative to the leader, drivable flag
                →  formation_feasibility.slot_problems   slot clearance to the prior map (INFEASIBLE + reason)
                →  assign_squared                 Hungarian assignment on geodesic cost, leader → slot 0
                →  multi_robot_assembly.plan_paths   Hybrid A*, Ackermann arcs, forward and reverse
                →  schedule                        prioritised space-time reservation, smallest start delay
                                                   (0.5 s steps) keeping every disc pair ≥ reserve distance
                →  verify_footprints               chassis rectangles against robots and obstacles
                →  swarm_mission.ScheduledTracker  per-robot tracking against a common schedule clock
                →  HoldTracker                     all robots within 0.15 m (yaw 0.25 / 0.6 rad) for 10 s, ground truth
```

Planner input is robustified because a single noisy snapshot changed the discrete search: the mission averages
10 readings per robot over 1 s (median x/y, circular-mean yaw), plans twice from independent halves and uses
the shorter feasible plan. Design decisions B1 to B7, including the rejected planning margin, are in
[formation/DESIGN.md](formation/DESIGN.md); a file:line code review (findings a to q) is in
[formation/CODE_REVIEW.md](formation/CODE_REVIEW.md).

## 7. Safety layer

Per-robot supervisor states (evaluated at 20 Hz and on every command): `CLEAR`, `OBSTACLE_DETECTED`,
`SLOWING_DOWN`, `EMERGENCY_STOP` (latched per direction), `SENSOR_FAILURE` (fail-safe stop; 8 consecutive good
readings to leave), `REMOTE_STOP`.

Software E-stop: `SafetyAuthority` in the fleet monitor (`RUN → ESTOP → HELD`) and a `StopGate` in each
supervisor (`waiting → OPEN → LATCHED`; a latched gate reopens only on `RUN` with a higher resume counter from
the same authority instance). Reset and resume are refused while any robot is silent, unlocalised, faulted or
moving. **This is a software stop, not a safety-rated emergency stop.**

Fleet health per robot: `HEALTHY`, `DEGRADED`, `COMMUNICATION_LOST`, `LOCALISATION_INVALID`,
`SENSOR_FAILURE`, `MOTOR_FAILURE`, `EMERGENCY_STOPPED`, `RECOVERING`. A silent robot is never removed: its last
pose is kept and marked stale with an uncertainty of about 0.32 m (0.05 m + 0.45 m/s × 0.6 s).

Formation integrity: `INTACT → WAITING → REFORMING → INTACT`, escalating to a latched `HOLD` after 20 s of a
waiting episode or 60 s of reforming.

Leadership: one authority publishes `epoch | instance | leader_id | state`; followers hold a 0.6 s lease and
accept leader data only from the authorised robot ID and current epoch.

Known safety gaps from the stabilisation baseline (2026-12-03) are tracked in
[validation/LANGROBOT_BASELINE_RESULTS.md](validation/LANGROBOT_BASELINE_RESULTS.md) and
[engineering/REMAINING_ISSUES.md](engineering/REMAINING_ISSUES.md); no rear sensors means a reverse command is
not monitored, and a restarted follower controller could drive without verification at the time of that run.

## 8. Reproducibility

Every assembly run writes `request.json` (request, code commit, dirty files, code SHA-256, offline plan),
`planned.json` and a session folder with `manifest.json`, `result.json`, logs and Gazebo/RViz screenshots.
Provenance is recorded before launch. Positioning noise is seeded, but Gazebo timing still decides which sample
is current, so two runs with one seed are not bit-identical.

## 9. Related documents

[formation/README.md](formation/README.md) (run and parameters) ·
[formations/FORMATION_CATALOG.md](formations/FORMATION_CATALOG.md) ·
[formations/FORMATION_TRANSITIONS.md](formations/FORMATION_TRANSITIONS.md) ·
[architecture/LANGROBOT_DRIVE_COMMAND_OWNERSHIP.md](architecture/LANGROBOT_DRIVE_COMMAND_OWNERSHIP.md) ·
[architecture/LANGROBOT_REAL_WORLD_ARCHITECTURE.md](architecture/LANGROBOT_REAL_WORLD_ARCHITECTURE.md) ·
[research/RELATED_WORK.md](research/RELATED_WORK.md)
