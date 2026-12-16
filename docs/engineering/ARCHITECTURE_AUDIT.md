# LangRobot — architecture audit

Scope: the code as it is after the stabilisation fixes. Detailed interfaces and state machines are in
`docs/architecture/LANGROBOT_REAL_WORLD_ARCHITECTURE.md`; this audit judges the design against the
responsibility boundaries requested and classifies every weakness.

## 1. Responsibility map (who owns what)

| Responsibility | Owner (single authority) | Interface |
|---|---|---|
| Hardware / simulation interface | `ackermann_hardware` plugin / `gz_ros2_control` + `ultrasonic_sim_adapter` + `sim_positioning` | ros2_control, `sensor_msgs/Range`, `map_to_odom` |
| Sensor validation | `ultrasonic_logic.SafetySupervisor` (staleness, NaN, stamps, recovery) | per-robot, inside the supervisor |
| Localisation | leader: SLAM Toolbox (`map→leader/odom`); followers: `sim_positioning` (`map→<ns>/odom`) | TF, one parent per frame (measured) |
| Navigation | leader Nav2 only | `NavigateToPose`, `/leader/goal_pose` |
| Leader trajectory | `leader_state_publisher` | `LeaderState`, `LeaderTrajectory` (robot id, stamps) |
| Follower control | `follower_controller` ×6 | nominal command only |
| Formation geometry & transitions | `formation_manager` (+ pure `formation_geometry`, `formation_logic`) | `SetFormation`, `FormationAssignment/Status` |
| Mission (assembly, goals, exploration) | `swarm_mission` | `mission_command`, `mission_phase`, `exploration_status` |
| Fleet health, E-stop authority, leadership | `fleet_monitor` (+ pure `fleet_logic`, `leader_election`) | `safety_state`, `leadership`, `fleet_status` |
| Final motor command | `ultrasonic_safety` per robot | sole publisher of `/<ns>/cmd_vel_stamped` (measured) |
| Operator | `fleet_cli`, `mission_cli`, `exploration_cli`, `formation_cli`, RViz | topics/services above |

Strengths: decision logic lives in pure, unit-tested modules (`*_logic.py`, `formation_geometry.py`,
`leader_election.py`, planners); nodes are thin. One authority per critical state; package graph acyclic;
identities only from the registry; every motion source goes through the supervisor.

## 2. Weaknesses and classification

| # | Weakness | Class | Action |
|---|---|---|---|
| A1 | Formation manager assumed a default column (B-12) | **defect** | fixed |
| A2 | `swarm_mission.py` is large (~1500 lines) and mixes assembly, verification, exploration, recovery, navigation display, operator commands and markers | technical debt | keep; split into per-phase modules only with a test plan (proposal) |
| A3 | Two operator command styles: typed `SetFormation` service vs. string `mission_command` / `operator_command` | technical debt | keep (strings pre-date this work, documented); typed services proposed |
| A4 | Leader trajectory is re-sent in full at 10 Hz | acceptable | measured cheap in simulation; revisit for Wi-Fi (QoS table in the architecture doc) |
| A5 | Drive-reference ownership is not enforced inside Gazebo | **open P0 for simulation** | SROS 2 policy exists and was tested outside Gazebo; integrating it is an architectural change (approval) |
| A6 | Followers depend on simulated absolute positioning | architectural (next phase) | documented; needs real positioning |
| A7 | Single navigator (leader); no handover | architectural (next phase) | documented; approval required |
| A8 | Assembly uses a simulation-only map built from the world file | architectural (simulation) | documented; exploration does not use it |
| A9 | Correction re-plan between neighbours rarely succeeds | technical debt | mitigated by creep correction (B-11) |
| A10 | Mission and supervisors are single-threaded Python nodes | acceptable | no measured latency problem; supervisor reacts within one 20 Hz cycle (E-stop zero command 0.0 s after the request in `G3_estop_nav`) |
| A11 | Validation harness and demo shared no lock (B-15) | **defect** | fixed |
| A12 | Hardware plugin had no stop on deactivate / stale feedback (B-14) | **defect** | fixed (compile only) |
| A13 | The fleet monitor trusted the robot id only for followers; any sender could act as the leader (B-25) | **defect** | fixed (identity check), verified in Gazebo |
| A14 | No component restarts a stalled localisation; a frozen leader SLAM leaves the swarm held until a manual restart (B-28) | architectural gap | safe (held); a watchdog / relaunch is a new capability (approval) |
| A15 | The formation manager's corridor check needs every 5 cm cell of the corridor known free; SLAM maps contain isolated unobserved cells, so changes are practically always refused (B-29) | **defect** (design of a collision-relevant check) | not changed: every fix relaxes a collision check (approval) |

## 3. Checks against the requested principles

* **No circular dependencies**: package graph verified (STABILISATION_BASELINE §2).
* **No duplicated business logic**: stopping distance, cone geometry and slot geometry exist once each;
  `virtual_ranges` (vectorised) is tested against `virtual_range`.
* **Configuration-driven**: safety distances (`ultrasonic.yaml`), formation integrity (`formation.yaml`),
  assembly incl. creep limits (`swarm*.yaml`), identities (`robots.yaml`).
* **Defensive programming**: every external input is checked for staleness / finiteness at the consumer
  (supervisor, follower, manager); failures stop rather than continue.
* **No unnecessary nodes**: no node was added in this phase.

## 4. Decisions waiting for the owner

1. B-21: physical-robot command timeout 2.0 s → 0.5 s.
2. A5: SROS 2 in the Gazebo launch (all participants, controller enclave).
3. A2/A3: refactor of the mission node and typed operator interfaces (next phase).
4. A14 / B-28: localisation watchdog or operator "restart leader stack" procedure.
5. A15 / B-29: option (a) (isolated unknown cells) is applied but not sufficient; next: (d) live-scan corridor check (recommended), (b) SLAM `min_pass_through: 1`, or (c) operator confirmation (REMAINING_ISSUES R-18).
6. R-5: whether LiDAR beams without an echo may mark free space (scan pre-processor).
