# LangRobot — remaining issues after the stabilisation phase

Every item is classified as **defect** (wrong behaviour, should be fixed), **limitation** (behaves as designed, but
restricts use), **technical debt**, **proposal needing approval** (changes architecture, configuration of physical
robots, or adds a capability), or **next-phase feature**. "Gazebo" evidence is simulation evidence only; none of this
is evidence of physical safety, and the software E-stop is not a safety-rated function.

## 1. Open safety-relevant items

| # | Item | Class | Sev | Evidence | What is needed | Owner decision |
|---|---|---|---|---|---|---|
| R-1 | Drive-reference ownership is not enforced inside Gazebo: any node on the domain can publish `/<ns>/cmd_vel_stamped` (B-18). The fleet monitor detects a foreign publisher and holds the swarm, but a bypass can move a robot ~0.12 m before the hold | proposal needing approval | P0 (sim) | `G3_estop_fault`; SROS 2 policy `S01_drive_ownership` 15/15 outside Gazebo | run the Gazebo launch with the SROS 2 keystore (every participant enclaved; controller enclave the only writer) | **yes** (architecture / launch change) |
| R-2 | Leader does not recover after its localisation (SLAM Toolbox) or its whole computer is frozen for ~10 s (B-28). Safety part PASS (swarm held, no motion, resume refused); recovery FAIL | defect (root cause not established; third-party behaviour) | P1 | `G10_leader_localisation`, `G10_leader_computer`; reproduced in `G13_leader_localisation` (now correctly reported LOCALISATION_INVALID, B-26) and `G13_leader_computer` | localisation watchdog that restarts SLAM with map serialisation, or an operator procedure "restart leader stack" | **yes** (new capability) |
| R-3 | Physical robots: hardware command timeout `reference_timeout` 2.0 s (B-21): a dead command source can move a real robot for up to 2 s | proposal needing approval | P1 (hardware) | code inspection | set 0.5 s as in the simulation; test on hardware | **yes** |
| R-4 | Hardware plugin stop-on-deactivate / stale-packet stop (B-14) is compiled only | not tested | P0 (hardware) | compile + cppcheck | bench test on a real robot with the wheels lifted | hardware access |

## 2. Functional limitations

| # | Item | Class | Evidence | Consequence / options |
|---|---|---|---|---|
| R-5 | Formation changes need the straight ahead of the leader to be **known free** in the live SLAM map. In an open aisle where the LiDAR gets no echo within range, or before the leader has moved, the corridor stays unknown and every change is refused (correct by design, B-24 note) | limitation | `G11_diag_ahead`: 17/40 beams within ±20° without echo; 1 272 free cells unchanged for 7 min at standstill | operator procedure: drive the column a few metres in a mapped area first. A scan pre-processor that marks no-echo beams free up to a bounded range would remove the limitation but could mark absorbing obstacles as free → **proposal, approval required**; not done |
| R-18 | Formation changes are refused in practice (B-29). Option (a) (accept isolated single unknown cells) was approved, applied and unit-tested, but is **not sufficient** in Gazebo: the corridor's unknown cells are mostly thin streaks between LiDAR rays (clusters of 2 to > 400 cells), not single holes. Validation and rejection of commands work; execution of a change is not demonstrated | defect, next fix needs approval | `G14_form_basic/blocked/estop`, `G14_diag_clusters` (50 unknown cells, 1 isolated, none near an obstacle) | **(d) live-scan check (recommended)**: an unknown map cell in the corridor counts as free only if the leader's *current* LiDAR scan has a return beyond the corridor on every beam that crosses it (1° beams: 3.5 cm apart at 2 m); occupied map cells and no-echo beams still refuse. **(b)** SLAM `min_pass_through: 1` (changes the leader's navigation map; expected to remove most streaks near the robot, not all). **(e)** tolerate unknown streaks ≤ 2 cells wide (not recommended: a thin obstacle can sit in a ray gap). **(c)** operator confirmation. → **deferred by the owner on 2026-12-04**; option (a) stays in place |
| R-6 | Side-lane formations (1 grid, 2 circle, 4 three-abreast) are validated and dry-run only; they cannot be executed | next-phase feature | `form_basic` dry-run results | needs side-lane perception (ultrasonics do not look sideways) |
| R-7 | Leader takeover by a follower is not supported; a failed leader → swarm SAFE_STOP until the same leader returns | next-phase feature (architecture) | `G10_leader_*` | owner approval required before any design work |
| R-8 | Two-teams assembly fits only the warehouse rendezvous, not the rooms world | limitation | earlier owner runs | documented in the formations usage guide |
| R-9 | Followers use simulated absolute positioning (`sim_positioning`) | limitation (simulation) | architecture audit A6 | real positioning is a next-phase item |

## 3. Reliability, tooling and test infrastructure

| # | Item | Class | Sev | Evidence | Note |
|---|---|---|---|---|---|
| R-10 | Simulation start-up race: controller spawner gives up after `gz_ros2_control` cannot read `robot_state_publisher` parameters (B-27) | defect (third-party start-up under load) | P2 | 4 of 100 runs (`G3_silent_localisation`, `G10_f_degraded`, `G13_form_estop`, `G13_demo_nav_0_warehouse`) | run produces no valid result and is rerun; not hidden in the statistics. It also hit the warehouse navigation demo run, so B-17 is still untested in Gazebo |
| R-11 | Real-time factor 0.27 with 7 robots on this laptop (render-bound) | limitation | P2 | PERFORMANCE_AUDIT | long runs (exploration 32 min wall); a GPU or a non-rendering range model would help (new capability) |
| R-12 | The static-contact metric uses the SLAM map and can report phantom contacts (B-13) | defect (evaluation only) | P3 | `D1` | needs Gazebo contact sensors |
| R-13 | Followers carry unused `lidar_link` / `camera_link` frames (B-22) | technical debt | P3 | TF report | cosmetic |
| R-14 | After an authorised resume, followers settle ≤ 1.3 cm onto their slots (≤ 0.074 m/s). The probes' strict "all still" criterion (< 1 cm) flags this although no command was given to the leader and nothing drove | test-criterion | — | `G10_leader_crash` | reported as measured; not counted as a violation, not hidden |

## 4. Technical debt (no defect)

| # | Item | Recommendation |
|---|---|---|
| R-15 | `swarm_mission.py` (~1 500 lines) mixes several phases | split into per-phase modules with a test plan (proposal) |
| R-16 | Two operator command styles (typed `SetFormation` vs. string commands) | typed services (proposal) |
| R-17 | Leader trajectory re-sent in full at 10 Hz | fine in simulation; revisit for Wi-Fi |

## 5. Not tested

* Anything physical: real sensors, motors, MCU link, Wi-Fi, battery, E-stop hardware — **NOT TESTED**.
* SROS 2 inside the full Gazebo system — **NOT TESTED** (R-1).
* Warehouse navigation demo after the B-17 change (`demo.sh warehouse … nav`) — **NOT TESTED** in the harness (run lost to B-27).
* Formation change interrupted by an E-stop (`form_estop`) — **NO RESULT** (B-27, and B-29 would refuse the change first).
