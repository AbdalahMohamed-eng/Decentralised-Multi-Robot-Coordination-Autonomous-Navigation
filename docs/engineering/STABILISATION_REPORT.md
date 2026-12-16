# LangRobot — stabilisation phase: final report (2026-12-03)

Branch `feature/langrobot-formation`; **nothing committed or pushed**. All evidence is under
`~/ackermann_ws/validation_logs/20261203/`. Details: STABILISATION_BASELINE.md, BUG_AUDIT.md,
ARCHITECTURE_AUDIT.md, PERFORMANCE_AUDIT.md, TEST_RESULTS.md, REMAINING_ISSUES.md (all in `docs/engineering/`).
Gazebo results are simulation evidence only. They are not evidence of physical safety, and the software E-stop is
not a safety-rated function.

Status words: **PASS** verified · **FAIL** tested and failed · **BLOCKED** could not be executed · **NOT TESTED** ·
**DEFERRED** intentionally postponed.

## 1. Executive summary

The swarm's safety behaviour in simulation is now consistent. Stops, E-stop, heartbeat loss, follower faults and
leader faults all end in a held, motionless swarm. Nothing restarts without an explicit operator action, and no
collision occurred in any of the 60 judged Gazebo runs.

* **Defects:** 29 recorded (B-01 … B-29).
  * Fixed and verified in Gazebo: 14.
  * Fixed, partly verified in Gazebo: 1 (B-24).
  * Fixed, unit evidence only: 1 (B-12).
  * Fixed, compile evidence only: 1 (B-14, hardware plugin, not run on hardware).
  * Tooling: 4, all PASS (B-17 verified in `G14_demo_nav`).
  * Performance: 1 (B-20).
  * Deferred: 3 (B-13, B-21 hardware proposal, B-22).
  * Open: 4. Three need your decision (B-18, B-28, B-29); B-27 is a third-party start-up race.
* **Two functional gaps remain:**
  * Formation *changes* are refused in practice (B-29). The approved option (a) is applied but not sufficient: most unknown corridor cells are thin streaks between LiDAR rays, not single holes. A further option needs your decision.
  * The leader does not recover by itself after its SLAM or computer freezes (B-28). The swarm stays safely held.
* **Ready for the next phase, with conditions:** the four owner decisions in §15.

## 2. Initial system condition (baseline, before any fix)

From STABILISATION_BASELINE.md:
* 49 packages built; 89 offline tests passed (later 177 with the merged formation work).
* RTF 0.21 in the headless seven-robot simulation.
* Measured in Gazebo:
  * Reversing with no rear sensing (follower drove into a box).
  * No E-stop, heartbeat or latched stop.
  * The leader drove on when followers stopped (~5 m) or lost its data (2.9 m).
  * Silent teammates were dropped from the gap check.
  * The scan filter withheld every scan (SLAM starved).
  * A restarted follower drove without checks.
  * Localisation jumps were accepted.
* Uncommitted work was large and exists only in the working tree.

## 3. Bugs discovered

29 defects, details in BUG_AUDIT.md.

| Severity | IDs |
|---|---|
| P0 | B-01 reverse, B-02 no E-stop, B-09 goal executed after E-stop, B-14 hardware stop (hardware), B-18 command ownership (sim), B-23 automatic restart after stop |
| P1 | B-03, B-04, B-05, B-06, B-07, B-08, B-10, B-11, B-12, B-21 (hardware), B-24, B-25 leader identity, B-28 leader recovery, B-29 formation corridor |
| P2 | B-15, B-16, B-17, B-20, B-26, B-27 |
| P3 | B-13, B-19, B-22 |

## 4. Bugs fixed

| Status | IDs |
|---|---|
| Fixed, Gazebo **PASS** | B-01, B-02, B-03, B-04, B-06, B-07, B-09, B-10, B-11 (column), B-23, B-25, B-26, plus B-05 and B-08 (next row) |
| Fixed, Gazebo PASS of the part that could run | B-24 (corridor no longer starts under the robot; changes still refused by B-29) |
| Fixed, unit PASS, Gazebo via follower-fault runs | B-05 (`G10_f_*` 9/9, `G13_f_degraded`), B-08 (`G9_silent_localisation`) |
| Fixed, unit PASS only | B-12 |
| Fixed, compile only | B-14: **NOT TESTED** on hardware |
| Tooling fixed | B-15, B-16, B-17, B-19 (PASS; B-17 in `G14_demo_nav`) |
| Performance | B-20: RTF 0.192 → 0.268 (PASS, §7) |
| **DEFERRED** | B-13 (metric only), B-21 (hardware timeout, approval), B-22 (cosmetic) |
| **OPEN** | B-18 (SROS 2 in Gazebo, approval), B-27 (third-party start-up race), B-28 (recovery, approval), B-29 (corridor check: option (a) applied, not sufficient; next option deferred by you on 2026-12-04) |

The last cycle fixed B-25 and B-26, and the B-23 fix is now verified in Gazebo:
* **B-25:** the fleet monitor accepts leader state only from the registered leader id.
* **B-26:** a leader without a pose keeps its heartbeat and reports NOT_LOCALIZED.

## 5. Files changed (this phase)

Product code:
* `fleet_monitor.py`, `fleet_logic.py`: B-02, B-05 … B-09, B-23, B-25
* `leader_state_publisher.py`: B-08, B-26
* `formation_manager.py`, `formation_logic.py`: B-12, B-24, B-29 option (a)
* `ultrasonic_logic.py`, `ultrasonic_sim_adapter.py`, `ultrasonic.xacro`: B-01, B-20
* `multi_robot_assembly.py`: B-19
* `formation_sim.launch.py`: B-12, B-20
* `ackermann_system.cpp`, `ackermann_system.hpp`: B-14
* `scripts/demo.sh`: B-15, B-16, B-17

Tests: `test_mission_node.py`, `test_formations.py`, `test_ultrasonic.py`, `test_recovery.py`, `test_leader_election.py`.

Harness (`langrobot_bringup/scripts/validation/`): `probe.py`, `probe_safety.py`, `probe_formation.py`,
`probe_multiform.py`, `cpu_profile.py`.

Earlier work the same day (still uncommitted): `teammate_scan_filter.py` (B-04, B-10), `follower_controller.py`
(B-03, B-08), `swarm_mission.py` (B-11), `ultrasonic_safety.py` (B-01, B-02).

Backups of every pre-fix version: `validation_logs/20261203/*.before_*`. The working tree is otherwise untouched; there was no reset, stash or clean.

## 6. Architecture improvements

From ARCHITECTURE_AUDIT.md:
* **Single owner of the drive reference:** the supervisor.
* **Safety authority:** the fleet monitor is the only one, with a latched stop, coded resume and epochs.
* **Identity:** checked for every robot, including the leader (A13).
* **Formation manager:** starts from the launched layout instead of an assumed column (A1).
* **Harness and demo:** share one simulation lock (A11).
* **No new nodes.**

Open architectural decisions:
* SROS 2 in Gazebo (A5)
* Localisation watchdog (A14)
* Corridor-check policy (A15)
* Mission-node split / typed operator interface (A2/A3, technical debt)

## 7. Performance improvements (measured)

| | Before | After |
|---|---|---|
| Real-time factor | 0.192 | **0.268** (+40 %) |
| `ultrasonic_sim_adapter` CPU | 44.5 % | 31.4 % |
| Render cameras | 29 | 15 |

Protection after the change is unchanged: 7/7 front stops without contact, clearances within ±2 cm, reverse suite PASS.
Not optimised: Python node CPU (no node limits the simulation). The remaining render cost needs a GPU or a non-rendering range model (next phase).

## 8. Build results

**PASS**:
* Full workspace: 49 packages.
* Every changed package rebuilt after each fix (`01_build.log` … `28_build_B24.log`).
* B-25 / B-26 are Python files on a symlink install, so they need no rebuild.

## 9. Unit test results

**PASS**:
* `langrobot_formation`: 185 passed, 0 failed (baseline 89).
* flake8 clean (F, E7, E306).
* cppcheck clean on the hardware plugin.

## 10. Integration test results

| Test | Status |
|---|---|
| SROS 2 ownership policy outside Gazebo (`S01`, 15/15) | PASS |
| SROS 2 inside Gazebo | **NOT TESTED** (needs approval, R-1) |
| Operator interfaces (`/langrobot/estop`, `operator_command`, `mission_command`, `set_formation`) | PASS: the harness drives every stop / resume / formation command through them. The CLI programs themselves (`fleet_cli`, `mission_cli`, `formation_cli`) have no recorded test: **NOT TESTED** |

## 11. Gazebo results

There are 105 run folders. The detailed tables are in TEST_RESULTS.md.
* 64 runs were judged against a criterion: 39 PASS, 25 FAIL. 4 of the FAILs are invalid runs (harness or environment).
* 28 were measurements.
* 13 produced no result (each reason is listed; 3 of them are diagnostics).

Latest valid status per behaviour:

| Behaviour | Status |
|---|---|
| Reverse protection, front obstacle stops | PASS |
| Navigation baseline and curves | PASS |
| Autonomous exploration (rooms) | PASS |
| Two-teams assembly (warehouse) | PASS |
| Follower faults: wait / hold / re-form (10 cases) | PASS |
| Leader faults: swarm held, no takeover, leader returns, operator `regoal` (lidar, motor) | PASS |
| Leader crash | FAIL, by the strict "all still" criterion only: followers settled ≤ 1.3 cm at ≤ 0.077 m/s after the authorised resume (R-14). All safety checks passed |
| Leader localisation freeze, leader computer freeze | FAIL (recovery, B-28). Safety part PASS |
| Formation-change command validation and rejection | PASS |
| Formation-change execution | **FAIL** (B-29; option (a) applied, still refused in `G14_form_*`) |
| Formation change + E-stop | **BLOCKED** (the change is refused by B-29); E-stop / reset / resume part PASS (`G14_form_estop`) |
| Warehouse navigation demo after B-17 | PASS for navigation, stops and faults (`G14_demo_nav`); run verdict FAIL on 4 mm settling (R-14) and a harness goal inside the column |

## 12. Safety verification results (simulation only)

| Requirement | Status | Evidence |
|---|---|---|
| Supervisor keeps final authority over its robot | PASS | single writer of `cmd_vel_stamped` in the normal path; all stop tests |
| E-stop latched, explicit reset + coded resume | PASS | `G9_estop_*` |
| New goal while stopped not executed | PASS | `G3_estop_fault`, `G9_estop_fault` |
| No automatic restart after a stop | PASS | `G13_leader_*` |
| Sensor failure → stop / reverse refused | PASS | `G1_reverse_faults`, `G13_leader_lidar` |
| Communication / heartbeat loss → hold | PASS | `G3_silent_*`, `G9_silent_*`, `G10_leader_wifi` |
| Robot restart → RECOVERING, checks before driving | PASS | `G3_estop_restart`; `G13_form_estop` (reset refused while a robot lacked health) |
| Unauthorised command publisher | **FAIL** in Gazebo: detected and held, but a bypass moves a robot ~0.12 m first (B-18; SROS 2 fix tested outside Gazebo only) | `G3_estop_fault`, `S01` |
| Leader impersonation | PASS | `G13_leader_*` |
| Physical E-stop, hardware stop paths | **NOT TESTED** | — |

## 13. Remaining issues

See REMAINING_ISSUES.md (R-1 … R-18). Each item is classified as a defect, limitation, technical debt, proposal or next-phase feature.

| Class | Items |
|---|---|
| Defects | B-29 corridor unknown streaks (R-18), B-28 leader recovery (R-2), B-27 start-up race (R-10), B-13 metric (R-12) |
| Proposals needing your approval | SROS 2 in Gazebo (R-1), hardware command timeout 0.5 s (R-3), next corridor-check option (B-29: (d) live-scan check recommended), localisation watchdog (B-28), no-echo LiDAR handling (R-5) |
| Next phase | follower takeover (R-7), side-lane formations (R-6), real positioning (R-9) |
| Technical debt | R-13, R-15, R-16, R-17 |

## 14. Risks and limitations

* **Nothing has run on physical hardware.**
  * Hardware stop paths: compile only.
  * Reference timeout: still 2 s on the physical robot (R-3).
* **Command ownership is not enforced in Gazebo** without SROS 2.
* **A frozen leader localisation needs a manual restart.**
* **Formation changes:**
  * Refused in practice (B-29), also after option (a).
  * Also refused in open aisles without LiDAR echo (R-5).
* **Start-up race:** 4 of 100 runs lost; it can also affect a live demo start, in which case relaunch.
* **RTF 0.27:** long tests are slow (wall time ≈ 3.7 × sim time).
* **All of today's work is uncommitted** (risk of loss; large review diff).

## 15. Readiness assessment for the next development phase

**Conditionally ready.** The safety core is consistent and regression-tested in simulation: authority, stop and resume, fault handling, and identity. Before building on it, decide:
1. **B-29 corridor policy.** Option (a) is applied but not sufficient. Recommended next: (d) accept unknown corridor cells only where the leader's current LiDAR scan shows the corridor clear (occupied map cells and no-echo beams still refuse). Deferred by you on 2026-12-04; until then formation changes cannot be demonstrated.
2. **SROS 2 in the Gazebo launch** (B-18 / R-1).
3. **Leader localisation recovery** (B-28): watchdog or operator procedure.
4. **Physical robots:** reference timeout 0.5 s (R-3) and a bench test of B-14 before any hardware motion.

After approval, each change will get regression tests and a Gazebo re-run (`regress.sh`) before you review the commit.
