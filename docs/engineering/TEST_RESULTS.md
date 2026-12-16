# LangRobot — test results (stabilisation phase, 2026-12-03)

Every verdict below comes from an executed test. Evidence for each Gazebo run is in
`~/ackermann_ws/validation_logs/20261203/<run>/` (`result.json`, `probe.log`, `launch.log`, `meta.txt`); batch
logs are `<group>_batch.log` in the same folder. "Gazebo" means the headless seven-robot simulation started
through `regress.sh` / `sim_run.sh`: private network namespace, `ROS_DOMAIN_ID=42`, one simulation at a time
(lock `/tmp/langrobot_validation.lock`). **Simulation results are not evidence of physical safety, and the
software E-stop is not a safety-rated function.**

Verdicts: **PASS**, **FAIL**, **NO RESULT** (the run produced no verdict; reason given), **INVALID** (the run
cannot be counted; reason given), **MEASURE** (measurement run without a pass criterion).

## 1. Offline tests

| Test | Before | After | Evidence |
|---|---|---|---|
| `langrobot_formation` unit / node tests (pytest) | 89 passed (baseline) | **185 passed**, 0 failed (132 s, after B-29 option (a)) | `02_unit_tests_baseline.log`, `11_unit_tests_fixed.log` (120), final run after B-25/B-26 |
| flake8 (F, E7, E306) on changed Python | findings in `30_flake8_baseline.txt` | clean | B-19 |
| Hardware plugin (`ackermann_system.cpp`) | — | compiles, cppcheck clean | `24_build_B14.log`; **not run on hardware** |
| SROS 2 command ownership (`S01_drive_ownership`, outside Gazebo) | — | 15/15 checks as expected | `S01_drive_ownership/`; **not tested inside Gazebo** |
| Workspace build | 49 packages OK | changed packages rebuild OK | `01_build.log` … `28_build_B24.log` |

Regression tests added in this phase, each tied to a defect: B-10 `test_scan_filter_startup_with_missing_followers`,
B-12 `test_manager_starts_from_the_launched_slots_not_a_default_column`, B-23
`test_goal_interrupted_by_a_stop_is_not_restored_automatically`, B-24 corridor tests in `test_formations.py`, B-29 `test_corridor_accepts_isolated_holes_inside_observed_free_space`, `test_corridor_still_refuses_unknown_areas_obstacles_and_the_map_edge`, `test_corridor_with_the_speckle_measured_in_gazebo`,
B-25 `test_leader_state_from_another_identity_is_ignored`, B-26
`test_leader_state_reports_not_localized_when_the_pose_lookup_fails`, B-01 `test_ultrasonic.py` (40 tests).

## 2. Gazebo run inventory

105 run folders exist (104 in `20261203/`, `G14_diag_clusters` in `20261204/`; counted from the `pass` field of every `result.json`). Each is listed below under its group.

| Kind | Runs |
|---|---|
| With a pass criterion | 64: **PASS 39**, **FAIL 25** (G14: 4 FAIL) (4 of the FAILs are INVALID: `D1`, `G2_estop_fault`, `G9_f_one`, `G9_f_indefinite`, see §5) |
| Measurement (no pass criterion) | 28 (baseline, performance, bench, `S01` outside Gazebo) |
| No result | 13 (incl. `G14_diag_clusters`): start-up race B-27 3 (`G3_silent_localisation`, `G10_f_degraded`, `G13_demo_nav`); probe time-outs 4 (`B02b`, `F03`, `F04`, `G2_estop_network`); laptop suspended 1 (`G9_demo_nav`); stopped by me 1 (`G11_form_estop`); diagnostics 3 (`G11_diag_ahead`, `G13_diag_corridor`, `G14_diag_clusters`); owner's live demo log 1 (`demo_live`) |

`G13_form_estop` has a result (FAIL) but failed because of the same start-up race B-27 (4 of 100 runs affected in total).

## 3. Results by group (chronological)

### 3.1 Baseline (before any fix) — 08:20–10:00

| Run | Verdict | Finding |
|---|---|---|
| `B01_health`, `B02*_screens`, `B03_obstacles`, `B04_local_failures` | MEASURE | rates, TF, obstacle bench, local faults → STABILISATION_BASELINE.md |
| `B05_nav_baseline` | PASS | column follows the leader |
| `B05_*` fault cases (10), `B06base_*` (2) | MEASURE | baseline behaviour: B-01, B-03 … B-08 found here (BUG_AUDIT) |
| `F01_health`, `F02_health` | MEASURE | health after first fixes |
| `F03_reverse`, `F04_reverse`, `B02b_screens_swgl` | NO RESULT | probe time-out (harness development; superseded by `G1_reverse`) |

### 3.2 G1 — reverse protection and E-stop (10:09–10:36)

| Run | Verdict | Note |
|---|---|---|
| `G1_reverse` (19 cases) | PASS | no contact while reversing (B-01) |
| `G1_reverse_faults` (3 cases) | PASS | reverse refused with a failed rear sensor |
| `G1_estop_bench`, `G1_estop_nav` | PASS | |
| `G1_estop_fault` | FAIL → defects B-09, B-18 | a goal sent during the E-stop executed after resume (~1.4 m); a bypass publisher moved a robot 0.12 m |

### 3.3 G2 — first regression after fixes (10:42–10:52) — INVALID

`G2_estop_fault` FAIL and `G2_estop_network` NO RESULT: the B-04 fix introduced B-10 (`NameError` in the scan
filter → SLAM never started, `driving` false). Fixed, then G3.

### 3.4 G3 — safety regression (11:10–12:02)

| Run | Verdict |
|---|---|
| `G3_estop_fault`, `G3_estop_nav`, `G3_estop_network`, `G3_estop_restart` | PASS (4/4) |
| `G3_silent_heartbeat`, `_crash`, `_wifi`, `_multi`, `_narrow` | PASS (5/5) |
| `G3_silent_localisation` | NO RESULT (B-27 start-up race); case re-run as `G9_silent_localisation` PASS |

### 3.5 Integrated demonstration runs (13:00–14:46)

| Run | Verdict | Note |
|---|---|---|
| `D1_demo_assembly_3_warehouse` | INVALID | a second simulation (`demo.sh`) ran at the same time → B-15 |
| `D2_demo_assembly_3_warehouse` | PASS | two-teams assembly in the warehouse, no collision, min. centre distance 0.62 m |

### 3.6 Performance and bench (15:03–15:30)

`P1_rtf_default`, `P2_rtf_no_ultrasonic`, `P3_rtf_front_array`: MEASURE (RTF 0.192 → 0.268, PERFORMANCE_AUDIT).
`G8_health`, `G8_obstacles`: MEASURE (all 7 front stops without contact after the change). `G8_reverse`: PASS.

### 3.7 G9 — full regression (15:37–18:38)

| Run | Verdict | Note |
|---|---|---|
| `G9_nav_baseline`, `G9_nav_curves` | PASS | |
| `G9_estop_nav`, `_fault`, `_network` | PASS | |
| `G9_silent_heartbeat`, `G9_silent_localisation` | PASS | |
| `G9_coordinator_loss` | PASS | |
| `G9_local_failures` | MEASURE | |
| `G9_f_comm` | PASS | |
| `G9_leader_crash` | FAIL → defect **B-23** (P0) | after stop + reset + resume the swarm drove 0.79 m without any command |
| `G9_f_one`, `G9_f_indefinite` | INVALID | harness bug: far goal outside the map (`FAR_GOAL`); re-run in G10 |
| `G9_form_basic`, `_estop`, `_blocked` | FAIL → defect **B-24** | corridor check started under the robot |
| `G9_demo_nav_0_warehouse` | INVALID | laptop suspended during the run |
| `G9_demo_explore_rooms_s1` | PASS | autonomous exploration completed (570 s sim, 31 min wall), no collision |

### 3.8 G10 — after B-23 / B-24 (19:11–20:27)

| Run | Verdict | Note |
|---|---|---|
| `G10_leader_wifi` | PASS | |
| `G10_f_one`, `_two`, `_front`, `_rear`, `_indefinite`, `_delayed`, `_comm`, `_localisation`, `_goal` | PASS (9/9) | follower faults: formation waits / holds / re-forms; no collision |
| `G10_leader_crash`, `_lidar`, `_motor` | FAIL → defect **B-25** | a fabricated leader state (robot id 3) was accepted; the formation flickered WAITING and the single `regoal` was refused |
| `G10_leader_localisation`, `G10_leader_computer` | FAIL → **B-26** (misreported COMMUNICATION_LOST) and **B-28** (no recovery) | safety part held |
| `G10_f_degraded` | NO RESULT | B-27 start-up race |

In every G10 leader case: swarm HELD, every robot still, resume refused while the leader had failed, no collision.

### 3.9 G11 / G13 — after B-25 / B-26 (20:34–22:05)

`G11_form_basic` FAIL (corridor "unknown at 0.35, 0.05" → diagnostic `G11_diag_ahead`, see BUG_AUDIT B-24 note);
`G11_form_estop` stopped by me to apply the fixes (NO RESULT); `G11_diag_ahead` diagnostic.

| Run | Verdict | What it shows |
|---|---|---|
| `G13_leader_lidar` | **PASS** | B-25 and B-23 verified: impostor leader ignored (nothing moved), no motion after resume without a command, `regoal` → moves again |
| `G13_leader_motor` | **PASS** | as above |
| `G13_leader_crash` | FAIL (criterion R-14) | every safety and recovery check passed (held, impostor ignored, leader returned without takeover, `regoal` moved the swarm, leader did not move after resume). Only "all still after resume" failed: 4 followers settled 0.5–1.3 cm onto their slots at ≤ 0.077 m/s. Reported as measured, not counted as a violation |
| `G13_leader_localisation` | FAIL (B-28 recovery) | B-26 verified: leader reported **LOCALISATION_INVALID** (was COMMUNICATION_LOST). Swarm HELD, still, resume refused for 115 s sim; leader never re-localised |
| `G13_leader_computer` | FAIL (B-28 recovery) | whole leader frozen → COMMUNICATION_LOST (correct: its supervisor is silent too). Held, still, no recovery |
| `G13_f_degraded` | **PASS** | DEGRADED after a follower fell behind, HOLD at the travel limit (3.03 m), re-formed in 8.9 s, slots in order |
| `G13_form_basic` | FAIL | 4 invalid commands rejected correctly, nothing moved; the change to formation 3 was refused (corridor "unknown at 3.42, 0.15"), so the later steps had nothing to test |
| `G13_form_blocked` | FAIL | the opening command was refused (corridor unknown) so the blocked transition was never exercised; the obstacle in front of follower_3 still stopped it (WAITING → REFORMING → INTACT), no contact |
| `G13_form_estop` | NO RESULT in substance (B-27) | follower_4 controllers failed to start (`switch_controller` time-out); the monitor correctly refused every reset ("follower_4 never reported complete health") |
| `G13_demo_nav_0_warehouse` | NO RESULT (B-27) | `gz_ros2_control` could not reach `robot_state_publisher`; spawners died; B-17 remains **NOT TESTED** in Gazebo |
| `G13_diag_corridor` | diagnostic | see §4 |

### 3.10 G14 — after B-29 option (a) (approved by the owner), 2026-12-03 23:37 – 12-04 00:10

| Run | Verdict | What it shows |
|---|---|---|
| `G14_form_basic` | FAIL | validation and rejection of invalid commands PASS, nothing moved; the change to formation 3 still refused ("unknown at 3.19, −0.10", 0.9 m ahead) → option (a) is not sufficient, see §4 |
| `G14_form_blocked` | FAIL | opening command refused ("unknown at 3.58, 0.10", 1.25 m ahead); obstacle in front of follower_3 still stopped it (WAITING → REFORMING → INTACT), no contact, retry PASS |
| `G14_form_estop` | FAIL | start-up OK this time (no B-27). Change refused by the corridor (so it was never interrupted); E-stop: all still, command while stopped refused, reset + resume: nothing moved |
| `G14_demo_nav_0_warehouse` | FAIL (2 criteria; see note) | **B-17 verified**: assembly READY (creep correction 1), goals N1 straight, N2 left turn, N3 around an obstacle, N4 right turn, N7b after reset all SUCCEEDED (position error 0.15–0.25 m, cross-track ≤ 1.1 cm); N5 unreachable ABORTED as expected; N6 cancel: all stopped; goal during E-stop and during a sensor fault not executed (all still, HELD); formation change while stopped refused; no collision, min. centre distance 0.58 m |

`G14_demo_nav` failed on: (1) `N7_after_reset_no_new_goal`: follower_6 settled 4 mm at ≤ 0.06 m/s after the authorised
resume (criterion R-14); (2) `N8b`: the harness goal (1.0, 6.5, heading π) lies 3.3 m **behind** the leader, among the
column's own followers, and faces backwards; Nav2 reported "no valid path" — a harness goal design error, not a
product defect (to be corrected in the harness; not changed now).

## 4. Formation-change corridor after the drive (G13 diagnostic)

`G13_diag_corridor` (`validation_logs/20261203/diag_corridor.py`, read-only apart from the probes' own wall and
drive goal) repeated the formation probes' precondition and printed the corridor cells of every `/map` message.

* The leader drove to x 2.33 m. LiDAR within ±20° ahead: 34 of 40 beams return (6 without echo; the nearest return is the
  wall at 4.18 m), 1° beam spacing.
* SLAM map: 16 535 known free cells after the drive; map republished every ~1.4 s sim, **free count unchanged** at
  standstill for the following 40 s (no new scans while the leader stands still).
* Corridor (0.35–2.0 m ahead, ±0.35 m): almost all cells known free, but **isolated single unknown cells** inside the
  free area, e.g. at 1.05 m / +0.15 m, 1.25 m / −0.10 m, 1.35 m, 1.45 m … (no occupied cell). Within the checked
  half-width of 0.25 m the first such cell was 1.05 m ahead, so any corridor ≥ 1.05 m is refused.

Conclusion: the refusals in `G13_form_basic` / `G13_form_blocked` come from map speckle (cells crossed by fewer than
`min_pass_through: 2` rays between sparse scan positions), not from an unobserved aisle. The corridor check treats one
unknown 5 cm cell as blocking → defect **B-29** (BUG_AUDIT). Every fix option relaxes a collision-relevant check, so
none was applied (rule: collision checks are not weakened to make tests pass); options are listed for approval.

**After option (a) (G14, approved by the owner).** `G14_diag_clusters` (`validation_logs/20261204/G14_diag_clusters`,
script `diag_corridor2.py`) repeated the precondition with the new check in place and classified every unknown cell in
the corridor actually checked (0.35–2.0 m, ±0.25 m): **50 unknown cells, 1 accepted by option (a)** (a single hole at
1.1 m). The others belong to thin streaks running away from the scan positions (gaps between 1° rays from scans taken
up to ~4 m behind, plus `min_pass_through: 2`): 8-connected clusters of 2, 5, 7, 12 and more than 400 cells, one or two
cells wide, with **no occupied cell within 0.5 m** of any of them. The first refused cell (1.25 m, +0.10 m) belongs to a
2-cell cluster, so formation 3 (1.6 m corridor) is still refused. The map did not change during 10 s at standstill.

## 5. Harness issues and invalid runs (not counted as product results)

| Run(s) | Reason |
|---|---|
| `G2_*` | product defect B-10 introduced by a fix (SLAM never started); counted as B-10 evidence only |
| `D1` | two simulations at once (B-15) |
| `G9_f_one`, `G9_f_indefinite` | harness far goal outside the map |
| `G9_demo_nav_0_warehouse` | laptop suspended |
| `G10_leader_crash/lidar/motor` `moves_again` | the harness sent `regoal` once while the formation was WAITING; the harness now waits for INTACT first (the underlying B-25 is a real defect) |
| `G9_form_*` | product defect B-24 (fixed) |
| `G11_form_basic` | precondition not established (no echo ahead at the spawn, R-5); harness fixed with `ready_observed` |
| `G13_form_basic`, `G13_form_blocked` | product defect B-29 (map speckle refused by the corridor check), see §4 — these are real FAILs, not harness faults |
| `F03`, `F04`, `B02b`, `G2_estop_network` | probe time-outs |
| `G3_silent_localisation`, `G10_f_degraded`, `G13_demo_nav`, `G13_form_estop` | simulation start-up race B-27 (controllers of one robot never started); re-run where time allowed |

## 6. Current status per tested behaviour (latest valid run)

| Behaviour | Status | Latest evidence |
|---|---|---|
| Reverse protection (rear sensors, refusal on rear fault) | PASS | `G1_reverse`, `G1_reverse_faults`, `G8_reverse` |
| Front obstacle stops | PASS | `G8_obstacles` (7/7 without contact) |
| Software E-stop, latched, coded resume | PASS | `G9_estop_*` |
| Goal sent during E-stop does not execute | PASS | `G3_estop_fault`, `G9_estop_fault` |
| No automatic restart after a stop (B-23) | PASS | `G13_leader_lidar`, `_motor`, `_crash` (leader) |
| Silent robot / heartbeat / Wi-Fi loss → hold | PASS | `G3_silent_*`, `G9_silent_*`, `G10_leader_wifi` |
| Follower faults → formation waits / holds / re-forms | PASS | `G10_f_*` (9/9), `G13_f_degraded` |
| Leader faults → swarm held, no takeover | PASS | `G13_leader_*` (5/5 safety part) |
| Leader identity check (B-25) | PASS | `G13_leader_*` impostor step |
| Leader localisation loss reported correctly (B-26) | PASS | `G13_leader_localisation` |
| Leader recovery after a SLAM / computer freeze | **FAIL** (B-28) | `G13_leader_localisation`, `_computer` |
| Formation-change commands: validation / rejection | PASS | `G13_form_basic` (invalid number, parameter, side lanes, width) |
| Formation-change commands: execution in Gazebo | **FAIL** (B-29: option (a) applied, not sufficient; next option needs approval) | `G14_form_basic`, `_blocked`, `_estop`, `G14_diag_clusters` |
| Formation change interrupted by E-stop | **BLOCKED** (the change itself is refused, B-29); E-stop / reset / resume part PASS | `G14_form_estop` |
| Two-teams assembly (warehouse) | PASS | `D2` |
| Warehouse navigation demo (B-17) | **PASS** for navigation, stop and fault handling; run verdict FAIL on R-14 settling (4 mm) and a harness goal inside the column | `G14_demo_nav_0_warehouse` |
| Autonomous exploration (rooms) | PASS | `G9_demo_explore_rooms_s1` |
| Drive-reference ownership in Gazebo (B-18) | **FAIL / unresolved** | `G3_estop_fault` bypass; SROS 2 not in the Gazebo launch |
| Anything on physical hardware | **NOT TESTED** | — |
