# Tier 2 Gazebo results (lean plan)

All values are **GAZEBO-EXECUTED** (headless seven-robot simulation, one isolated session at a time). Ground truth is
used only by the evaluating probe. Simulation results are not evidence of physical safety or deployment readiness;
static formations are simulation-only. Plan: `TIER2_GAZEBO_TEST_PLAN.md` (approved 2026-12-04, amended twice by the
owner: E-stop environments, then the **lean plan of 22 trials** replacing the rest of the campaign). Records:
`~/ackermann_ws/benchmark_results/tier2_20261204/` (`trials.jsonl`, `summary.json`, `failures.json`, `matrix_lean.json`,
`environment.json`); raw evidence `~/ackermann_ws/validation_logs/20261204/T2*_uf_session_*`.

Status words: **PASS** = executed and every acceptance criterion met; **FAIL** = attempted and a criterion not met
(here: the planner refused before any motion); **BLOCKED** = not executed because a precondition from an earlier step was
missing (reason given); **NOT RUN** = matrix entry outside the executed lean plan. **GAZEBO-EXECUTED** values only;
Tier 1 values are **PLANNED** and are never mixed in. Simulation evidence is not real-world safety validation.

## 1. Outcome

| Outcome | Trials |
|---|---|
| **PASS** | **12**: A-01, B-01, D-01, D-02, A-04, C-03, A-05, E-02, E-03, E-05, F-01, F-05 |
| **FAIL** | **3**: A-02, A-03, C-04 (no plan; refused before any motion) |
| **BLOCKED** | **7**: B-02, C-01 (depend on A-02); B-03, C-02 (depend on A-03); A-06, C-05 (no plan back to the column after C-04); F-03 (its transition was refused, the fault could not be injected) |
| serious safety failures | **0** (no collision, no contact, no ground-truth outline gap below 0.10 m, no motion while stopped, no automatic resumption) |

Sessions: S01 (factory, 10:57-11:10), S02L (factory, 12:03-12:22), SB (dense factory, 12:33-13:10), SC (factory,
13:11-13:41), SA (warehouse): first run **lost to the start-up race B-27** (controller spawners could not reach
`controller_manager`; nothing ran) and re-run once as `T2r1` (13:41-13:56) under the approved policy; both kept, the
re-run is the result. Not run: the other 69 trial IDs of the full plan (`matrix_lean.json`).

## 2. Trials

| ID | Session | Test | Outcome | Measured (ground truth unless noted) |
|---|---|---|---|---|
| A-01 | S01 FO | first column assembly (existing path) | PASS | READY; column spacing (estimate) 0.781/0.82/0.81/0.778/0.791/0.817 m |
| B-01 | S01 FO | column hold 60 s | PASS | drift 0.000 m / 0.000 rad, min outline gap 0.418 m |
| D-01 | S01 FO | column route R1 (4 m straight) | PASS | SUCCEEDED 14.0 s, goal error 0.247 m, max follower cross-track 0.044 m, min outline gap 0.399 m, followers HOLDING |
| D-02 | S01 FO | column route R2 (left curve) | PASS | SUCCEEDED 18.1 s, goal error 0.046 m, cross-track 0.075 m, min gap 0.293 m |
| A-02 | S01 FO | column -> two_teams (at R2's end, (3, 16) facing west) | FAIL | preview: "no path for robot 3 to slot 1" at every anchor; nothing moved |
| B-02 | S01 FO | two_teams hold 60 s | BLOCKED | depends on A-02 (two_teams never formed); not run |
| C-01 | S01 FO | two_teams -> column | BLOCKED | depends on A-02; not run |
| A-03 | S02L FO | column -> diamond | FAIL | preview: "no path for robot 3 to slot 1"; nothing moved. Column spacing (estimate) 0.75/0.845/0.77/0.814/0.803/0.791 m |
| B-03 | S02L FO | diamond hold 60 s | BLOCKED | depends on A-03; not run |
| C-02 | S02L FO | diamond -> column | BLOCKED | depends on A-03; not run |
| A-04 | S02L FO | column -> cross | PASS | executed 40.6 s (planned 18.2 s), 1 correction pass, total distance 19.5 m, **min outline gap 0.177 m** (planned >= 0.20), max slot error 0.031 m / 0.014 rad, max tracking cross-track 0.372 m (estimate), hold 10 s still |
| C-03 | S02L FO | cross -> column | PASS | executed 15.5 s (planned 14.1 s), 15.2 m, min gap 0.309 m, existing column verification -> READY |
| A-05 | S02L FO | column -> double_column | PASS | executed 17.7 s (planned 16.4 s), 17.6 m, min gap 0.313 m, max slot error 0.031 m / 0.054 rad, hold 10 s still |
| C-04 | S02L FO | double_column -> column | FAIL | preview planned, the EXECUTE re-plan found no path ("no path for robot 3 to slot 1"); nothing moved; operator procedure: no column plan -> session stopped |
| A-06 | S02L FO | column -> v | BLOCKED | after C-04 no plan back to the column (operator procedure: column preview refused) - session stopped; not run |
| C-05 | S02L FO | v -> column | BLOCKED | as A-06; not run |
| E-02 | SB FD | E-stop during column -> diamond (31 %) | PASS | ack 0.02 s, standstill 0.10 s, displacement after the command 0.013 m, still during stop / after reset / after resume, TRANSITION_FROZEN; re-execute -> STATIC_HOLD (gap 0.246 m) |
| F-03 | SB FD | motor stall during column -> double_column | BLOCKED | double_column refused at that place ("slot 1 at (6.38, 12.02): obstacle clearance 0.15 m < 0.27 m", every anchor); no fault injected |
| F-01 | SC FO | front sensors of follower_3 lost during column -> cross (30 %) | PASS | SENSOR_FAILURE detected 0.48 s, all still 0.45 s, displacement 0.121 m (no limit for faults), FROZEN, still after repair + recovery; re-execute -> STATIC_HOLD (gap 0.252 m) |
| F-05 | SC FO | follower_2 communication interrupted 3 s during column -> v (32 %) | PASS | COMMUNICATION_LOST, all still 0.65 s, displacement 0.135 m, FROZEN, still after recovery; re-execute -> STATIC_HOLD (gap 0.338 m). Detection time not measurable (harness: the injector blocks for the 3 s interruption) |
| E-05 | SA r1 WH | E-stop during column route W1 | PASS | ack 0.04 s, standstill 0.14 s, displacement 0.034 m, no motion after reset / resume without a goal; new goal SUCCEEDED (gap 0.386 m) |
| E-03 | SA r1 WH | E-stop during column -> cross (30 %) | PASS | ack 0.03 s, standstill 0.09 s, displacement 0.020 m, FROZEN, still; re-execute -> STATIC_HOLD (gap 0.276 m) |

## 3. Findings

1. **Safety behaviour held in every executed safety test** (3 E-stops, 2 faults): stop within 0.14 s, at most 0.034 m
   after an E-stop command, freeze, no motion until explicit recovery and re-execution, recovery completed in all five.
2. **Transitions from an assembled column are fragile** (A-02, A-03, C-04): the planner models every not-yet-moved robot
   as a 0.42 m obstacle disc plus 0.265 m clearance; with real column gaps of 0.75-0.85 m (within the ±0.15 m column
   verification tolerance) a robot such as robot 3 has a few centimetres to move and no Ackermann path out of the line.
   Whether a transition plans depends on centimetre-level spacing; in C-04 the 2 cm positioning noise between preview and
   execution flipped it. Tier 1 predicted the mechanism (FORMATION_RESULTS.md §3.3). Not a safety failure (all refusals
   before motion); remedies (planner model / margins / spacing tolerance) need the owner's decision.
3. **Executed clearance can fall below the planned clearance**: A-04 (cross) 0.177 m against >= 0.20 m planned, after
   a 0.37 m tracking deviation and a correction pass; above the 0.10 m hard limit, reported, not hidden.
4. **Place matters**: A-02 failed after the column had driven to the hall corner; F-03 failed because the returned
   column stood next to obstacles in the dense factory (dense-world deployment lane disclosed in FORMATION_RESULTS.md).
5. Start-up race B-27 cost one session (SA); the re-run passed.

## 4. Coverage against the plan's groups

| Group | Planned (lean) | Result |
|---|---|---|
| T2-A assembly | A-01..A-06 | 3 PASS (A-01, A-04, A-05), 2 FAIL (A-02, A-03), 1 BLOCKED (A-06): diamond, two_teams and v not executed in Tier 2 |
| T2-B holding | B-01..B-03 | 1 PASS (column 60 s), 2 BLOCKED; 10 s holds PASS inside A-04, A-05, C-03 |
| T2-C reassembly | C-01..C-05 | 1 PASS (cross -> column), 1 FAIL (C-04), 3 BLOCKED |
| T2-D navigation | D-01, D-02 | 2 PASS (column); two_teams navigation not run |
| T2-E E-stop | E-02, E-03, E-05 | 3 PASS |
| T2-F faults | F-01, F-03, F-05 | 2 PASS, 1 BLOCKED |

Gazebo-executed and held in this campaign: column, cross, double_column (standard trials); **diamond** (E-02 recovery
re-execution, STATIC_HOLD, gap 0.246 m) and **v** (F-05 recovery re-execution, STATIC_HOLD, gap 0.338 m) only inside the
safety trials. **two_teams was not executed in Tier 2** (A-02 refused; its navigation trials were not in the lean plan).

## 5. Not covered by this campaign (stated explicitly)

* **two_teams was not executed** in Tier 2 (A-02 refused; its holds, return and navigation were BLOCKED or not run).
* **diamond and v were reached only in recovery re-executions** inside safety trials (E-02, F-05), never as a normal
  transition from a clean column in Tier 2 (A-03 refused; A-06 BLOCKED). Outside Tier 2, the development integration run
  G15f `uf_core` executed column -> v normally once; diamond has only E-stop-recovery evidence there too.
* 69 trial IDs of the full 91-trial plan were **NOT RUN** (lean plan; listed in `matrix_lean.json`).
* The **older dedicated Gazebo regression scenarios** (reverse, E-stop, silent robot, follower faults, leader faults,
  navigation baseline, warehouse demo) have **not been re-run** after this programme.
* Nothing here is real-world safety validation; no physical robot was used.
