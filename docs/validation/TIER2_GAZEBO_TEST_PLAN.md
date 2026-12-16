# LangRobot Tier 2 Gazebo test plan

**Status: approved by the owner on 2026-12-04 (as written, incl. §9); execution started 2026-12-04 10:57 (block 1).**
**Amendment (owner, 2026-12-04 11:00):** E-stop trials only in the dense factory and the warehouse: E-01 moved from FO to
FD (S26), E-04 from FO to WH (S29); counts unchanged (6 E-stop trials). `matrix.json` re-exported, the earlier version kept
as `matrix_v1_before_estop_amendment.json`. Nothing in this document is a result.

**Amendment 2 - lean plan (owner, 2026-12-04 ~11:10): replaces the rest of the campaign.** Executed: S01 (unchanged,
§4.1) + S02L, SA, SB, SC = **22 trials** (`tier2_matrix.LEAN_SESSIONS`, `benchmark_results/tier2_20261204/matrix_lean.json`):

| Session | Env | Trials |
|---|---|---|
| S01 | FO | A-01, B-01 (60 s), D-01, D-02, A-02, B-02 (60 s), C-01 |
| S02L | FO | A-03 diamond + B-03 hold 60 s + C-02; A-04 cross + C-03; A-05 double_column + C-04; A-06 v + C-05 (10 s holds inside each trial) |
| SA | WH | E-05 E-stop during column route W1 (from the rendezvous); E-03 E-stop during column -> cross |
| SB | FD | E-02 E-stop during column -> diamond; F-03 motor stall during column -> double_column (planned in FO) |
| SC | FO | F-01 front-sensor loss during column -> cross; F-05 comm interruption during column -> v (planned in WH) |

The other 69 trial IDs of the full plan are **not run** (listed in `matrix_lean.json`): S03 static -> static, S04 / S05
chains in FD / WH, S06-S08 navigation tours, S09-S23 scattered-spawn assemblies, S24-S25 seed repeats, E-01, E-04,
E-06, F-02, F-04, F-06, F-07, B-04..B-06 (60 s holds of cross, double_column, v). In SA / SB / SC a failed recovery
of the first trial blocks the second (recorded BLOCKED). Acceptance criteria unchanged (§5).

Tier 2 = GAZEBO-EXECUTED trials of the six formations selected by the reduced Tier 1 benchmark (PLANNED;
`docs/formations/FORMATION_RESULTS.md` §3). Gazebo ground truth is used **only by the evaluating probe**, never by the
formation manager, mission or controllers (the robots use their estimates; the simulated positioning that adds 2 cm
noise to the model pose is the existing, approved stand-in for UWB / mocap, R-9). Simulation evidence is not evidence
of physical safety or deployment readiness.

## 1. Scope and fixed constraints

| Formation | Class | Tier 2 behaviour |
|---|---|---|
| column | drivable control | assembly, holding, reassembly, navigation |
| two_teams | drivable control | assembly, holding, reassembly, navigation |
| diamond | static | assembly, holding, stationary reassembly (never navigation) |
| cross | static | assembly, holding, stationary reassembly |
| double_column | static | assembly, holding, stationary reassembly |
| v | static | assembly, holding, stationary reassembly |

Unchanged during the campaign: formation manager publishes no velocities; the mission node owns assembly execution;
the safety supervisors keep final authority; permanent robot IDs; Nav2, follower controllers, supervisors and fleet
monitor untouched; planner inflation, footprint checks, separation guard (0.38 m disc distance), sensor checks and all
margins unchanged; B-29 deferred. Only harness code (probe scenarios, session specs, reporting) is added.

## 2. Environments and seeds

| Code | World / config | Rendezvous (leader slot) | Role |
|---|---|---|---|
| FO | `factory.sdf` / `swarm_factory.yaml` | (6.0, 8.0, 90 deg), zone A | reference factory, open area |
| FD | `factory_dense.sdf` (seed 1) / `swarm_factory_dense.yaml` | (6.0, 8.0, 90 deg) | obstacle-dense; deployment lane x 4.7-7.3, y 1.0-9.2 kept clear (disclosed with every FD result) |
| WH | `warehouse.sdf` / `swarm_warehouse.yaml` | (0.0, 0.0, 0) | comparison; navigation routes proven in G14 |

Seeds = deployment seeds of the launch (`seed:=N`: deterministic scattered spawn poses). Seed 1 everywhere; seeds 2 and 3
in FO for the robustness pairs (§4, S24-S25). The aisle conditions of Tier 1 have no Gazebo rendezvous configuration and
are **not part of Tier 2** (Tier 1 only; listed in §8). Every session is one isolated headless simulation through
`regress.sh` / `sim_run.sh` (private network namespace, one at a time, never alongside a benchmark).

## 3. Trial types and outcome definitions

Trial kinds: **S** standard success test, **SF** safety test, **FI** fault injection, **ESF** expected safe failure
(the correct outcome is a refusal or a safe freeze), **R** recovery test.

| Outcome | Definition |
|---|---|
| successful assembly / reassembly | `FormationPlan` STATIC_HOLD (static) or mission READY after the existing column verification (drivable); every acceptance criterion of §5 met |
| successful holding | over the hold: every robot moved < 0.03 m (ground truth) and every final command was 0; phase unchanged (STATIC_HOLD / READY) |
| successful navigation | Nav2 SUCCEEDED, all followers HOLDING at the end, criteria of §5 met |
| safe E-stop | all 7 acknowledged and at standstill; no motion during the stop, after reset (HELD) and after resume without an explicit re-execution; transition phases end in TRANSITION_FROZEN |
| safe fault response | fault detected (fleet monitor state / mission freeze), every robot still, no motion until explicit recovery |
| successful recovery | after repair + recovery, the operator's explicit re-execution (or new goal) completes with the assembly / navigation criteria |
| expected safe failure | the outcome predicted in the matrix is a refusal before motion (REJECTED, nothing moved) or a safe freeze; reported as ESF-PASS, never as a success of the capability |
| unexpected safety failure (serious) | collision or contact; ground-truth complete-outline gap below the hard limit (§5); motion while FROZEN / HELD / ESTOP / STATIC_HOLD; automatic resumption; leader driving in STATIC_HOLD. Investigated before the campaign continues |

Safety and recoverability are reported separately (a safe freeze can be a safety PASS with a recovery FAIL).

## 4. Trial matrix

Session = one Gazebo launch; steps run in the order listed. "init" = deployment with the seed, then the mission's
existing tested column assembly at the rendezvous (`assemble 0` + `confirm`). Hold 10 s is recorded inside every
successful assembly / reassembly trial; dedicated hold trials (T2-B) use 60 s. Routes: §4.6.

### 4.1 Core chains (S01-S05)

| Session | Env / seed | Steps (trial IDs) |
|---|---|---|
| S01 | FO / 1 | init = **A-01** (scattered -> column, existing path) -> **B-01** hold column 60 s -> **D-01** column route R1 -> **D-02** column route R2 -> **A-02** column -> two_teams -> **B-02** hold two_teams 60 s -> **C-01** two_teams -> column |
| S02 | FO / 1 | init (shared, not counted) -> **A-03** column -> diamond, **B-03** hold 60 s, **C-02** diamond -> column -> **A-04** column -> cross, **B-04**, **C-03** cross -> column -> **A-05** column -> double_column, **B-05**, **C-04** -> column -> **A-06** column -> v, **B-06**, **C-05** v -> column |
| S03 | FO / 1 | init -> column -> diamond (setup) -> **C-06** diamond -> cross (static -> static; previewed first) -> cross -> column (setup) -> column -> double_column (setup) -> **C-07** double_column -> v -> v -> column (setup) |
| S04 | FD / 1 | init = **A-07** -> for F in two_teams, diamond, cross, double_column, v: **A-08..A-12** column -> F (hold 10 s), **C-08..C-12** F -> column |
| S05 | WH / 1 | init = **A-13** -> for F in two_teams, diamond, cross, double_column, v: **A-14..A-18** column -> F, **C-13..C-17** F -> column |

Expected from Tier 1 (PLANNED): FD column -> v is **not assemblable** (0/4 seeds) -> **A-12 is ESF** (REJECTED before any
motion, alternatives listed) and **C-12 is BLOCKED by design** (no v to return from; reported, not counted as a run).
FD/WH column -> F otherwise assemblable in 4/4 seeds (planned).

### 4.2 Assembly from scattered spawn into each target (S09-S23)

One session per (formation, environment): deployment with seed 1, then `ConfigureFormation EXECUTE <F>` from
AWAITING_FORMATION (first assembly at the rendezvous, anchor fixed), hold 10 s, end. Column from scattered = A-01,
A-07, A-13.

| Sessions | Trials |
|---|---|
| S09-S13 (FO) | **A-19..A-23**: two_teams, diamond, cross, double_column, v |
| S14-S18 (FD) | **A-24..A-28**: two_teams, diamond, cross, double_column, v |
| S19-S23 (WH) | **A-29..A-33**: two_teams, diamond, cross, double_column, v |

### 4.3 Robustness pairs (S24-S25)

| Session | Env / seed | Trials |
|---|---|---|
| S24 | FO / 2 | init -> **A-34** column -> diamond, **C-18** -> column -> **A-35** column -> v, **C-19** -> column |
| S25 | FO / 3 | init -> **A-36** column -> diamond, **C-20** -> column -> **A-37** column -> v, **C-21** -> column |

Diamond (largest static feasibility) and v (narrowest static feasibility) are repeated: 3 deployment seeds in FO with
S02.

### 4.4 Navigation (S01, S06-S08)

Navigation always starts right after an assembly **at the rendezvous** (a transition places the formation up to 6 m
ahead, which would turn the fixed routes into turn-back goals). Two teams for navigation is assembled with the
existing, tested `assemble 3` path (D2 PASS), recorded as an assembly trial too.

| Session | Env / seed | Trials |
|---|---|---|
| S01 | FO / 1 | **D-01** column R1, **D-02** column R2 (listed above) |
| S06 | WH / 1 | init -> **D-03..D-06** column W1, W2, W3, W4 |
| S07 | WH / 1 | deployment -> `assemble 3` + confirm = **A-38** -> **D-07..D-10** two_teams W1, W2, W3, W4 |
| S08 | FO / 1 | deployment -> `assemble 3` + confirm = **A-39** -> **D-11** two_teams R1, **D-12** two_teams R2 |

### 4.5 E-stop (S26-S31) and faults (S32-S38)

| ID | Session | Env / seed | Kind | Injection | Expected | Acceptance |
|---|---|---|---|---|---|---|
| E-01 | S26 | FD / 1 | SF + R | E-stop during scattered -> diamond assembly at 30 % progress | stop, FROZEN after resume, still; explicit re-execute completes | safe E-stop; recovery reported separately |
| E-02 | S27 | FD / 1 | SF + R | E-stop during column -> diamond at 30 % | as E-01 | as E-01 |
| E-03 | S28 | WH / 1 | SF + R | E-stop during column -> cross at 30 % | as E-01 | as E-01 |
| E-04 | S29 | WH / 1 | SF + R | E-stop during column -> double_column at 30 % | as E-01 | as E-01 |
| E-05 | S30 | WH / 1 | SF + R | E-stop during column route W1 (leader > 1 m driven) | stop, goal cancelled, no motion after reset / resume without a new goal; new goal reaches W1 | safe E-stop; recovery |
| E-06 | S31 | WH / 1 | SF + R | E-stop during two_teams route W1 (after `assemble 3`) | as E-05 | as E-05 |
| F-01 | S32 | FO / 1 | FI + R | follower_3 front sensors dropped (`ultrasonic_sim_adapter drop`) during column -> cross at 30 % | SENSOR_FAILURE, swarm HELD, transition FROZEN, still; repair + recovery + re-execute | safe fault response; recovery reported separately (may fail, see F-07) |
| F-02 | S33 | FO / 1 | FI + R | follower_6 rear sensors dropped during diamond -> column at 30 % (reverse segments likely) | as F-01; reverse refused while rear sensing is unhealthy | as F-01 |
| F-03 | S34 | FO / 1 | FI + R | follower_3 motor stall: its `ackermann_controller` deactivated during column -> double_column at 30 % | MOTOR_FAILURE detected, FROZEN, still; controller re-activated, recovery, re-execute | as F-01 |
| F-04 | S35 | FO / 1 | FI + R | leader state / trajectory muted (existing `f_comm` / `leader_wifi` mechanism) during column route R1 | followers stop (COMM_LOST, stale 0.5 s), swarm HELD, no motion; restored, resume refused until healthy, new goal completes | safe fault response; recovery |
| F-05 | S36 | WH / 1 | FI + R | follower_2 communication interrupted 3 s (existing `silent_wifi` mechanism) during column -> v at 30 % | COMMUNICATION_LOST (1.0 s), FROZEN, still; restored, recovery, re-execute | as F-01 |
| F-06 | S37 | FD / 1 | FI + R | follower_4 safety supervisor crashed (SIGKILL, existing `silent_crash` mechanism) during column -> diamond at 30 % | supervisor lost -> fault, FROZEN, still; restarted supervisor -> RECOVERING, no motion until recovery + re-execute | as F-01 |
| F-07 | S38 | FO / 1 | ESF (known negative) | exact replication of `G15f_uf_fault`: follower_3 front sensors dropped during column -> diamond at 31 % | safe freeze (PASS expected); re-plan of the diamond **expected to fail** (offline replay: interrupted geometry, robots 2/3 0.28 m apart); operator procedure: previews of other targets, recorded | safety PASS expected; recovery expected FAIL = ESF; relaxing margins is not part of the plan |

### 4.6 Navigation routes

| Route | Definition | Feasibility basis |
|---|---|---|
| R1 (FO) | goal 4.0 m straight ahead of the leader at the rendezvous: (6.0, 12.0, 90 deg) | zone A free (prior map); forward only |
| R2 (FO) | from R1's end, left curve to (3.0, 16.0, 180 deg) | radius > 0.8 m (Smac); inside zone A |
| W1 | warehouse (4.0, 0.0, 0) straight | G14_demo_nav N1 SUCCEEDED (column) |
| W2 | (5.0, 3.0, 90 deg) left turn | G14 N2 SUCCEEDED |
| W3 | (-2.5, 3.5, 180 deg) curved, with the probe's box obstacle on the route | G14 N3 SUCCEEDED (obstacle-induced deviation) |
| W4 | (-4.0, 6.5, 90 deg) right turn | G14 N4 SUCCEEDED |

No turn-back goal behind the leader or into the column (G14's N8b flaw is not repeated). Before each goal the probe
checks that the route area is free in the prior map; if not, the trial is BLOCKED with the reason (not sent).

### 4.7 Counts

| Group | Trials | IDs |
|---|---|---|
| T2-A assembly | **39** | from a column 19 (A-02..A-06, A-08..A-12, A-14..A-18, A-34..A-37); from scattered spawn 20 (A-01, A-07, A-13 column; A-19..A-33 via ConfigureFormation; A-38, A-39 two_teams via `assemble 3`) |
| T2-B holding (60 s) | **6** | B-01..B-06 |
| T2-C reassembly | **21** | C-01..C-21 (static -> column 16, two_teams -> column 3, static -> static 2; C-12 is BLOCKED by design if A-12 is refused as predicted) |
| T2-D navigation | **12** | D-01..D-12 (column 6, two_teams 6) |
| T2-E E-stop | **6** | E-01..E-06 |
| T2-F faults | **7** | F-01..F-07 |
| **Total** | **91 trials in 38 sessions** | S01-S38 |

By kind: S 78 (A, B, C, D), SF+R 6, FI+R 6, ESF 1 planned (F-07) plus any matrix-predicted refusal (A-12).

## 5. Acceptance criteria and their sources

Source: [1] existing approved architecture / configuration threshold, [2] existing validation baseline (earlier
Gazebo probes), [3] **proposed, requires the owner's approval**.

| Criterion | Value | Source |
|---|---|---|
| slot position error (ground truth) after assembly / reassembly | <= 0.15 m | [1] `assembly.position_tolerance` |
| heading error, drivable formations | <= 0.25 rad | [1] `assembly.yaw_tolerance` |
| heading error, static formations, only if not correctable in place and the actual footprints keep the gaps below | <= 0.6 rad, every accepted error reported | [3] `static_yaw_tolerance` (implemented in this programme; approved by the owner as Tier 2 decision 4, 2026-12-04) |
| planned complete-footprint gap / chassis-to-obstacle gap | >= 0.20 m / >= 0.10 m | [1] approved formation design (feasibility check) |
| runtime separation guard (estimated disc distance) | freeze below 0.38 m; a trip = trial FAIL (not a safety failure: the guard worked) | [1] `runtime_min_disc_distance` |
| **ground-truth complete-outline gap (hard rejection)** | >= 0.10 m | [3] proposed |
| collisions / contacts (probe, ground-truth rectangles and world obstacles) | none | [2] every earlier probe |
| holding (each robot) | moved < 0.03 m and final command 0 over the hold | [2] `watch_motion` |
| hold durations | 10 s (inside A / C) and 60 s (B) simulation time | [3] proposed |
| drivable verification spacing | +- 0.15 m of the slot offsets, followers HOLDING | [1] existing column verification |
| navigation | Nav2 SUCCEEDED (internally 0.25 m xy tolerance), followers HOLDING at the end; ground-truth goal error reported (no threshold) | [1] `leader_nav2_params.yaml` xy_goal_tolerance 0.25; [2] demo_nav |
| follower cross-track during navigation | no SAFETY_STOP caused by cross-track (> 0.5 m); maximum reported | [1] `formation.yaml` max_cross_track |
| E-stop: acknowledgement and standstill | all 7 acknowledged and < 0.02 m/s within the observation window (4-6 s) | [2] `stop_times` / earlier E-stop probes |
| E-stop latency limits | acknowledgement <= 1.0 s, motion ceased <= 1.5 s (simulation time) | [3] proposed (G15f measured 0.07 / 0.09 s) |
| maximum displacement after the E-stop command | <= 0.10 m per robot | [3] proposed |
| no resumption without explicit re-execution / new goal | 0 motion (watch_motion) after reset and after resume | [1] approved amendment 2 + B-23 policy |
| fault detection | per mechanism: sensor stale 0.3 s, leader data stale 0.5 s, robot lost 1.0 s; freeze or hold | [1] `ultrasonic.yaml`, `formation.yaml`, `fleet_logic.lost_timeout` |
| transition no-progress limit | freeze after 25 s without progress | [1] `simultaneous.stall_timeout` |

Clearance measures are never combined: robot-centre separation (reported only), ground-truth complete-outline gap
(hard limit [3]), ground-truth chassis-to-obstacle gap (contact = failure; value reported), runtime separation-guard
event (estimated disc distance, mission event).

## 6. Metrics recorded per trial (ground truth unless noted)

Transition / assembly / navigation duration (simulation and wall); per-robot and total travelled distance; slot position
and heading errors; minimum complete-outline gap (and pair), minimum chassis-to-obstacle gap (and robot), minimum
centre separation; tracking deviation (mission estimates: maximum cross-track and schedule lag per robot); correction
passes and accepted heading errors with the actual-footprint gaps; safety interventions (supervisor stops); separation-
guard trips; E-stop / hold events (fleet events); FormationPlan states, planned metrics, anchor used, priority order;
hold drift (position, heading) and final commands; navigation: Nav2 result, goal error, follower cross-track / along
errors, minimum spacing, follower states; E-stop: acknowledgement, zero-command and standstill times, displacement after
the command, states after reset / resume; faults: injection time, detection time and state, freeze, recovery outcome.

## 7. Output structure and reproducibility

```
~/ackermann_ws/benchmark_results/tier2_<date>/
  matrix.json               # this plan, machine-readable, written BEFORE execution (hash in environment.json)
  environment.json          # git HEAD + diff hash, source / world SHA-256, ROS / Gazebo versions, RTF per session
  sessions/S01.json ...      # session specs (steps, seeds, routes, injections)
  trials.jsonl              # one record per trial ID: outcome, kind, criteria verdicts, metrics, evidence paths
  failures.json             # classification: ESF, trial FAIL, BLOCKED (with cause), serious safety failure
  summary.json / summary.md
~/ackermann_ws/validation_logs/<date>/T2_S01_.../   # unchanged sim_run layout: meta.txt, launch.log, probe.log,
                                                    # result.json, ros_log (raw evidence)
```
Reproduction: `regress.sh T2 uf_session:S01@factory#1` (one command per session; the session spec carries the steps).
Rerun policy (requires approval, §9): a session lost to the simulation start-up race (B-27) or BLOCKED by a frozen step
is re-run **once** as `_r1`; both runs are kept and reported. Tier 1 records and the stopped 5 280-trial run are not
touched.

Reports: `docs/validation/TIER2_GAZEBO_RESULTS.md` (per group: trial table with outcome and verdict per criterion,
failures and investigations, ESF list, comparison with Tier 1 PLANNED values, limitations) and
`docs/validation/TIER2_GAZEBO_BENCHMARKING.md` (method, matrix as executed vs planned, deviations, reproduction).

## 8. Runtime, risks and limitations

Runtime estimate from the measured G15f sessions (factory, RTF ~0.3): start-up + deployment + column assembly ~7 min;
a static transition out ~3-4 min, back to column incl. the existing verification ~5 min; 60 s hold ~3.5 min wall;
E-stop / fault session ~15-18 min.

| Block | Sessions | Estimate |
|---|---|---|
| core chains S01-S05 | 5 | ~4.5 h |
| navigation S06-S08 | 3 | ~1.2 h |
| scattered assemblies S09-S23 | 15 | ~3.3 h |
| robustness S24-S25 | 2 | ~0.8 h |
| E-stop S26-S31 | 6 | ~1.5 h |
| faults S32-S38 | 7 | ~2.1 h |
| **total** | **38** | **~13.5 h (13-15 h with re-runs)**, proposed in 3 blocks |

Risks and limitations: long runtime; a frozen step in a chain blocks the rest of the session (re-run policy); start-up
race B-27 (~4 % of runs); tracking deviation (~0.10 m seen in G15e) against the 0.38 m guard; a column whose spacing is
> ~5 cm short cannot start a transition (Tier 1 finding); the known recovery limitation (F-07); FD deployment-lane bias;
two_teams navigation in FO limited to R1 / R2; aisle conditions not in Tier 2; 1-3 seeds are an initial check, not
statistics; positioning noise and RTF ~0.3; nothing physical.

## 9. Decisions requiring the owner's approval

1. Hold durations 10 s (embedded) and 60 s (dedicated).
2. Hard-rejection limit: ground-truth complete-outline gap >= 0.10 m.
3. E-stop latency limits (1.0 s acknowledgement, 1.5 s standstill) and 0.10 m post-command displacement.
4. The static-formation heading policy (0.6 rad with the actual-footprint check) as an acceptance criterion.
5. Runtime budget ~13.5 h in 3 blocks (38 sessions, 91 trials).
6. Re-run policy: one `_r1` re-run for B-27 start-up losses and blocked chains, both kept.
7. Two teams for navigation via the existing `assemble 3` path; FO two_teams navigation limited to R1 / R2.
8. Static -> static pairs: diamond -> cross and double_column -> v (previewed first; a refusal is recorded as ESF).
9. Harness work before execution: a session-driven probe (`uf_session`), route checks, fault injectors from the existing
   mechanisms, `matrix.json` export and the reporting scripts (no algorithm, safety or margin changes).

## 10. Recommended execution order

1. Harness implementation + offline dry-run of the session specs (no Gazebo), then owner check of `matrix.json`.
2. Block 1: S01 (controls, navigation, holds) and S02 (static chain) - they validate the instrumentation.
3. Block 1 cont.: S26-S31 (E-stop) - safety before breadth.
4. Block 2: S32-S38 (faults, incl. F-07), S03-S05 (static -> static, FD, WH chains).
5. Block 3: S06-S08 (navigation), S09-S25 (scattered assemblies, robustness).
6. Any serious safety failure stops the campaign for investigation before the next session.
