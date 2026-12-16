# LangRobot formation benchmark programme - closure (2026-12-04)

Status: **READY FOR OWNER REVIEW** (nothing committed or pushed; no algorithm, safety-margin, controller or protected-
component change; no Gazebo run during the closure).

## 1. Closure summary

| Part | Result | Evidence |
|---|---|---|
| Tier 1 (PLANNED) | reduced staged design, **476 trials**, integrity audit all PASS, 0 footprint violations; feasibility at seed 1: open 0.955, warehouse 0.952, dense 0.643, main aisle 0.571, narrow aisle 0.095; inverted_v excluded at Stage A; Stage C candidates column, two_teams, diamond, cross, double_column, v | `benchmark_results/tier1_reduced_20261204/` (audit.json); stopped 924-trial run kept in `tier1_20261204/` |
| Tier 2 (GAZEBO-EXECUTED, lean plan) | **12 PASS, 3 FAIL, 7 BLOCKED, 0 serious safety failures**; 69 trial IDs of the full plan NOT RUN; all executed E-stop / fault trials (E-02, E-03, E-05, F-01, F-05) passed safety and recovery | `benchmark_results/tier2_20261204/`, `validation_logs/20261204/T2*_uf_session_*` |
| Engineering review | A-02, A-03, C-04 (planner start-obstacle model vs real column spacing; C-04 flipped by 2 cm noise between preview and execute) and A-04 (0.177 m actual outline gap after 0.372 m tracking deviation) - solution options proposed, none implemented | TIER2_ENGINEERING_REVIEW.md |
| Follow-up | 6 items, proposals only, owner's order | FOLLOW_UP_VALIDATION_PLAN.md |

Limitations preserved (FORMATION_RESULTS.md §6): two_teams not normally executed in Gazebo; diamond and v recovery-only
evidence in Tier 2 (outside Tier 2 one normal column -> v in the development run G15f); older dedicated Gazebo
regression scenarios not re-run; no physical robot validation; A-02, A-03, C-04 unresolved; A-04 minimum actual outline
gap 0.177 m.

## 2. Documentation audit

All nine programme documents checked against the raw records (`trials.jsonl`, `result.json`, `audit.json`,
`summary.json`): every quoted figure matches. Corrected at closure: stale "waiting for approval" / "no Tier 2 trial
has been run" statements (FORMATION_BENCHMARKING.md, TIER1_REDUCED_EXPERIMENT_DESIGN.md, TIER2_GAZEBO_TEST_PLAN.md),
"owner review pending" for the approved static heading tolerance (TIER2_GAZEBO_TEST_PLAN.md, FORMATION_TRANSITIONS.md),
the benchmark test count (7 -> 11), the completion row that listed diamond / v without "recovery-only", and the precise
G15f statement for v. Earlier in the closure review: six BLOCKED rows added to the Tier 2 trial table.

## 3. Verification

| Check | Result |
|---|---|
| `langrobot_formation` test suite | **288 passed** |
| flake8 (F, E7, E306) on every programme file | clean |
| shell syntax (`regress.sh`, `sim_run.sh`), py_compile of harness / scripts / launch files | OK |
| Tier 2 matrix self-check; dry runs (full 91 / lean 22) | OK: every trial ID recorded exactly once |
| factory worlds XML | OK |
| protected components (18 files: Nav2 configs, controllers, follower controller, safety supervisor + logic, fleet monitor + logic, leader-state publisher, planner, multi-robot planner / guard, prior map, formation / ultrasonic / swarm configs, robot model, hardware plugin) | **unchanged during the programme** (last change before 2026-12-04 00:20 by mtime and inode ctime); SHA-256 recorded in `validation_logs/closure_formation_20261204/protected_components.json` |
| running processes / simulation lock | none / free |
| temporary files | only git-ignored caches; two cache folders created by the closure's own compile check removed |

## 4. Git state (recorded in `validation_logs/closure_formation_20261204/`)

Branch `feature/langrobot-formation`, HEAD `e5237b62bdf159ca3875f5d9ff184494c52490c9`. Tracked diff vs HEAD: 22 files,
+2 156 / -150 (`git_diff_tracked.patch`, `git_diff_stat.txt`, `git_status_porcelain.txt`). Working tree classified per
file (`working_tree_origin.json`): **46 changes from this programme, 111 earlier uncommitted changes** (stabilisation /
validation phases, untouched here). Seven files contain both; this programme's own changes are separated in
`programme_diffs_of_mixed_files/` (swarm_mission, formation_cli, langrobot_msgs CMakeLists, regress.sh, probe.py from
their pre-edit backups; formation_manager relative to its pre-B-29 backup, which also contains the approved B-29 option (a);
swarm_sim.launch.py: only the two factory environment entries).

## 5. Evidence inventory (all retained; `evidence_sha256_manifest.txt`, 7 124 files)

| Location | Files | Size |
|---|---|---|
| `~/ackermann_ws/benchmark_results/tier1_20261204/` (stopped run) | 4 | 0.7 MB |
| `~/ackermann_ws/benchmark_results/tier1_reduced_20261204/` | 9 | 1.3 MB |
| `~/ackermann_ws/benchmark_results/tier2_20261204/` | 8 | 0.2 MB |
| `~/ackermann_ws/validation_logs/20261204/` (G15 integration, Tier 2 sessions, recovery analysis, pre-edit backups) | 1 066 | 5.9 MB |
| `~/ackermann_ws/validation_logs/20261203/` (stabilisation phase) | 6 037 | 54.0 MB |
| `~/.ros/langrobot_missions/20261204_*` (mission reports, 17 runs) | - | - |

The evidence lives outside the Git repository and exists only on this disk.

## 6. Remaining risks and owner decisions

Risks: transitions from a real column are fragile (spacing-dependent, noise-dependent); executed clearance can fall
below planned and the disc-based runtime guard does not bound the true rectangle gap; two_teams untested and diamond / v
recovery-only in Tier 2; older regression scenarios not re-run after the mission / manager changes; a failed recovery can
leave the swarm frozen without a software way out; start-up race B-27; simulation-only, single-seed evidence; large
amount of uncommitted work and evidence outside version control.

Decisions: approve (or reorder) the follow-up plan; the spacing-control / planner options (item 6); B-29 (deferred);
how to commit (this programme's changes separately from the earlier uncommitted work); where to archive the evidence.
