# Tier 1 reduced experiment design

> Raw data named here (`results/`, `validation_logs/`, `benchmark_results/`) is not in this folder. It is in the tag `archive/formation-assembly` or on the development computer.

**Status: approved as written by the owner on 2026-12-04 and executed** (`benchmark_results/tier1_reduced_20261204/`,
476 PLANNED trials, 09:48-10:10; results in FORMATION_RESULTS.md §3). The sections below are the design as approved
(the runtime estimate of 55-115 min proved pessimistic: 22 min wall).

All Tier 1 results are **PLANNED** (real generator, feasibility check and multi-robot planner; nothing executed).
Formation algorithms, safety margins and checks are unchanged by this redesign: only the experiment matrix changes.

## 1. The stopped 5,280-trial run (kept as reference evidence)

| Item | Value |
|---|---|
| Directory | `~/ackermann_ws/benchmark_results/tier1_20261204/` (not modified; `STOPPED.txt`, `PRESERVED_SHA256.txt` added) |
| Stopped | 2026-12-04 09:41 by the owner's request (SIGINT to the process group, exited cleanly) |
| Completed trials | **924 of 5,280**: 924 valid JSON records, 0 duplicate keys, all labelled PLANNED |
| Coverage | condition `open` only; 11 formations complete (80 trials each: arrow ... rectangle), row 44 of 80; nothing for the other 10 formations or the other 4 conditions (matrix order) |
| Throughput (measured) | 924 trials in 108 min wall with 6 worker processes = **7.0 s wall per trial**; CPU per trial mean 41.9 s, median 24.0 s, max 746 s; feasible trials 24.9 s CPU, infeasible 103.7 s (every anchor and priority order is tried) |
| Original configuration | `config.json` (5,280 trials) kept unchanged |

Findings from the 924 trials that shape the reduced design:

| Variable | Effect (open condition) | Consequence |
|---|---|---|
| seeds | 40 of 93 configurations have mixed outcomes across the 10 seeds; the seed-1 outcome equals the 10-seed majority in 90 of 92 complete configurations | one seed is representative for **screening**; repetitions are needed to measure **consistency** (Stage C) |
| orientation 90 deg | feasibility 0.89 -> 0.67, CPU 22 s -> 62 s | a real effect: kept as one explicit variation (Stage B), not in every combination |
| scale 1.25 | feasibility 0.72 -> 0.85 | kept as an explicit spacing variation in three conditions |
| start | column 0.67, scattered 0.90 | both kept everywhere (they test different tasks: transition vs first assembly) |

## 2. Staged design

Fixed for every stage: formations = the 21 catalogue types + the custom example (22); conditions and sites as in
FORMATION_BENCHMARKING.md (open, main_aisle, narrow_aisle in `factory.sdf`; dense in `factory_dense.sdf`; warehouse
in `warehouse.sdf`); start distributions `column` (transition from a 0.8 m column at the site, anchor 0-6 m ahead) and
`scattered` (first assembly from seeded random poses, identical for every formation); deterministic CRC32 seeds;
the same seed means the same start poses for every formation (fair comparison).

### Stage A - catalogue screening (all 22 formations)

| Part | Matrix | Count |
|---|---|---|
| A1 geometry (no planner, milliseconds) | 22 formations x scale {1.0, 1.25} x orientation {0, 90 deg}: validity, complete-footprint overlap and gaps, centre clearance, dimensions, drivability | 88 shape checks (not planner trials) |
| A2 basic feasibility | 22 formations x condition `open` x start {column, scattered} x seed 1, scale 1.0, orientation 0 | **44 trials** |

Pass rule: geometry valid at both scales (orientation 0) **and** assemblable from at least one start in A2.
Column and two_teams always continue as controls, whatever their result. Every excluded formation is recorded with the
reason (geometry problem or limiting constraint).

### Stage B - environment comparison (formations that passed A, N_A <= 22)

Per formation, seed 1:

| Variation | Conditions | Starts | Scale | Orientation | Trials |
|---|---|---|---|---|---|
| environments | open, main_aisle, narrow_aisle, dense, warehouse | column, scattered | 1.0 | 0 | 10 (2 of them = Stage A records, reused, not re-run) |
| spacing | open, main_aisle, dense | column | 1.25 | 0 | 3 |
| orientation | open | column | 1.0 | 90 deg | 1 |

New trials per formation: 12. **Stage B = 12 x N_A new trials** (at most 264).
Difficult environments are not removed: narrow_aisle and dense stay for every formation even if most fail there.

### Stage C - robustness (6 formations)

Candidates: **column and two_teams (controls)** + **4 static formations** chosen from the Stage B results by this rule,
fixed now, before the data exist:
1. eligible: feasible in at least 3 of the 5 conditions (scale 1.0, orientation 0, either start) with no footprint
   violation (hard constraint);
2. Pareto filter on (conditions feasible max, mean planned makespan min, mean total path min, mean minimum footprint
   gap max, mean minimum obstacle gap max, mean planning CPU min) - no single weighted score;
3. at most one formation per geometric family (lanes: double/triple column, staggered, echelons; V family: v,
   inverted_v, arrow, wedge; blocks: grid, square, rectangle, diamond; rings: circle, semicircle; teams: two_teams_side,
   three_teams; others: row, cross, custom_example), so the four test different planning challenges; if fewer than 4
   are Pareto-optimal, the next by conditions-feasible, then by smaller mean makespan.
The selection inputs and the decision are written to `selection.json` before Stage C runs.

| Matrix | Count |
|---|---|
| 6 formations x 5 conditions x 2 starts x seeds {2, 3, 4} (seed 1 = Stage B, reused), scale 1.0, orientation 0 | **180 new trials** |

Consistency is measured over 4 seeds (1-4) per formation x condition x start: feasibility rate, and mean / sd / min /
max of makespan, total path, minimum footprint gap, minimum obstacle gap, planning time.

## 3. Exact count and runtime

| Stage | New planner trials |
|---|---|
| A2 | 44 |
| B | 12 x N_A (N_A = formations passing A, 2 <= N_A <= 22) |
| C | 180 |
| **Total** | **224 + 12 N_A: between 248 (N_A = 2) and 488 (N_A = 22)** |

Expected: with the measured open-condition feasibility (only `inverted_v` and `circle` below 0.6 in the 924 trials),
N_A is likely 18-22, i.e. **440-488 trials**.

Runtime from the measured throughput (7.0 s wall per trial in `open`, 6 workers); the aisle, dense and rotated trials
are expected to be slower because infeasible trials cost about 4 times more CPU: assume 7-14 s per trial ->
**about 55-115 minutes** for the whole design (A: ~5 min, B: ~35-70 min, C: ~20-40 min). No Gazebo during the run.

## 4. What was removed from the 5,280-trial matrix, and why

| Original | Reduced | Reason |
|---|---|---|
| 10 seeds for every combination | 1 seed in A and B, 4 seeds in C | seed 1 equals the 10-seed majority in 90/92 configurations: screening needs one seed; consistency is measured where it matters (selected candidates, every condition) |
| scale {1.0, 1.25} in every condition and start | 1.25 in open, main_aisle, dense, column start | the spacing effect is shown in an open, a constrained and an obstacle-dense place; the narrow aisle is width-limited, larger spacing only removes formations there |
| orientation 90 deg in open for both starts and scales | open, column start, scale 1.0 | one explicit test of the measured orientation effect |
| all formations in all conditions | formations failing Stage A stop after A (recorded with reason) | a formation that cannot assemble in the open area at seed 1 from either start does not yield comparisons elsewhere; the two controls always continue |
| ranking by a weighted score | Pareto filter + per-metric tables + consistency | the owner's requirement: no single weighted score; safety and feasibility stay hard constraints |

The `factory_dense.sdf` deployment lane (x 6 +- 1.3 m, y 1.0-9.2 m kept free so the swarm can form its first column)
is disclosed with every dense result: it keeps the column's own footprint clear and can favour column-like shapes.

## 5. Audit requirements (updated)

1. Per stage: the expected key set is computed from this document; every key present exactly once (no duplicates, none
   missing, none unexpected); reused Stage A / B records referenced by key, never copied as new trials.
2. Every record labelled PLANNED; infeasible and excluded trials represented explicitly (level, first problem, limiting
   constraint category).
3. Start configurations reproducible in two separate processes (sampled keys).
4. Final summary and stage tables recomputed from the per-trial file and compared with the written files.
5. Determinism cross-check: Stage A / B / C records whose key also exists in the stopped 924-trial run must have the
   same level and assemblable outcome (timings may differ).
6. Stage transitions documented: Stage A pass / exclusion list with reasons; Stage C `selection.json` (inputs, Pareto
   set, family rule, decision).
7. Statistics: feasibility overall / by condition / by formation / by start; limiting constraints; planning CPU and wall
   time; planned makespan, total and maximum path; minimum footprint and obstacle gaps; per-seed mean / sd / min / max
   (Stage C).

## 6. Implementation needed after approval

`formation_benchmark.py`: a `--design reduced` matrix builder (stages, reuse by key, selection rule, `selection.json`)
and the audit extension; output in a **new** directory `~/ackermann_ws/benchmark_results/tier1_reduced_<date>/`.
No change to formation generation, feasibility, planner or safety code.
