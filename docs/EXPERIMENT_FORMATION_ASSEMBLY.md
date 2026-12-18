# Experiment: which formation do 7 robots assemble into fastest, from scattered starts?

**Status: design only; NOT RUN.** Rewritten 2026-12-18 after reading the developer's own results on branch
`feature/langrobot-formation` (`docs/formations/FORMATION_RESULTS.md`, `docs/validation/TIER2_GAZEBO_RESULTS.md`,
`FORMATION_PROGRAMME_CLOSURE.md`). The first version of this file proposed adding formations and a planner that
already exist. Figures below are quoted from those documents; they were not re-verified here.

## 1. What already exists (do not rebuild)

| Item | State |
|---|---|
| Catalogue | 22 formations (21 + custom): column, row, wedge, arrow, v, inverted_v, diamond, circle, semicircle, cross, grid, square, rectangle, staggered, echelon_left/right, double/triple column, two/three teams, two_teams_side. `inverted_v` is not assemblable |
| Feasibility + planner | `formation_catalog`, `formation_feasibility`, `multi_robot_assembly`; scattered vs column starts; conditions open, main aisle, narrow aisle, dense, **warehouse** |
| Tier 1 (PLANNED, not Gazebo) | 476 trials, seeds 1-4, audit PASS, 0 footprint violations; scattered starts are seeded and reproduced identically across processes |
| Tier 2 (GAZEBO-EXECUTED, lean) | 22 trials: 12 PASS, 3 FAIL, 7 BLOCKED, 0 serious safety failures. All transitions start **from an assembled column**, not from scattered robots |
| Isolation | `regress.sh` / `sim_run.sh` run one fresh headless 7-robot sim at a time |

## 2. What the existing results say about "fastest" (PLANNED, scattered start, 4 seeds)

Planned assembly time, mean ± sd (s). Open area / warehouse:

| Formation | open | warehouse |
|---|---|---|
| cross | 51.5 ± 8.0 | 54.8 ± 1.9 |
| double_column | 54.7 ± 9.7 | 55.2 ± 5.0 |
| v | 55.6 ± 10.9 | 53.2 ± 5.5 |
| diamond | 56.5 ± 13.3 | 61.1 ± 4.9 |
| two_teams | 61.9 ± 11.7 | 63.3 ± 8.3 |
| column | 66.6 ± 9.2 | 66.3 ± 4.3 |

Honest reading: the spread between formations (about 15 s) is no larger than the seed-to-seed spread (2-15 s), so
with four seeds only "column and two_teams are slowest" is suggestive; the order of the top four is not
established. These are planned, not executed times. Executed times differ: A-04 planned 18.2 s, executed 40.6 s;
A-05 16.4 vs 17.7 s; C-03 14.1 vs 15.5 s; G15f column to V 21.7 vs 25.2 s. Planned feasibility in the warehouse from a
scattered start (seed 1): row and echelon_right are **not assemblable** (0), most others are.

## 3. What is missing (this experiment)

1. **Gazebo-executed assembly time from scattered starts, per formation, in the warehouse.** None exists:
   Tier 2 never starts from scattered robots, and two_teams, diamond and v were never executed as a normal
   assembly.
2. A measured-vs-planned comparison per trial (same starts as Tier 1), so the planned ranking can be tested.
3. More than four layouts if a ranking is to be claimed.

## 4. Design (reuse the existing harness, add one trial type: "assemble from scattered")

| Item | Setting |
|---|---|
| World | warehouse |
| Formations | requested: column, row (line abreast), wedge, v, diamond, circle; plus Stage C picks cross, double_column; control two_teams. Row is expected infeasible in the warehouse: run the planner check, record "infeasible", do not hide it |
| Start layouts | the existing seeded scattered starts of Tier 1 for the warehouse, seeds 1-4 plus seed 5 (new), same for every formation; file + SHA-256 in the manifest |
| Fresh start | every trial is a fresh `regress.sh` session from the layout; never reuse the end state of the previous formation; order randomised within a layout and recorded |
| Same anchor / leader / policy | identical across formations (only the shape changes) |
| Repeats | 1 per (layout, formation) first; add repeats only where results are close |
| Definitions | t0 = assemble command; assembled = all 7 within the existing slot tolerance (0.15 m, existing heading policy) and held 3 s; timeout -> FAILED, reported separately |
| Metrics | executed assembly time, planned time (Tier 1 same start), total path, min outline gap (ground truth), collisions, correction passes, replans |
| Analysis | paired by layout; report mean ± sd and per-layout ranks; with 5 layouts say the ranking is indicative only |

## 5. Cost
8 formations x 5 layouts = 40 sessions. Tier 2 sessions took roughly 10-30 minutes of wall time each with several
trials per session; a single assembly per session should be shorter. The earlier "15 hours" figure came from the
mapping runs' 7x wall/sim ratio and does not apply to this harness. Measure one session first, then decide.

## 6. Known risks (from the developer's own review)
Start-up race B-27 (a session can fail to start; re-run once under the approved policy); executed clearance can fall
below planned (A-04: 0.177 m vs >= 0.20 m planned); a failed recovery can leave the swarm frozen. Assembly from
scattered starts avoids the column-spacing planner fragility seen in A-02, A-03, C-04, but that is a prediction,
not a result.

## 7. Acceptance (Gazebo + RViz evidence per CLAUDE.md s.1)
Each trial: slot markers visible in RViz, assembled or failed with a logged reason, manifest. All rows NOT RUN.
