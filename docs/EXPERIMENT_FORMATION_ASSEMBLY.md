# Experiment: which formation do 7 robots assemble into fastest?

**Status: design only. NOT RUN in Gazebo.** Decisions taken with the developer on 2026-12-18.

## 1. Question
Starting from scattered positions in the warehouse, which formation gets all 7 robots into their slots and
stable in the least time, and at what cost in path length, safety and replanning?

## 2. Existing code (in `~/ackermann_ws/formation_dev`, not yet in this repo)
`formation_geometry.py` (registry via `@formation`: column, grid, circle, teams, abreast; slot 0 = leader;
slots in leader-path coordinates; limits: centre distance ≥ 0.70 m, width ≤ 1.8 m, depth ≤ 7.5 m,
min turn radius 0.60 m), `assembly_planner.py` (kinodynamic planner), `multi_robot_assembly.py`
(slot assignment, timed paths, schedule with `makespan`), `fleet_logic.py`, tests `test_formations.py`,
`test_multi_assembly.py`. Reuse these. Do not write a second planner.

## 3. Formations to compare
Column, line abreast, grid (2 columns), circle: already registered. **To add** with the same decorator:
wedge/V, diamond, and (optional "other") echelon (staggered diagonal) and double column. Each new shape
must pass the existing geometry checks (spacing, width, depth, turn radius); a shape that cannot be
built is reported as infeasible, not silently dropped. Circle and diamond are likely infeasible or slow
for Ackermann robots at this spacing; that is a finding, not a failure.

## 4. Controlled setup
| Item | Setting |
|---|---|
| World | warehouse (same as the mapping tests), same SDF hash |
| Start layouts | **5 fixed scattered layouts** stored in `experiments/formation/start_layouts.yaml` with a SHA-256: 7 collision-free poses (x, y, yaw) spread over free warehouse space, min separation ≥ 1.0 m, away from walls |
| Reset | **every trial starts a fresh simulation** from the layout; never reuse a world left in the end state of the previous formation |
| Order | formations randomised within each layout (guards against drift or thermal effects), recorded |
| Leader | same robot ID is leader in every trial; same assignment policy |
| Target | formation anchor pose fixed per layout so only the *shape* changes |
| Repeats | 5 layouts × 3 repeats × formations (≈ 6) ≈ 90 trials |

## 5. Definitions
- **t0:** the assemble command is sent.
- **Assembled:** every robot within 0.15 m and 15° of its slot, continuously for 3 s. Assembly time = first
  such instant − t0. Timeout 300 s sim → trial recorded as FAILED (no time), counted separately.
- Also record: per-robot and total path length, last-robot-to-arrive ID, replans, minimum robot-robot gap,
  collisions, concurrency, CPU/RTF.

## 6. Analysis
Layouts are shared across formations, so compare **paired** per layout (mean ± std over repeats, then
rank by mean over layouts; Friedman/Wilcoxon on the 5 layouts is the honest test, and 5 is small, so say so).
Report failures with the time-to-success table, not instead of it.

## 7. Cheap pre-filter (planned time, NOT Gazebo)
`Schedule.makespan` from the existing planner gives a planned assembly time per (layout, formation)
without simulation. Use it to prune obviously infeasible shapes and to predict the ranking, then check the
prediction against Gazebo. Never report planned times as measured times.

## 8. Runtime estimate
At the observed 7-robot wall/sim ratio (~7) a 90 s assembly costs ~10 min wall. 90 trials ≈ 15 h. Plan an
overnight batch or reduce to 3 layouts first.

## 9. Acceptance (Gazebo + RViz)
Each formation visible in RViz as slot markers; scattered start shown; assembly completes or fails with a
logged reason; manifest per trial. All rows NOT RUN until evidence exists.
