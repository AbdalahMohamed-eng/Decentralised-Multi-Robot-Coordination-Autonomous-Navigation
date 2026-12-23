# Formation assembly: report data (2026-12-19)

> Raw data named here (`results/`, `validation_logs/`, `benchmark_results/`) is not in this folder. It is in the tag `archive/formation-assembly` or on the development computer.

Self-contained tables for the report. Labels are kept: PLANNED = offline planner, not executed;
GAZEBO-EXECUTED = simulated run; the 8 runs were checked by the owner on 2026-12-19 from the Gazebo and RViz
screenshots; nothing is real-robot evidence. Every number comes
from the files named next to it (repo `feature/formation-assembly`, run folders under
`~/ackermann_ws/validation_logs/20261219/formation_cli_seed2_l2/`).

## 1. Which formation is fastest (layout 2)

Short answer: **on the test layout 2 there is no clear winner** among two_teams, double_column, column,
circle and v; cross, wedge and diamond are slower. Across the five layouts, v has the lowest median on layouts 1, 3
and 4, but its range overlaps the second-best formation on every layout.

| Layout 2 | PLANNED median [min-max] (offline, 10 noisy draws, as the mission plans) | GAZEBO-EXECUTED assembled from request (one run; checked by the owner 2026-12-19) |
|---|---|---|
| two_teams | 70.4 s [68.9-74.2] | 78.3 s |
| double_column | 70.5 s [69.0-74.2] | 76.8 s |
| column | 70.9 s [69.6-74.2] | 78.1 s |
| circle | 71.1 s [69.5-73.7] | 82.1 s |
| v | 71.5 s [69.5-74.9] | 75.8 s |
| cross | 76.0 s [72.6-79.6] | 81.3 s |
| wedge | 78.3 s [74.3-81.9] | 79.5 s |
| diamond | 87.7 s [71.0-93.0] | 93.0 s |
| row | INFEASIBLE | INFEASIBLE (not started) |

The PLANNED column is the planned makespan (from EXECUTING to the last robot parked): sources
`results/formation/offline_spread_after.json` and [OFFLINE_SPREAD.md]. The Gazebo column
is the time from the request to the start of the 10 s window in which every robot stayed in tolerance, so it
includes the 6-14 s planning delay: sources
`results/formation/gazebo_runs.csv` and [GAZEBO_RUNS.md](GAZEBO_RUNS.md). The first five planned ranges
overlap, so their order is not a result. One Gazebo run per formation is one random draw and ranks nothing.

## 2. Offline spread BEFORE vs AFTER (PLANNED)

All PLANNED (offline). Same 10 noise draws in every variant (base seed 20261219; the BEFORE run had 20 draws and
is cut to its first 10 with `spread_report --draws 10`). Full tables: [OFFLINE_SPREAD.md](OFFLINE_SPREAD.md).

| Variant (file) | Pairs with a spread | Spread smaller / larger | Median change of the spread (max-min) | Newly infeasible pairs |
|---|---|---|---|---|
| BEFORE: 1 reading, 1 plan (`offline_spread_before.json`) | 37 | reference | reference | - |
| margin 0.06 m, 1 reading, layout 2 only (`offline_spread_margin006_l2.json`) | 3 | 3 / 0 (only because most draws became infeasible) | -13.0 s | 5 (circle, column, cross, double_column, two_teams on layout 2) |
| 10 readings, 1 plan (`offline_spread_after.json`, `rows_first`) | 37 | 20 / 17 | -0.2 s | 0 |
| **10 readings, best of 2 (shipped; `offline_spread_after.json`, `rows`)** | 37 | **29 / 8** | **-3.8 s** | **0** |

Largest reductions (shipped vs BEFORE, layout 2): column 24.3 -> 4.6 s, two_teams 19.6 -> 5.3 s; diamond keeps a
wide range (26.3 -> 22.0 s). Largest increases: two_teams layout 3 (10.8 -> 20.9 s) and layout 1 (6.4 -> 10.7 s).
With 10 draws per pair the min-max range is itself uncertain; the owner chose 10 instead of 20 draws on
2026-12-19 to save time.

Interpretation: averaging the input does not remove the sensitivity, because even millimetres change the discrete
path search and the greedy delay search (CODE_REVIEW c). Taking the shorter of two plans cuts the long tail of
the distribution; it is a choice among plans that are all checked against the same safety distance.

### Per pair, shipped setting vs BEFORE (10 draws each)

Pairs compared: 37; spread smaller in 29, larger in 8, equal in 0; median change of the spread -3.8 s; newly infeasible: none.

| layout | formation | spread BEFORE [s] | spread AFTER [s] | change [s] | median BEFORE | median AFTER | infeasible draws BEFORE -> AFTER |
|---|---|---|---|---|---|---|---|
| 1 | circle | - | - | - | - | - | 10 -> 10 |
| 1 | column | 9.5 | 9.0 | -0.5 | 73.2 | 70.5 | 0 -> 0 |
| 1 | cross | 6.8 | 7.2 | +0.4 | 54.8 | 53.0 | 0 -> 0 |
| 1 | diamond | 9.4 | 8.7 | -0.7 | 65.2 | 64.3 | 0 -> 0 |
| 1 | double_column | 8.9 | 6.7 | -2.2 | 53.5 | 50.8 | 0 -> 0 |
| 1 | row | - | - | - | - | - | 10 -> 10 |
| 1 | two_teams | 6.4 | 10.7 | +4.3 | 68.5 | 66.0 | 0 -> 0 |
| 1 | v | 6.7 | 6.0 | -0.7 | 51.6 | 49.1 | 0 -> 0 |
| 1 | wedge | - | - | - | - | - | 10 -> 10 |
| 2 | circle | 8.1 | 4.2 | -3.9 | 71.8 | 71.1 | 0 -> 0 |
| 2 | column | 24.3 | 4.6 | -19.7 | 72.0 | 70.9 | 0 -> 0 |
| 2 | cross | 6.9 | 7.0 | +0.1 | 76.2 | 76.0 | 0 -> 0 |
| 2 | diamond | 26.3 | 22.0 | -4.3 | 92.0 | 87.7 | 0 -> 0 |
| 2 | double_column | 9.1 | 5.2 | -3.9 | 71.7 | 70.5 | 0 -> 0 |
| 2 | row | - | - | - | - | - | 10 -> 10 |
| 2 | two_teams | 19.6 | 5.3 | -14.3 | 71.8 | 70.4 | 0 -> 0 |
| 2 | v | 9.9 | 5.4 | -4.5 | 73.3 | 71.5 | 0 -> 0 |
| 2 | wedge | 13.0 | 7.6 | -5.4 | 81.3 | 78.3 | 0 -> 0 |
| 3 | circle | 14.8 | 9.9 | -4.9 | 72.0 | 72.2 | 0 -> 0 |
| 3 | column | 24.7 | 9.6 | -15.1 | 83.2 | 82.0 | 0 -> 0 |
| 3 | cross | 18.6 | 14.0 | -4.6 | 61.9 | 64.7 | 0 -> 0 |
| 3 | diamond | 15.5 | 14.8 | -0.7 | 73.7 | 71.5 | 0 -> 0 |
| 3 | double_column | 14.1 | 3.8 | -10.3 | 62.3 | 61.7 | 0 -> 0 |
| 3 | row | - | - | - | - | - | 10 -> 10 |
| 3 | two_teams | 10.8 | 20.9 | +10.1 | 68.0 | 67.9 | 0 -> 0 |
| 3 | v | 15.2 | 11.4 | -3.8 | 63.2 | 61.1 | 0 -> 0 |
| 3 | wedge | 13.0 | 9.5 | -3.5 | 67.5 | 64.5 | 0 -> 0 |
| 4 | circle | - | - | - | - | - | 10 -> 10 |
| 4 | column | 11.9 | 11.2 | -0.7 | 110.5 | 110.2 | 0 -> 0 |
| 4 | cross | 10.2 | 6.2 | -4.0 | 78.2 | 77.0 | 0 -> 0 |
| 4 | diamond | 14.9 | 5.4 | -9.5 | 100.9 | 97.5 | 0 -> 0 |
| 4 | double_column | 16.2 | 15.4 | -0.8 | 82.9 | 78.8 | 1 -> 0 |
| 4 | row | - | - | - | - | - | 10 -> 10 |
| 4 | two_teams | 17.2 | 13.1 | -4.1 | 87.0 | 85.6 | 0 -> 0 |
| 4 | v | 5.1 | 5.6 | +0.5 | 77.6 | 75.5 | 0 -> 0 |
| 4 | wedge | 5.2 | 6.9 | +1.7 | 89.9 | 87.9 | 1 -> 0 |
| 5 | circle | 9.4 | 8.4 | -1.0 | 70.7 | 68.2 | 0 -> 0 |
| 5 | column | 16.0 | 8.0 | -8.0 | 79.8 | 74.3 | 0 -> 0 |
| 5 | cross | 5.4 | 6.2 | +0.8 | 68.5 | 66.1 | 0 -> 0 |
| 5 | diamond | 11.5 | 7.9 | -3.6 | 73.0 | 65.9 | 0 -> 0 |
| 5 | double_column | 7.9 | 9.6 | +1.7 | 74.2 | 73.3 | 0 -> 0 |
| 5 | row | - | - | - | - | - | 10 -> 10 |
| 5 | two_teams | 17.3 | 12.1 | -5.2 | 73.5 | 68.2 | 0 -> 0 |
| 5 | v | 10.0 | 4.9 | -5.1 | 67.6 | 66.2 | 0 -> 0 |
| 5 | wedge | 17.4 | 12.0 | -5.4 | 76.8 | 66.2 | 0 -> 0 |

## 3. Gazebo runs (GAZEBO-EXECUTED, checked by the owner 2026-12-19)

| formation | end state | offline exact [s] | online plan [s] | offline range [s] | in range | planning delay [s] | moving [s] | assembled from request [s] | min footprint gap [m] | min obstacle gap [m] | collisions | RTF | wall [min] |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| row | INFEASIBLE | - | - | - | n/a | - | - | - | - | - | - | - | - |
| column | ASSEMBLED | 81.1 | 69.7 | 69.6-74.2 | inside | 9.3 | 68.8 | 78.1 | 0.318 | 0.155 | 0 | 0.114 | 16.1 |
| two_teams | ASSEMBLED | 84.4 | 69.2 | 68.9-74.2 | inside | 10.0 | 68.3 | 78.3 | 0.308 | 0.155 | 0 | 0.126 | 14.3 |
| diamond | ASSEMBLED | 68.7 | 85.0 | 71.0-93.0 | inside | 8.8 | 84.2 | 93.03 | 0.28 | 0.155 | 0 | 0.112 | 17.6 |
| cross | ASSEMBLED | 74.8 | 72.2 | 72.6-79.6 | below | 9.9 | 71.4 | 81.3 | 0.365 | 0.155 | 0 | 0.165 | 11.4 |
| double_column | ASSEMBLED | 69.4 | 69.1 | 69.0-74.2 | inside | 8.5 | 68.3 | 76.76 | 0.352 | 0.155 | 0 | 0.099 | 16.8 |
| v | ASSEMBLED | 69.1 | 68.7 | 69.5-74.9 | below | 6.9 | 68.9 | 75.8 | 0.339 | 0.155 | 0 | 0.148 | 12.3 |
| wedge | ASSEMBLED | 73.4 | 72.4 | 74.3-81.9 | below | 6.4 | 73.1 | 79.46 | 0.303 | 0.155 | 0 | 0.089 | 19.0 |
| circle | ASSEMBLED | 68.7 | 68.7 | 69.5-73.7 | below | 13.8 | 68.3 | 82.1 | 0.246 | 0.155 | 0 | 0.159 | 11.5 |
| cross | NOT_STARTED | 74.8 | - | 72.6-79.6 | n/a | - | - | - | - | - | - | - | - |
| double_column | NOT_STARTED | 69.4 | - | 69.0-74.2 | n/a | - | - | - | - | - | - | - | - |
| v | NOT_STARTED | 69.1 | - | 69.5-74.9 | n/a | - | - | - | - | - | - | - | - |
| wedge | NOT_STARTED | 73.4 | - | 74.3-81.9 | n/a | - | - | - | - | - | - | - | - |
| circle | NOT_STARTED | 68.7 | - | 69.5-73.7 | n/a | - | - | - | - | - | - | - | - |

- "offline range" is the AFTER spread (`results/formation/offline_spread_after.json`: 10 averaged readings, best of 2,
  10 draws of 2 cm raw noise). Four online plans (cross, v, wedge, circle) are **below** that range, by 0.4-1.9 s,
  and close to the exact-pose plan. Expected direction: the mission reads a low-pass-filtered fix (about 0.7 cm std,
  CODE_REVIEW.md finding h), so the modelled 2 cm noise is pessimistic. Against the BEFORE range
  (`offline_spread_before.json`, 20 draws) all eight online plans are inside.
- Planned makespan starts at EXECUTING. The planning delay (request -> EXECUTING) is listed separately; "assembled
  from request" = planning delay + moving time to the start of the 10 s hold window.
- NOT_STARTED rows: the first attempts of 13:14-13:16; the simulation lock was held by another session's
  simulation, so nothing was launched. The runs were repeated 14:11-15:29 on the same commit (rows above).
- Screenshots stay outside git (30 MB) in the run folders; SHA-256: `results/formation/gazebo_screens_sha256.txt`.

## 4. Ranking per layout by median (PLANNED, shipped setting)

- Layout 1: 1. v 49.1 s [45.1-51.1], 2. double_column 50.8 s [47.6-54.3], 3. cross 53.0 s [48.6-55.8], 4. diamond 64.3 s [59.4-68.1], 5. two_teams 66.0 s [60.1-70.8], 6. column 70.5 s [66.4-75.4]; INFEASIBLE: circle, row, wedge
  - No clear winner: v and double_column overlap within their min-max range. Overlapping neighbours: v/double_column, double_column/cross, diamond/two_teams, two_teams/column.
- Layout 2: 1. two_teams 70.4 s [68.9-74.2], 2. double_column 70.5 s [69.0-74.2], 3. column 70.9 s [69.6-74.2], 4. circle 71.1 s [69.5-73.7], 5. v 71.5 s [69.5-74.9], 6. cross 76.0 s [72.6-79.6], 7. wedge 78.3 s [74.3-81.9], 8. diamond 87.7 s [71.0-93.0]; INFEASIBLE: row
  - No clear winner: two_teams and double_column overlap within their min-max range. Overlapping neighbours: two_teams/double_column, double_column/column, column/circle, circle/v, v/cross, cross/wedge, wedge/diamond.
- Layout 3: 1. v 61.1 s [59.7-71.1], 2. double_column 61.7 s [59.4-63.2], 3. wedge 64.5 s [58.7-68.2], 4. cross 64.7 s [58.2-72.2], 5. two_teams 67.9 s [63.9-84.8], 6. diamond 71.5 s [58.4-73.2], 7. circle 72.2 s [63.0-72.9], 8. column 82.0 s [76.3-85.9]; INFEASIBLE: row
  - No clear winner: v and double_column overlap within their min-max range. Overlapping neighbours: v/double_column, double_column/wedge, wedge/cross, cross/two_teams, two_teams/diamond, diamond/circle.
- Layout 4: 1. v 75.5 s [72.6-78.2], 2. cross 77.0 s [73.2-79.4], 3. double_column 78.8 s [76.2-91.6], 4. two_teams 85.6 s [77.2-90.3], 5. wedge 87.9 s [83.6-90.5], 6. diamond 97.5 s [96.0-101.4], 7. column 110.2 s [100.6-111.8]; INFEASIBLE: circle, row
  - No clear winner: v and cross overlap within their min-max range. Overlapping neighbours: v/cross, cross/double_column, double_column/two_teams, two_teams/wedge, diamond/column.
- Layout 5: 1. diamond 65.9 s [63.8-71.7], 2. cross 66.1 s [62.8-69.0], 3. wedge 66.2 s [63.1-75.1], 4. v 66.2 s [64.0-68.9], 5. two_teams 68.2 s [65.0-77.1], 6. circle 68.2 s [63.3-71.7], 7. double_column 73.3 s [69.1-78.7], 8. column 74.3 s [71.0-79.0]; INFEASIBLE: row
  - No clear winner: diamond and cross overlap within their min-max range. Overlapping neighbours: diamond/cross, cross/wedge, wedge/v, v/two_teams, two_teams/circle, circle/double_column, double_column/column.

## 5. Limitations

- **Spacing.** The CLI accepts 0.70-3.0 m (owner decision 2026-12-19), the range the formation catalogue builds:
  0.70 m is its minimum centre distance, 3.0 m its largest spacing parameter. Outside it the CLI exits 2.
  Inside it the catalogue still refuses six combinations, reported INFEASIBLE with its reason (exit 3):
  column and two_teams with 6 or 7 robots at 3.0 m (rearmost slot beyond its 12 m extent limit), and circle
  with 3 or 4 robots at 0.70 m (ring radius below its 0.5 m minimum). CODE_REVIEW.md finding q.
- **Robot counts.** 2..7 in total; per formation see the parameter table. Only 7 robots have been run in Gazebo;
  fewer robots (generated robots.yaml / swarm config) is NOT VERIFIED.
- **Infeasible formations.** row on every layout (slot 6 at (0.00, -2.40) is 0.21 m from the pillar, 0.27 m
  required); wedge on layout 1 and circle on layouts 1 and 4 (no collision-free path for one robot). These are design
  limits; the clearances were not loosened. Per-pair reasons: OFFLINE_SPREAD.md.
- **Driving after assembly.** Only column and two_teams can drive as a formation (READY); the other formations are
  static (STATIC_HOLD, navigation refused).
- **Central planner.** Assignment, paths and schedule are computed centrally in the mission node, not decentralised.
- **Positioning.** Followers use simulated positioning (Gazebo ground truth + seeded Gaussian noise, low-pass
  filtered), not real localisation. The leader uses LiDAR + SLAM Toolbox.
- **Known map.** The planner uses the prior warehouse map (`prior_map.py`); a known map is required.
- **Tracking.** In the 2026-12-19 runs the largest cross-track error per run was 0.08-0.13 m and the final slot error
  at most 0.10 m (result.json `max_cross_track_m`, `slot_errors_gt_end`); the owner reports 0.10-0.37 m in earlier
  runs, against the 0.15 m tolerance.
- **Speed.** The simulation ran at 0.09-0.17 x real time in these runs (0.13-0.24 reported earlier); sessions take
  11-19 min of wall time.
- **Planning delay.** 6-14 s of simulated time pass between the request and EXECUTING (two plans in parallel); it is
  not part of the planned makespan.
- **Simulation only.** All results are simulated; nothing here is evidence of real-robot behaviour or safety.
