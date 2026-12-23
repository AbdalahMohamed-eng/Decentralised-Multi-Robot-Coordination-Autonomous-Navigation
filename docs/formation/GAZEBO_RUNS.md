# Gazebo runs: one assembly per formation

> Raw data named here (`results/`, `validation_logs/`, `benchmark_results/`) is not in this folder. It is in the tag `archive/formation-assembly` or on the development computer.

**Label: GAZEBO-EXECUTED, checked by the owner on 2026-12-19 from the Gazebo and RViz screenshots: all 8 assembled runs look right** (code at commit 16a6141; later commits are not verified in Gazebo).
The table generator (`gazebo_runs_report.py`) writes the unverified label; this line records the owner's check.

One run per formation is one random draw of the positioning noise: no ranking is claimed from these runs; the ranking uses the offline medians with their spread (OFFLINE_SPREAD.md). Simulated, not real-world.

Offline range compared against: `results/formation/offline_spread_after.json`.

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

## Per run

- **row** (INFEASIBLE): commit 16a6141cfd (dirty files 0), noise seed None (not recorded), priority rule -, assignment -, candidates -. Run folder `/home/abdalah/ackermann_ws/validation_logs/20261219/formation_cli_seed2_l2/20261219_122449_row_n7_sp0.8_l2`. Reason: slot 6 at (0.00, -2.40): obstacle clearance 0.21 m < required 0.27 m.
- **column** (ASSEMBLED): commit 16a6141cfd (dirty files 0), noise seed 2 (manifest), priority rule slot, assignment {"1": 0, "2": 5, "3": 1, "4": 2, "5": 4, "6": 3, "7": 6}, candidates [70.6, 69.7]. Run folder `/home/abdalah/ackermann_ws/validation_logs/20261219/formation_cli_seed2_l2/20261219_122450_column_n7_sp0.8_l2`; screenshots `/home/abdalah/ackermann_ws/validation_logs/20261219/formation_cli_seed2_l2/20261219_122450_column_n7_sp0.8_l2/session/screens`.
- **two_teams** (ASSEMBLED): commit 16a6141cfd (dirty files 0), noise seed 2 (launch.log), priority rule slot, assignment {"1": 0, "2": 5, "3": 1, "4": 2, "5": 4, "6": 3, "7": 6}, candidates [69.5, 69.2]. Run folder `/home/abdalah/ackermann_ws/validation_logs/20261219/formation_cli_seed2_l2/20261219_124132_two_teams_n7_sp0.8_l2`; screenshots `/home/abdalah/ackermann_ws/validation_logs/20261219/formation_cli_seed2_l2/20261219_124132_two_teams_n7_sp0.8_l2/session/screens`.
- **diamond** (ASSEMBLED): commit 16a6141cfd (dirty files 0), noise seed 2 (manifest), priority rule slot, assignment {"1": 0, "2": 4, "3": 2, "4": 1, "5": 5, "6": 3, "7": 6}, candidates [86.8, 85.0]. Run folder `/home/abdalah/ackermann_ws/validation_logs/20261219/formation_cli_seed2_l2/20261219_125624_diamond_n7_sp0.8_l2`; screenshots `/home/abdalah/ackermann_ws/validation_logs/20261219/formation_cli_seed2_l2/20261219_125624_diamond_n7_sp0.8_l2/session/screens`.
- **cross** (ASSEMBLED): commit 16a6141cfd (dirty files 0), noise seed 2 (launch.log), priority rule slot, assignment {"1": 0, "2": 3, "3": 6, "4": 5, "5": 2, "6": 1, "7": 4}, candidates [73.6, 72.2]. Run folder `/home/abdalah/ackermann_ws/validation_logs/20261219/formation_cli_seed2_l2/20261219_141108_cross_n7_sp0.8_l2`; screenshots `/home/abdalah/ackermann_ws/validation_logs/20261219/formation_cli_seed2_l2/20261219_141108_cross_n7_sp0.8_l2/session/screens`.
- **double_column** (ASSEMBLED): commit 16a6141cfd (dirty files 0), noise seed 2 (manifest), priority rule slot, assignment {"1": 0, "2": 6, "3": 1, "4": 2, "5": 3, "6": 4, "7": 5}, candidates [69.1, 81.7]. Run folder `/home/abdalah/ackermann_ws/validation_logs/20261219/formation_cli_seed2_l2/20261219_142406_double_column_n7_sp0.8_l2`; screenshots `/home/abdalah/ackermann_ws/validation_logs/20261219/formation_cli_seed2_l2/20261219_142406_double_column_n7_sp0.8_l2/session/screens`.
- **v** (ASSEMBLED): commit 16a6141cfd (dirty files 0), noise seed 2 (launch.log), priority rule slot, assignment {"1": 0, "2": 5, "3": 2, "4": 3, "5": 4, "6": 1, "7": 6}, candidates [68.7, 68.7]. Run folder `/home/abdalah/ackermann_ws/validation_logs/20261219/formation_cli_seed2_l2/20261219_144225_v_n7_sp0.8_l2`; screenshots `/home/abdalah/ackermann_ws/validation_logs/20261219/formation_cli_seed2_l2/20261219_144225_v_n7_sp0.8_l2/session/screens`.
- **wedge** (ASSEMBLED): commit 16a6141cfd (dirty files 0), noise seed 2 (manifest), priority rule slot, assignment {"1": 0, "2": 3, "3": 2, "4": 1, "5": 5, "6": 4, "7": 6}, candidates [72.4, 75.3]. Run folder `/home/abdalah/ackermann_ws/validation_logs/20261219/formation_cli_seed2_l2/20261219_145617_wedge_n7_sp0.8_l2`; screenshots `/home/abdalah/ackermann_ws/validation_logs/20261219/formation_cli_seed2_l2/20261219_145617_wedge_n7_sp0.8_l2/session/screens`.
- **circle** (ASSEMBLED): commit 16a6141cfd (dirty files 0), noise seed 2 (launch.log), priority rule front_first, assignment {"1": 0, "2": 3, "3": 6, "4": 1, "5": 5, "6": 2, "7": 4}, candidates [68.7, 68.7]. Run folder `/home/abdalah/ackermann_ws/validation_logs/20261219/formation_cli_seed2_l2/20261219_151647_circle_n7_sp0.8_l2`; screenshots `/home/abdalah/ackermann_ws/validation_logs/20261219/formation_cli_seed2_l2/20261219_151647_circle_n7_sp0.8_l2/session/screens`.
- **cross** (NOT_STARTED): commit 16a6141cfd (dirty files 0), noise seed None (not recorded), priority rule -, assignment -, candidates -. Run folder `/home/abdalah/ackermann_ws/validation_logs/20261219/formation_cli_seed2_l2/20261219_131433_cross_n7_sp0.8_l2`.
- **double_column** (NOT_STARTED): commit 16a6141cfd (dirty files 0), noise seed None (not recorded), priority rule -, assignment -, candidates -. Run folder `/home/abdalah/ackermann_ws/validation_logs/20261219/formation_cli_seed2_l2/20261219_131449_double_column_n7_sp0.8_l2`.
- **v** (NOT_STARTED): commit 16a6141cfd (dirty files 0), noise seed None (not recorded), priority rule -, assignment -, candidates -. Run folder `/home/abdalah/ackermann_ws/validation_logs/20261219/formation_cli_seed2_l2/20261219_131506_v_n7_sp0.8_l2`.
- **wedge** (NOT_STARTED): commit 16a6141cfd (dirty files 0), noise seed None (not recorded), priority rule -, assignment -, candidates -. Run folder `/home/abdalah/ackermann_ws/validation_logs/20261219/formation_cli_seed2_l2/20261219_131522_wedge_n7_sp0.8_l2`.
- **circle** (NOT_STARTED): commit 16a6141cfd (dirty files 0), noise seed None (not recorded), priority rule -, assignment -, candidates -. Run folder `/home/abdalah/ackermann_ws/validation_logs/20261219/formation_cli_seed2_l2/20261219_131537_circle_n7_sp0.8_l2`.

## Reading the table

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

## Screenshot check (Claude's reading of the images, before the owner's check of 2026-12-19)

- column: Gazebo start ~6 small robots distinguishable (tiny at default view); Gazebo end 5 of 7 visible, rear 2 below the image edge; RViz start/end: Displays panel takes half the window, the map view is cropped (column runs off the right edge).
- two_teams: Gazebo end 4 of 7 visible (front team + 1), the rest below the image edge; manifest noise_seed null (probe param read failed), launch.log shows "noise seed 2".
- diamond: Gazebo end shows 7 of 7 (last robot at the bottom edge, partly cut).
- cross, double_column, v, wedge, circle (first attempt 13:14-13:16): NOT STARTED, lock held by another session's mapscale simulation; folders kept, re-run later.
- cross: Gazebo end 7 of 7 (last robot at the bottom edge, partly cut).
- double_column: Gazebo end 7 of 7.
- v: Gazebo end 7 of 7.
- wedge: Gazebo end 7 of 7.
- circle: Gazebo end 7 of 7; RViz end: ring visible but the half-width view crops the left side and labels overlap.
- RViz images (all runs): default swarm.rviz (owner decision, commit 2246eeb); the Displays panel takes half the window and the formation is partly cropped.
