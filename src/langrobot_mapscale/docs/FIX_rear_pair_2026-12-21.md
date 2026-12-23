# Fix: the rear pair is not boxed in, and the division does not wait for robot 6

Written 2026-12-21 ~11:30 from the owner's cloud chat after the two night runs
(validation_logs/20261221/sector_division/*_night). Offline only: UNVERIFIED IN GAZEBO.

## Night runs (FUNCTIONAL CHECKS, headless, depot, assembled column 0.8 m, nav_speed 0.45, 300 sim s)
| run | wall/sim | coverage | 75 % at | 90 % at | collisions | TF lag | division at | front |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| rtf 0.1 | 10.23 | 95.46 % | 88 s | 158 s | 0 | pass | 102 s | 22.07 m (seen) |
| rtf 0.2 | 5.62 | 94.49 % | 64 s | 199 s | 0 | pass | 106 s | 22.02 m (seen) |
The front fix of 2026-12-20 works (true front 22.19 m, bands 7.44 m). rtf 0.2 halves the wall time with TF lag
passing, but map_saver failed for /map, robot2, robot3, robot6 at the end of that run (not investigated).

## What was still wrong
1. robot7 reversed to 0.43 m from the rear wall, robot6 stopped 0.5 m in front of it; its nudge needs 0.7 m: robot7
   was boxed in for the whole run (path 2.5 m, 17 goals 'no Nav2 path'); robot6 path 2.6 m.
2. The division waited for robot6's rear report, which can never see the wall (robot7 is behind it): 90 s timeout;
   the front was already seen at ~80 s.
3. NOT FIXED HERE: robots 4/5 drove 8.7 m with the train, then every frontier goal was ABORTED (robot5 3/3, goals
   ~4 m sideways of the centre line at ~90 deg). Check the Nav2 logs of robot4/5 for the abort reason (controller /
   Ackermann turning room) before the next change.

## What changed
- measure.TrainCreep `keep_clear_m` (reverse only): the rear robots stop reversing with >= `div_rear_keep_clear_m`
  free behind them (launch arg, default 1.5 m, PROVISIONAL: 0.7 m nudge + margin). explorer param
  `boot_reverse_keep_clear_m` (0 = old behaviour).
- sector_division._maybe_redivide waits only for the REARMOST robot's rear report (or the timeout).
  Event field `rear_timeout` = the rearmost report is missing; new `rear_missing` lists missing reports.
- Tests: test_measure.py (keep-clear), test_division_runtime.py (no wait for robot6). Cloud: 161 passed.
