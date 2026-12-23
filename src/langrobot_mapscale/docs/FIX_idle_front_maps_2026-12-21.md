# Fix: idle robots, front wall behind the leader, map files (2026-12-21, noon)

UNVERIFIED IN GAZEBO. Written in a cloud session from the run `n7_depot_secdiv_rtf0.2_rearfix`
(COMPLETED at 262 s, 99.28 %, 0 collisions). Offline: 166 tests pass (test_alloc.py and test_mapscale.py
need langrobot_formation installed and were not run in the cloud).

## 1. Idle robots (strategy sector_division)

Evidence (allocator.json, sector_switches): robots 5 and 7 had no region from 123 s to 137 s, robots 1 and 3
from 244 s to the end, all with "every open region has a helper". no_work ticks: robot5 209, robot7 195,
robot2 177. Cause: at most one helper per region.

Change (`sector_division.DivisionState.update`): the first helper rule is unchanged. When no region is free,
an idle robot may join an open, not stalled region with fewer than `max_helpers` helpers, where its share
`unknown_m2 / (robots working there + 1)` is at least `share_min_m2`. It picks the largest share, with ties
broken by distance. Switch events get `shared: true` and `share_m2`.

New launch args (PROVISIONAL, recorded in the manifest):
- `div_max_helpers` default 2 (1 = the old rule; use it for an A/B comparison)
- `div_share_min_m2` default 10.0 m2 (about the unknown left when a depot region of ~56 m2 counts as DONE)

## 2. Front wall "seen" behind the leader

Evidence (division.json): divide at 54 s with `front_source: lidar_range` (21.51), corrected at 65 s
(21.98, seen). `seen` was true for ANY sighting, while `_front_now` used it only if it was ahead of the leader.
Change: `_maybe_redivide` counts a sighting only if `u_front_seen > u_lead`. Expected: one division at ~65 s
with the seen front and no correction. Test: `test_a_return_behind_the_leader_is_not_the_front_wall` (it fails
on the old code).

## 3. Map files not saved

Evidence (maps/map_saver.log): robots 4, 6 and 7 got "Failed to spin map subscription" after 2 s. The others took
1.1–1.7 s. Nav2 Humble `map_saver_cli` waits `save_map_timeout` = 2.0 s (double, seconds).
Change (`eval/rviz_check.sh`): `-p save_map_timeout:=10.0`, two tries, outer timeout 40 s.
`meta.txt` says "(2 tries)" if both fail.

## Also fixed in the record (no behaviour change)

`rviz_check.sh` passed `measure_timeout_s` and `div_depart_timeout_s` to the manifest as 60.0. The launch
defaults have been 150.0 since 2026-12-20, so the manifest recorded wrong values. Both are now 150.0.
`div_rear_keep_clear_m` (1.5) is recorded too.

## Comparison rule (CLAUDE.md section 5)

This run changes two behaviours (2 and the helper rule). For a clean comparison, run once with
`div_max_helpers:=1` (front fix only) and once with the default 2.
