# Phase 2 close-out: warehouse mapping foundations (2026-12-19)

Status: **NOT CLOSED.** n=1, n=2 and the drive-through pass. **n=7 fails**: only 1 of 234 goals succeeded. The
cause is compute capacity (see "n=7"). The owner decides how to proceed.

Scope (owner, 2026-12-19): functional checks on the warehouse only, which is not an experiment. The factory is
not part of the Phase 2 done criteria. Evidence: `docs/TEST_RESULTS.md` sections 5c-5i; run folders under
`validation_logs/20261219/`. Every result here is GAZEBO-EXECUTED unless it is marked offline. The owner has not
yet checked these runs in RViz, so under CLAUDE.md §1 none of them counts as "verified" yet.

## What Phase 2 delivered

| Area | What | Default |
|---|---|---|
| World | `worlds/warehouse.sdf`, narrow passages (worlds.yaml `passages`), `eval/check_worlds.py` | - |
| Start layouts | `config/start_layouts.yaml`, `langrobot_mapscale/layouts.py`; layout hash in the manifest | - |
| Unknown environment | no runtime node reads a world file, prebuilt map or ground truth: `test/test_runtime_priors.py` (AST + launch audit) | enforced |
| Merge canvas | grows with the union of the robots' local maps (`logic.grow_canvas`); no per-world bounds | on |
| Planning map | `/map_planning`: gap-filled copy for reachability only (`logic.gap_fill`) | `planning_map:=false` |
| No-return clearing | rays with no return in raw and filtered scans cleared as free in `/map_planning` only (`logic.clear_no_return`); scans wait for the TF of their stamp | `clear_no_return:=false` |
| Abort black-list | an ABORTED frontier is black-listed for that robot by frontier key | `abort_blacklists_frontier:=false` |
| Black-list expiry | a failed goal area is forgotten after this time even without a success (`alloc.GoalAreaBlacklist`) | `blacklist_expiry_s:=0.0` |
| Boot / nudge | `scan_limited`: start-up (2 m) and nudge (0.7 m) creeps only as far as the first scan shows free, minus stopping distance + 0.3 m; skipped under 0.5 m; reverse fallback from the rear of the same scan; through the ultrasonic supervisor | `boot_mode:=fixed_2m` |
| Allocator speed | `alloc.find_frontiers`: one-pass replacement, output identical on 264 saved warehouse maps; mean 2.660 s -> 0.013 s | always |
| Drive-through | verdict: crossed + clearance >= 0.5 m + end within 0.25 m of the last planned path end; distance to the requested goal logged | - |
| Tooling | `eval/sequence.sh` (one sim at a time, exit codes, load log), manifest machine load, `diagnostic_fixed_canvas` (diagnostic only) | - |

Every new behaviour is behind a parameter whose default reproduces the earlier behaviour. The exception is
`find_frontiers`, whose output is identical (tested). Offline tests: 88 passed.

## Configuration for every strategy from Phase 3 on ("best settings")

| Setting | Value |
|---|---|
| world | `worlds/warehouse.sdf` |
| layout | `spread` |
| planning_map | `true` |
| clear_no_return | `true` (simulation assumption, see limitations) |
| abort_blacklists_frontier | `true` |
| blacklist_expiry_s | `120.0` |
| boot_mode | `scan_limited` |

```bash
bash eval/rviz_check.sh <run_dir> <n> 300 world:=warehouse layout:=spread planning_map:=true clear_no_return:=true abort_blacklists_frontier:=true blacklist_expiry_s:=120.0 boot_mode:=scan_limited
```

## Functional checks (warehouse, best settings, 300 s)

Pass rule: the run starts cleanly; every robot gets and completes goals; coverage grows; 0 collisions; no robot
sits idle for long while frontiers remain.

| Check | Run folder (phase2_final/) | load1 at start | Coverage | Goals S / R / A | Collisions | Idle share | Longest IDLE wait | Allocator tick | Wall/sim | Result |
|---|---|---|---|---|---|---|---|---|---|---|
| n=1 | n1b_warehouse_best_final | 1.84 | 31.47 % | 24 / 0 / 0 | 0 | 0.39 | 2.0 s | 0.35 s | 1.01 | PASS |
| n=2 | n2b_warehouse_best_fastfrontiers | 1.41 | 45.29 % | 36 / 4 / 1 | 0 | 0.35-0.44 | 3.5 s | 1.01 s | 1.06 | PASS |
| drive-through | drive_through_b | 8.53 | rack_door: crossed, clearance 0.70 m, 0.245 m to path end (0.306 m to goal); corridor: 0.75 m, 0.242 m (0.298 m) | | | | | | | PASS |
| n=7 | n7_warehouse_best | 1.49 | 37.02 % | 1 / 167 / 66 | 0 (2 near) | 0.51-0.70 | 5.5 s | 5.43 s wall | 8.39 | **FAIL** |

Notes:
- The idle share includes WAIT before the start and a 3 s SETTLE after every goal. The longest wait for a new goal is
  the starvation measure. Before the extraction fix it was 14.0 s at n=2 (n2_warehouse_best, 65-67 % idle).
- Drive-through: the controller stops as soon as it is within its own 0.25 m tolerance of the path end, so the
  "end within 0.25 m of the path end" part almost always passes (margins 5-8 mm). The informative parts are
  crossing and clearance.
- n=2 shows that the boot reverse fallback works: robot2's forward nudge had 0 m free, so it backed out 0.7 m.

### n=7
All 7 robots started cleanly and coverage grew to 37 % without collisions. But 167 goals were REJECTED
("no Nav2 path") and 66 ABORTED ("Controller patience exceeded" after "Unable to transform robot pose").

Root cause: SLAM fell behind. Example, robot4: Nav2 asked for `map -> robot4/odom` at t=42.1 s, and the newest
transform was from t=37.9 s. Nav2 accepts 0.5 s of staleness (`transform_tolerance`, leader_nav2_params.yaml).

The machine was saturated: load 47-61 on 8 threads. CPU in % of one core:
- Python nodes, all instances: team_awareness 121, record 46, merger 38, explorer 30, allocator 27,
  separation_guard 16.
- ps snapshot: rviz2 53, ign gazebo 48.

The earlier factory n=7 runs (validation_logs/20261218/comparison.md) also ran at 98-100 % CPU, wall/sim
6.9-7.6, but there goals succeeded. The warehouse's larger area adds SLAM work, and the best settings add merger
work.

The allocator itself is not the bottleneck: extraction averaged 0.67 s, and a 5.43 s wall tick is about 0.65 s of
simulated time at a wall/sim ratio of 8.39.

Options. Each needs the owner's decision, because each touches protected config or the verification setup:
1. Run n=7 headless: no RViz, recorder screenshots only. This saves about 1 core.
2. Generate a SLAM config at launch time with a lower processing load (e.g. throttle_scans,
   map_update_interval).
3. Raise Nav2 `transform_tolerance` in the generated per-robot config. This hides the lag rather than fixing it.
4. Run Gazebo at a lower real-time factor, so SLAM can keep up in simulated time.
5. Accept n=7 as not feasible on this laptop and run it on a bigger machine.

## Known limitations
- **Known start poses are the one remaining prior.** The merge, team awareness and the spawn TF use them.
  Removing them is Phase 8 (registration), which the owner will decide later.
- **No-return = free is a simulation assumption.** clear_no_return treats a ray with no return within 10 m as
  free in `/map_planning`. In the simulation a missing return means nothing was there. On real hardware, glass,
  black surfaces and specular reflections also give no return. Slam_toolbox's own map is not changed.
- **Run-to-run variation is about +-10 percentage points.** Warehouse spread n=2 300 s, same settings
  (planning_map + abort black-list): 12.08, 30.82, 29.39 % with the growing canvas and 22.05, 31.96 % with the
  diagnostic fixed canvas (mean 24.1 +- 10.4 and 27.0 +- 7.0). Gazebo noise is not seeded. A single run is not a
  result; Phase 3 comparisons need repeated runs.
- **Scan skip rate (clear_no_return):** 0.6 % at n=1 and n=2 on the final code (0 for missing TF). At n=7 the TF
  lag would make most scans wait, and those older than 2 s are skipped. The age cap (map -> odom correction older
  than 0.5 s is refused) was added after the n=7 run and has not run in Gazebo.
- **All results come from one world (the warehouse).** No other world was tested in Phase 2.
- **Not every run used the final code.** n=2 and the drive-through ran before the map -> odom age cap was added.
  That code path was never used at n=2 or n=1 (odom_composed 0 and 2 poses).
- **The factory was not re-checked** after these changes. The factory runs made before the change of plan are
  kept in `validation_logs/20261219/closeout2/`, not used.

## Wall-clock estimate: n=7, warehouse, 1200 s
From n7_warehouse_best: 2524.6 s of wall time for 301 s of simulated time, so wall/sim = 8.39 (load 1.49 at the
start, so the timing counts). For 1200 s of simulated time that is 1200 x 8.39 = **10,068 s, about 2.8 h**, plus
about 2.5 min of start-up and scoring (2671 s wall for the whole run folder).

The ratio is not expected to stay constant: the map grows and so does SLAM's work. This assumes the same machine
and that nothing else runs. The run currently does not work at n=7, so this time would buy no valid result until
the n=7 failure is fixed.
