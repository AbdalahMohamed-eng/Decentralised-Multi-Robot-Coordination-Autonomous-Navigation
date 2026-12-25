# Handoff, 2026-12-25 13:50

Snapshot of the work on seven camera robots that map a hall and photograph it. Replace this file at the next handoff; results belong in [TEST_RESULTS.md](TEST_RESULTS.md).

- **Code:** local branch `claude/complete-project` (worktree `~/ackermann_ws/clean_dev`), last code commit `f02ff79`.
- **Evidence:** `~/ackermann_ws/validation_logs/`, not in git. Paths below that start with `validation_logs/` are there.
- **On GitHub:** `feature/2d-to-3d` has the code up to the state of the run `n7_fast3`. Everything under "Done last" is **only on the laptop**. If you read this file on GitHub,
  the commits named there, ADR 0012 and TEST_RESULTS 5bz (reasons), 5ca and 5cb may be missing from this branch.

## Done last

| Commits | What | State |
|---|---|---|
| `34d9856` to `7babda8` | The four open problems of `n7_fast3`: a photo place goes to the robot with the shortest way; useless last drives are called off; the start drive stops 1.2 m in front of an obstacle; no thin floor in the 3D model | Offline (5ca) |
| `40824d9` | A robot that starts right before a wall does not wait 25 s for it to drive away | Offline (5ca, recheck) |
| `d061a07` | The 3D model keeps what one photo sees and no other contradicts | Offline (5cb) |
| `f02ff79` | Photos in one pass: wait for the best view, extra trips only to surfaces without any photo, every robot prefers its own floor (ADR 0012) | Offline (5cb); **Gazebo run in progress** |
| `11d3678` | Results of the above in TEST_RESULTS 5cb | Document |

Offline result of `f02ff79` against `7babda8`, mean of 5 pairs of missions (kinematic model, not Gazebo): time 482 -> 426 s, photos 367 -> 267, floor driven by two or more robots
31 -> 22 %. Time and overlap were better in 4 of 5 pairs, photos in 5 of 5. One warehouse start became 98 s slower. Five pairs are few.

Offline tests before the run: 789 + 379 + 59 + 56 passed (`validation_logs/20261225/one_pass_photos/scripts/suite.txt`).

## What ran in Gazebo

All headless, seven robots, D455 camera profile, one run each. **The owner's RViz check is open for all of them, so none counts as verified.**

| Run | Code | Hall, start | Result |
|---|---|---|---|
| `20261224/.../n7_pictures_ware1` (5bw) | `0b60ada` | warehouse, diamond | COMPLETED, 906 s, 99.96 %, 1329 photos, 9 of 9 checks, 0 collisions, 4 near-collisions |
| `20261224/.../n7_fast1` (5bx) | `4f74dfc` | factory, wedge | COMPLETED, 516 s, 95.63 % (coverage check **failed**), 454 photos, 2 near-collisions |
| `20261224/.../n7_fast2` (5by) | `2f12c83` | factory, wedge | COMPLETED, 738 s, 98.79 %, 453 photos, 9 of 9 checks, 1 near-collision |
| `20261225/.../n7_fast3` (5bz) | `fffd912` | factory, wedge | COMPLETED, 565 s, 99.86 %, 499 photos, 9 of 9 checks, 0 collisions, 1 near-collision |
| `20261225/.../n7_ware2` | `f02ff79`, clean tree | warehouse, diamond | **STILL RUNNING, no result** |

`...` is `sector_division`. State of `n7_ware2` at 13:48: started 13:02, 354 s into the mission (limit 900 s) at about 0.15 of real time, so it ends by about 14:50 at the latest.
247 photos when last read. These are intermediate values, not results: collisions, coverage and map quality are only known after scoring.

## What did not run in Gazebo

- Corrections `34d9856` to `f02ff79` have no finished Gazebo run. `n7_ware2` is the first one that contains them.
- The same code in the **factory**. `n7_ware2` is in the warehouse, so it cannot be compared with `n7_fast3`.
- V and double column with the final version. They were not run offline with it either.
- A failed or silent robot together with these corrections: offline only.
- Anything on a real robot with a D455: driver, lens and on-board computer were never tried.

## Open problems

1. **Overlap.** 31.4 % of the floor in `n7_fast3` was driven by two or more robots, most of it for photos. The correction is only shown offline.
2. **Near-collisions.** 1 in `n7_fast3` (0.05 m, forward round a rack corner), 4 in `n7_pictures_ware1`. The start drive is corrected offline. The planner margins are protected files and were not changed.
3. **V start slower.** With the corrections of 5ca all three V pairs were slower (499, 562, 498 -> 633, 577, 511 s). With the ADR 0012 rules one V start took 474 s; one mission does not settle it.
4. **Double walls and position drift in the warehouse.** Occupied IoU was 0.12 in `n7_pictures_ware1`, with position errors up to 0.41 m. The place correction by walls was built after it and has only
   finished runs in the factory. `n7_ware2` is its first warehouse run.
5. **Fewer second photos.** About 75 to 85 % of the surfaces have two photos (was 85 to 90 %), so a bad single photo is corrected less often (ADR 0012).
6. **One run per condition.** Mission times of repeats differed by 10 to 60 s. No speed-up between runs is proven.

## Uncommitted changes

`clean_dev`, `mapscale_dev`, `assembly_dev`, `b1_dev`, `stage1_dev` and `github_pub` are clean. Older work, not touched here, is uncommitted in two worktrees:

| Worktree, branch | Changes |
|---|---|
| `src/ackermann_robot`, `feat/formation-transitions` | 12 new files staged (`experiments/formation_transitions/`, `experiments/results/formations/transitions/`); 5 changed files not staged: `follower_controller.py` (protected), `swarm_mission.py`, `trajectory.py` and two tests |
| `factory_dev/ackermann_robot`, `feature/factory-world` | 3 not tracked: `docs/FACTORY_LARGE_WORLD.md`, `docs/images/`, `langrobot_bringup/scripts/validation/probe_world.py` |

Nobody has decided yet whether to commit or drop them.

## Exact next step

**Let `n7_ware2` finish, then judge it.** Until then: no build, no second simulation, no full test suite (load is about 31 on 8 cores).

1. Wait until this file ends with `done rc=0`:

   ```bash
   tail -n 3 ~/ackermann_ws/validation_logs/20261225/sector_division/n7_ware2.console
   ```

2. Read the result in `n7_ware2/`: `part_done.json` (the 9 checks), `metrics.json` (time, coverage, collisions, near-collisions, IoU), `claims_check.txt`, `views.json` (photos).
3. Compare with `n7_pictures_ware1` (same hall and start): time 906 s, way 1004 m, 1329 photos, 4 near-collisions, IoU 0.12. Many changes lie between the two runs, so a difference cannot be given
   to ADR 0012 alone. "Finished surfaces" cannot be compared at all: one photo counts now, two did before.
4. Write it into TEST_RESULTS as section 5cc, also if it failed.
5. The owner looks at the result in RViz. Only then may it be called verified.

After that, with the owner's OK for each: the same code once in the factory with the wedge (comparable with `n7_fast3`), and the push of the code to `feature/2d-to-3d`. **No Gazebo run starts without telling the owner first.**
