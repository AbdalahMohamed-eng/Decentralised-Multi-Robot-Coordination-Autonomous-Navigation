# Handoff, 2026-12-25, evening

Snapshot of the work on seven camera robots that map a hall and photograph it. Replace this file at the next handoff; results belong in [TEST_RESULTS.md](TEST_RESULTS.md).

- **Code:** local branch `claude/complete-project` (worktree `~/ackermann_ws/clean_dev`), last code commit `f02ff79`.
- **Evidence:** `~/ackermann_ws/validation_logs/`, not in git. Paths below that start with `validation_logs/` are there.
- **On GitHub:** `feature/2d-to-3d` has this code, the documents and the results up to `n7_ware2`. The commit numbers below are those of the local branch; GitHub has the same content in fewer commits.

## Newest state (22:20), before the older text below

- **Only local**, on `claude/complete-project`, nothing of it is on GitHub: 5cf to 5ci, that is `4fab3cf` and later. GitHub, `feature/2d-to-3d`, ends with the results of `n7_ware_v1` (5ce).
- **Done offline (5ch, [ADR 0013](adr/0013-one-plan-for-the-team-and-short-stops.md)):** one plan for the whole team, short stops, an earlier end, and the defects of the
  [code audit](research/team-exploration-2026-12-25/report.md). Four starts, mean, against the fixes only: 419 -> 324 s, floor driven by two or more robots 23.3 -> 14.8 %, way 441 -> 384 m,
  photos 223 -> 225. 1358 tests passed on `605e6e4`; after that only the start of Gazebo was changed (its tests passed).
- **Gazebo: NOT RUN.** The one permitted run, `n7_fact_dc` (factory, double column), never started (5ci): Gazebo lost the description of robot1. No robot moved. The start was corrected as far as that is possible
  without Gazebo.
- **Next step, needs the owner's yes for another start:**
  `./langrobot explore --robots 7 --distance 1 --formation double_column --world factory --sensor d455 --pictures --time 900 --name n7_fact_dc2`, then compare with `n7_fast3`
  (`validation_logs/20261225/n7_fact_dc_check/sum.py`) and build the 3D model.
- Open: owner's RViz check for `n7_ware2`, `n7_ware_v1`, `n7_ware_v2`; the push of the local commits; the allocator is one large node (splitting it is planned with tests that hold its behaviour).

## Done last

| Commits | What | State |
|---|---|---|
| `34d9856` to `7babda8` | The four open problems of `n7_fast3`: a photo place goes to the robot with the shortest way; useless last drives are called off; the start drive stops 1.2 m in front of an obstacle; no thin floor in the 3D model | Offline (5ca) |
| `40824d9` | A robot that starts right before a wall does not wait 25 s for it to drive away | Offline (5ca, recheck) |
| `d061a07` | The 3D model keeps what one photo sees and no other contradicts | Offline (5cb) |
| `f02ff79` | Photos in one pass: wait for the best view, extra trips only to surfaces without any photo, every robot prefers its own floor (ADR 0012) | Gazebo run `n7_ware2` completed (5cc) |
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
| `20261225/.../n7_ware2` (5cc) | `f02ff79` | warehouse, diamond | COMPLETED, 393 s, 99.55 %, 251 photos, 9 of 9 checks, 0 collisions, 0 near-collisions |

`...` is `sector_division`.

## What did not run in Gazebo

- The code of `f02ff79` in the **factory**. Its only run, `n7_ware2`, is in the warehouse, so it cannot be compared with `n7_fast3`.
- V and double column with the final version. They were not run offline with it either.
- A failed or silent robot together with these corrections: offline only.
- Anything on a real robot with a D455: driver, lens and on-board computer were never tried.

## Open problems

Details in TEST_RESULTS 5cc.

1. **Traffic jam in a narrow aisle.** Two robots met in the south aisle of the warehouse; one stood there for the last 120 s, another gave up its goal.
2. **Unmapped floor behind that jam:** 1.89 of 415.8 m2.
3. **Slow end:** about 100 s for 1.6 % more surfaces.
4. **Overlap 27.3 %**, half of it while exploring.
5. **The network does not replace the depth camera** in the warehouse (54 % of the surfaces found).
6. **One run per condition.** No near-collision in one run proves no rate. V start: slower with the corrections of 5ca, only one offline mission with the final rules.

## Uncommitted changes

`clean_dev`, `mapscale_dev`, `assembly_dev`, `b1_dev`, `stage1_dev` and `github_pub` are clean. Older work, not touched here, is uncommitted in two worktrees:

| Worktree, branch | Changes |
|---|---|
| `src/ackermann_robot`, `feat/formation-transitions` | 12 new files staged (`experiments/formation_transitions/`, `experiments/results/formations/transitions/`); 5 changed files not staged: `follower_controller.py` (protected), `swarm_mission.py`, `trajectory.py` and two tests |
| `factory_dev/ackermann_robot`, `feature/factory-world` | 3 not tracked: `docs/FACTORY_LARGE_WORLD.md`, `docs/images/`, `langrobot_bringup/scripts/validation/probe_world.py` |

Nobody has decided yet whether to commit or drop them.

## Exact next step

1. The owner looks at `n7_ware2` in RViz and at `hall_3d/sensor_camera_errors_20261225_135508/hall.ply`. Only then may it be called verified.
2. Correct the traffic jam offline first: replay the meeting of robot1 and robot2 (258 to 386 s of `n7_ware2`) in a test that fails with the present code.
3. With the owner's OK: one run in the factory with the wedge (comparable with `n7_fast3`). **No Gazebo run starts without telling the owner first.**
