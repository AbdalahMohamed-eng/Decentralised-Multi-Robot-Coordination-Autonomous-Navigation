# Handoff, 2026-12-26, afternoon

Snapshot of the work on seven camera robots that map a hall and photograph it. Replace this file at the next handoff; results belong in [TEST_RESULTS.md](TEST_RESULTS.md).

- **Code:** local branch `claude/complete-project` (worktree `~/ackermann_ws/clean_dev`).
- **Evidence:** `~/ackermann_ws/validation_logs/`, not in git.
- **On GitHub:** `feature/2d-to-3d` has everything up to the results of `n7_fact_dc3` (5ck), pushed on 2026-12-26. **What is described here (5cl, 5cm) is not pushed.** `main` is unchanged. Commit numbers in the documents are those of the local branch;
  on GitHub the same commits have other numbers, because `CLAUDE.md` is not there.

## Done last

| What | Where | State |
|---|---|---|
| Every photo is kept on the robot, the few that are enough are chosen after the drive | 5cl, [ADR 0014](adr/0014-keep-every-photo-and-choose-at-the-end.md) | offline only |
| The round ends when nobody has anything to do; small photo trips dropped; fault at the end of an aisle corrected | 5cl | offline only |
| A waiting robot leaves a place to the teammate that is on its way there | 5cl | offline only |
| The tops of the outer walls get a photo from 4.5 to 6 m away (`wall_height_m`) | 5cm | offline only |
| `./langrobot to-3d` uses the depth camera unless `--source model` is given | [2D to 3D](features/2d-to-3d.md) | tested on recorded photos |

Offline, the same six starts, before -> now: 328 -> 282 s, 392 -> 291 m, overlap 15.3 -> 10.0 %, photos in the 3D model 225 -> 139, high walls in the factory 83 -> 91 %, no contact. In Gazebo expect a little more: for
the last run the simulation gave 330 to 375 s and 12 to 19 %, Gazebo 385 s and 20.2 %.

## Runs that wait for the owner's look in RViz

None of these counts as verified before that: `n7_fast3`, `n7_ware2`, `n7_ware_v1` (20261225), `n7_ware_v2` (8 of 9 checks, one robot without a map), `n7_fact_dc3` (20261226). They have no recording that RViz can play; every
run from now on makes one (`./langrobot replay RUN`). Recording and replay were tried with ROS and a small made-up mission, not yet with a Gazebo run or the RViz window.

## What did not run in Gazebo

- **All of 5cl and 5cm.**
- The code of 5ch in the warehouse, and in the factory with the wedge.
- A second run of any condition: there is no spread yet.
- A failed or silent robot together with the present code: offline only.
- Anything on a real robot with a D455: driver, lens, on-board computer. Real robots have no ultrasonic sensors and no emergency stop yet.

## Open problems

1. **High things inside the hall:** the outer walls are solved offline (5cm), racks higher than 3.5 m are not (77 % on a photo in the factory): the flat map does not know how high something is. The depth
   pictures would tell.
2. **Warehouse:** the waiting rule costs time there (+14 +- 15 s), because looks into gaps between the pallets follow one by one at the end.
3. **Real robot:** the choice of photos needs the saved depth (`picture_depth:=true`), and copying only the chosen photos from the robots is not built.
4. **Two small defects in the code:** when the leader fails early the fixed areas stay; an extra photo trip that is no longer needed is sometimes not cancelled.
5. **Starts:** which program left its message box behind in `n7_fact_dc2`, and why all seven SLAM programs refused their scans there, is not known. Station and robots started separately on one computer can still
   get the same number; the library then searches as before.
6. **The network does not replace the depth camera** (73 % of the hall found, above 3 m most is missing).
7. **`--video` with seven camera robots** starts one program more than the reserve below the limit of the message library allows (89 of 88); use the recording above instead.
8. The allocator is one large node; splitting it needs tests that hold its behaviour.

## Uncommitted changes

`clean_dev`, `mapscale_dev`, `assembly_dev`, `b1_dev`, `stage1_dev` and `github_pub` are clean. Older work, not touched here, is uncommitted in two worktrees; nobody has decided yet whether to commit or drop it:

| Worktree, branch | Changes |
|---|---|
| `src/ackermann_robot`, `feat/formation-transitions` | 12 new files staged (`experiments/formation_transitions/`, `experiments/results/formations/transitions/`); 5 changed files not staged: `follower_controller.py` (protected), `swarm_mission.py`, `trajectory.py` and two tests |
| `factory_dev/ackermann_robot`, `feature/factory-world` | 3 not tracked: `docs/FACTORY_LARGE_WORLD.md`, `docs/images/`, `langrobot_bringup/scripts/validation/probe_world.py` |

## Exact next step

1. With the owner's yes, one Gazebo run: factory, the same start as `n7_fact_dc3`, so that only the code differs. It is recorded by itself. **No Gazebo run starts without telling the owner first.**

```bash
START_TRIES=0 ./langrobot explore --robots 7 --distance 1 --formation double_column --world factory --sensor d455 --pictures --time 900 --name n7_fact_dc4
```

2. Then `./langrobot to-3d n7_fact_dc4`, compare with 5ck, and the owner's look in RViz: `./langrobot replay n7_fact_dc4 --speed 4`.
3. With another yes: push to `feature/2d-to-3d`.
