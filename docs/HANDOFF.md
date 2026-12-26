# Handoff, 2026-12-26, night

Snapshot of the work on seven camera robots that map a hall and photograph it. Replace this file at the next handoff; results belong in [TEST_RESULTS.md](TEST_RESULTS.md).

- **Code:** local branch `claude/complete-project` (worktree `~/ackermann_ws/clean_dev`).
- **Evidence:** `~/ackermann_ws/validation_logs/`, not in git.
- **On GitHub:** `feature/2d-to-3d` has everything up to 5cp, pushed on 2026-12-26. **The warehouse run (5cq) and the corrected 3 m check are not pushed.** `main` is unchanged. Commit numbers in the documents are those of the local branch;
  on GitHub the same commits have other numbers, because `CLAUDE.md` is not there. Only on this computer: `claude/last-look-rule` (the trials of 5co and 5cp).

## Done last

| What | Where | State |
|---|---|---|
| Every photo is kept on the robot, the few that are enough are chosen after the drive | 5cl, [ADR 0014](adr/0014-keep-every-photo-and-choose-at-the-end.md) | in `n7_fact_dc4` |
| The round ends when nobody has anything to do; small photo trips dropped; fault at the end of an aisle corrected | 5cl | in `n7_fact_dc4` |
| A waiting robot leaves a place to the teammate that is on its way there | 5cl | in `n7_fact_dc4` |
| The tops of the outer walls get a photo from 4.5 to 6 m away (`wall_height_m`) | 5cm | in `n7_fact_dc4` |
| `./langrobot to-3d` uses the depth camera unless `--source model` is given | [2D to 3D](features/2d-to-3d.md) | tested on recorded photos |
| The late last look of `n7_fact_dc4`: after the exploration the nearest free robot is asked first | 5co, 5cp | in `n7_ware_v3`, which neither confirms nor refutes it |
| The 3 m check forgets a goal that was called off; before, it reported a breach that was none | 5cq | tested |
| The unit tests have a ROS network of their own; before, they held the swarm of a running simulation | 5co | tested |

**The Gazebo run of this code, `n7_fact_dc4`** (5cn, factory, same start as `n7_fact_dc3`, one run each): COMPLETED, 9 of 9 checks, no collision and no near-collision. 385 -> 312 s, 521 -> 392 m, overlap 20.2 -> 10.6 %,
high walls in the 3D model 85 -> 94 %, no hole in the floor any more. Floor mapped 99.95 -> 99.77 %.

**The Gazebo run in the warehouse, `n7_ware_v3`** (5cq, V start as `n7_ware_v1`, one run each): COMPLETED, 9 of 9 checks, no collision and no near-collision. 416 -> 291 s, 448 -> 326 m, overlap 20.6 -> 14.1 %,
floor mapped 99.47 -> 99.74 %, hall found in the 3D model 93.7 -> 97.0 %, high walls 82 -> 92 %.

## Runs that wait for the owner's look in RViz

None of these counts as verified before that: `n7_fast3`, `n7_ware2`, `n7_ware_v1` (20261225), `n7_ware_v2` (8 of 9 checks, one robot without a map), `n7_fact_dc3`, `n7_fact_dc4`, `n7_ware_v3`
(20261226). `n7_fact_dc4` and `n7_ware_v3` have a recording that RViz can play (`./langrobot replay n7_ware_v3 --speed 4`); that of `n7_fact_dc4` was tried with the RViz window. The other runs have only the saved maps and
pictures.

## What did not run in Gazebo

- The present code in the factory with another formation than the double column, and in the warehouse with another one than the V.
- A second run of any condition: there is no spread yet.
- A failed or silent robot together with the present code: offline only.
- Anything on a real robot with a D455: driver, lens, on-board computer. Real robots have no ultrasonic sensors and no emergency stop yet.

## Open problems

1. **High things inside the hall:** the outer walls are solved (5cn), racks higher than 3.5 m are not (77 % on a photo in the factory): the flat map does not know how high something is. The depth
   pictures would tell.
2. **Slow end in the warehouse:** the last 48 s of `n7_ware_v3` showed almost nothing new. The allocator counted 10 m for a look into a gap, Nav2 drove 21 m round the racks (5cq). Offline the waiting rule costs 14 +- 15 s there.
3. **Real robot:** the choice of photos needs the saved depth (`picture_depth:=true`), and copying only the chosen photos from the robots is not built.
4. **Two small defects in the code:** when the leader fails early the fixed areas stay; an extra photo trip that is no longer needed is sometimes not cancelled.
5. **Starts:** which program left its message box behind in `n7_fact_dc2`, and why all seven SLAM programs refused their scans there, is not known. Station and robots started separately on one computer can still
   get the same number; the library then searches as before.
6. **The network does not replace the depth camera** (73 % of the hall found, above 3 m most is missing).
7. **`--video` with seven camera robots** starts one program more than the reserve below the limit of the message library allows (89 of 88); use the recording above instead.
8. **The maps of two robots can disagree by 0.2 to 0.3 m** (`map_merge_converged` false in `n7_fact_dc4` and `n7_ware_v3`); the merged map is not worse for it. Cause not known (5cq).
9. The allocator is one large node; splitting it needs tests that hold its behaviour.

## Uncommitted changes

`clean_dev`, `mapscale_dev`, `assembly_dev`, `b1_dev`, `stage1_dev` and `github_pub` are clean. Older work, not touched here, is uncommitted in two worktrees; nobody has decided yet whether to commit or drop it:

| Worktree, branch | Changes |
|---|---|
| `src/ackermann_robot`, `feat/formation-transitions` | 12 new files staged (`experiments/formation_transitions/`, `experiments/results/formations/transitions/`); 5 changed files not staged: `follower_controller.py` (protected), `swarm_mission.py`, `trajectory.py` and two tests |
| `factory_dev/ackermann_robot`, `feature/factory-world` | 3 not tracked: `docs/FACTORY_LARGE_WORLD.md`, `docs/images/`, `langrobot_bringup/scripts/validation/probe_world.py` |

## Exact next step

1. The owner looks at the runs in RViz; only then they count as verified:

```bash
./langrobot replay n7_ware_v3 --speed 4
./langrobot replay n7_fact_dc4 --speed 4
```

2. With the owner's yes: push 5cq and the corrected 3 m check to `feature/2d-to-3d`.
3. Offline: what a look into a gap costs has to be the way that Nav2 will drive, not the shorter one of the allocator (slow end of `n7_ware_v3`, 5cq). The recorded map of the run is the test case.

**No Gazebo run starts without telling the owner first.**
