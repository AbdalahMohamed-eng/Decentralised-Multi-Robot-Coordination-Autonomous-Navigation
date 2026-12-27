# Handoff, 2026-12-27, afternoon

Snapshot of the work on seven camera robots that map a hall and photograph it. Replace this file at the next handoff; results belong in [TEST_RESULTS.md](TEST_RESULTS.md).

- **Code:** local branch `claude/complete-project` (worktree `~/ackermann_ws/clean_dev`).
- **Evidence:** `~/ackermann_ws/validation_logs/`, not in git.
- **On GitHub:** `feature/2d-to-3d` has everything up to 5cv, pushed on 2026-12-27; 5cw is only on this computer. `main` is unchanged. Commit numbers in the documents are those of the local branch; on GitHub the same commits have other numbers,
  because `CLAUDE.md` is not there. Only on this computer: `claude/last-look-rule` (the trials of 5co and 5cp).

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
| A robot gives a look or a photo place back before it moves when its own way is more than 5 m longer than counted | 5cr | in `n7_ware_v5`, where no way was that much longer |
| No second try to a place in an aisle to which no path leads; the last photo trips must be worth the time of the team | 5cs | ten new offline starts 293 -> 281 s; in `n7_ware_v5` the gain did not show (297 s) |
| At the end a robot looks into a gap only when 4 m2 of unknown floor lie behind it or when it costs no time | 5cv | ten new offline starts 291 -> 275 s, same floor; not run in Gazebo |
| A leader that fails before it has divided the hall no longer ends the mission; before: COMPLETED with 29 % of the floor | 5cw | offline, one small hall, 3 robots; not run in Gazebo |
| A robot is called back when a teammate has taken its photo meanwhile | 5cw | ten new offline starts: no harm, no proof of a gain; not run in Gazebo |
| The replay in RViz has the frame `map`: Global Status is Ok | 5cu | seen in RViz on `n7_ware_v3` |
| New measure: two robot maps laid on each other (`robot_maps_agree`); the old one reported disagreements that were none | 5cr | tested on 13 recorded runs |
| The unit tests have a ROS network of their own; before, they held the swarm of a running simulation | 5co | tested |

**The Gazebo run of this code, `n7_fact_dc4`** (5cn, factory, same start as `n7_fact_dc3`, one run each): COMPLETED, 9 of 9 checks, no collision and no near-collision. 385 -> 312 s, 521 -> 392 m, overlap 20.2 -> 10.6 %,
high walls in the 3D model 85 -> 94 %, no hole in the floor any more. Floor mapped 99.95 -> 99.77 %.

**The Gazebo run in the warehouse, `n7_ware_v3`** (5cq, V start as `n7_ware_v1`, one run each): COMPLETED, 9 of 9 checks, no collision and no near-collision. 416 -> 291 s, 448 -> 326 m, overlap 20.6 -> 14.1 %,
floor mapped 99.47 -> 99.74 %, hall found in the 3D model 93.7 -> 97.0 %, high walls 82 -> 92 %.

**The Gazebo run with the corrections of the slow end, `n7_ware_v5`** (5cu, same start as `n7_ware_v3`, one run each): COMPLETED, 9 of 9 checks, no collision and no near-collision. 291 -> 297 s, 326 -> 334 m, overlap 14.1 -> 13.8 %,
floor mapped 99.74 -> 99.83 %, 95 % of the floor after 133 -> 116 s, photo trips 21 -> 13. The end is still slow.

## Runs that wait for the owner's look in RViz

None of these counts as verified before that: `n7_fast3`, `n7_ware2`, `n7_ware_v1` (20261225), `n7_ware_v2` (8 of 9 checks, one robot without a map), `n7_fact_dc3`, `n7_fact_dc4`, `n7_ware_v3`
(20261226). `n7_ware_v5` (20261227) was seen by the owner: "it look right", two remarks in TEST_RESULTS 5cu. `n7_fact_dc4`, `n7_ware_v3` and `n7_ware_v5` have a recording that RViz can play (`./langrobot replay n7_ware_v3 --speed 4`); that of `n7_fact_dc4` was tried with the RViz window. The other runs have only the saved maps and
pictures.

## What did not run in Gazebo

- The case that the aisle correction (5cs) and the 5 m rule (5cr) are made for: it did not occur in `n7_ware_v5`. (`n7_ware_v4` was aborted after 198 s because the battery of the computer was empty, 5ct; it has no result.)
- The rule for looks at the end (5cv) and the two corrections of 5cw.
- The present code in the factory with another formation than the double column, and in the warehouse with another one than the V.
- A second run of any condition: there is no spread yet.
- A failed or silent robot together with the present code: offline only.
- Anything on a real robot with a D455: driver, lens, on-board computer. Real robots have no ultrasonic sensors and no emergency stop yet.

## Open problems

1. **High things inside the hall:** the outer walls are solved (5cn), racks higher than 3.5 m are not (77 % on a photo in the factory): the flat map does not know how high something is. The depth
   pictures would tell.
2. **Slow end, corrected offline only (5cv):** in `n7_ware_v5` all floor but 0.3 m2 was known after 216 s, and the mission took another 81 s (`n7_ware_v3`: 53 s), mostly for looks that found nothing. They are left
   out now. The correction before it (5cs) gained offline as well, and one Gazebo run did not show it. A second goal to a small rest while a teammate still explores is not touched (`late_when.py`).
3. **Real robot:** the choice of photos needs the saved depth (`picture_depth:=true`), and copying only the chosen photos from the robots is not built.
4. **Disk space:** on 2026-12-27 the computer had 2.2 GB left. Below 3 GB (`min_free_gb`) the photo recorder saves no more photos. Make room before the next run with pictures.
5. **Starts:** which program left its message box behind in `n7_fact_dc2`, and why all seven SLAM programs refused their scans there, is not known. Station and robots started separately on one computer can still
   get the same number; the library then searches as before.
6. **The network does not replace the depth camera** (73 % of the hall found, above 3 m most is missing).
7. **`--video` with seven camera robots** starts one program more than the reserve below the limit of the message library allows (89 of 88); use the recording above instead.
8. **The wall behind the stairs of the warehouse, 2.5 to 4.75 m up, about 3 m2:** cannot be photographed well from the floor (5cr). It needs a higher camera or stays open in the 3D model.
9. The allocator is one large node; splitting it needs tests that hold its behaviour.
10. **Many robots in one area** (the owner's remark on `n7_ware_v5`): 3 or more robots within 4 m of each other 36 % of the time, as often as at random places. Until 95 % of the floor is known an exploring robot
    alone finds 0.31 m2/s, with one working teammate within 4 m 0.19 (eight runs, `useless_looks_study/crowd2.py`). Camera robots do not follow the coloured areas in RViz, and nothing limits how many work in one
    place. Ideas: at most two, softly or strictly, or fixed areas. The owner has not decided.

## Uncommitted changes

`clean_dev`, `mapscale_dev`, `assembly_dev`, `b1_dev`, `stage1_dev` and `github_pub` are clean. Older work, not touched here, is uncommitted in two worktrees; nobody has decided yet whether to commit or drop it:

| Worktree, branch | Changes |
|---|---|
| `src/ackermann_robot`, `feat/formation-transitions` | 12 new files staged (`experiments/formation_transitions/`, `experiments/results/formations/transitions/`); 5 changed files not staged: `follower_controller.py` (protected), `swarm_mission.py`, `trajectory.py` and two tests |
| `factory_dev/ackermann_robot`, `feature/factory-world` | 3 not tracked: `docs/FACTORY_LARGE_WORLD.md`, `docs/images/`, `langrobot_bringup/scripts/validation/probe_world.py` |

## Exact next step

1. The owner looks at the runs in RViz; only then they count as verified:

```bash
~/ackermann_ws/clean_dev/langrobot replay n7_ware_v3 --speed 4
~/ackermann_ws/clean_dev/langrobot replay n7_fact_dc4 --speed 4
```

2. The owner decides about the robots in one area (open problem 10); then an offline test on starts that nobody has looked at (21 to 25; 1 to 20 are used).
3. A Gazebo run of the present code (warehouse, V start, against `n7_ware_v5`) only with the owner's yes. Connect the charger first: `n7_ware_v4` was lost without it.

**No Gazebo run starts without telling the owner first.**
