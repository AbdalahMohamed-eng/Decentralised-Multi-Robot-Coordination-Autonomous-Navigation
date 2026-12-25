# Handoff, 2026-12-26, night

Snapshot of the work on seven camera robots that map a hall and photograph it. Replace this file at the next handoff; results belong in [TEST_RESULTS.md](TEST_RESULTS.md).

- **Code:** local branch `claude/complete-project` (worktree `~/ackermann_ws/clean_dev`).
- **Evidence:** `~/ackermann_ws/validation_logs/`, not in git.
- **On GitHub:** `feature/2d-to-3d` has all of this, up to the results of `n7_fact_dc3` (5ck), pushed on 2026-12-26. `main` is unchanged. Commit numbers in the documents are those of the local branch;
  on GitHub the same commits have other numbers, because `CLAUDE.md` is not there.

## Done last

| What | Where | State |
|---|---|---|
| One plan for the whole team, short stops, earlier end, defects of the code audit | 5ch, [ADR 0013](adr/0013-one-plan-for-the-team-and-short-stops.md) | worked in Gazebo (5ck) |
| Every program has a message box of its own; a start in which no robot gets a job is ended after 60 s | 5cj | worked in one Gazebo start (5ck) |
| Factory run `n7_fact_dc3`, double column | 5ck | COMPLETED, 9 of 9 checks |

`n7_fact_dc3` against the last factory run `n7_fast3` (wedge): 565 -> 385 s, 665 -> 521 m, overlap 29.9 -> 20.2 %, photos 499 -> 265, floor 99.86 -> 99.95 %, near-collisions 1 -> 0. One run each, and the start
formation differs too.

## Runs that wait for the owner's look in RViz

None of these counts as verified before that: `n7_fast3`, `n7_ware2`, `n7_ware_v1` (20261225), `n7_ware_v2` (8 of 9 checks, one robot without a map), **`n7_fact_dc3`** (20261226).

## What did not run in Gazebo

- The present code in the warehouse, and in the factory with the wedge (the only start that would show how much of the gain is the code).
- A second run of any condition: there is no spread yet.
- A failed or silent robot together with the present code: offline only.
- Anything on a real robot with a D455: driver, lens, on-board computer. Real robots have no ultrasonic sensors and no emergency stop yet.

## Open problems

1. **Fewer photos cost the upper part of the hall:** walls between 3.5 and 5 m 85 % found instead of 95 %. If they matter, the rule needs to count high surfaces.
2. **Last 89 s:** each robot stands without a job for 42 s of them, for 81 m of way.
3. **Overlap 20.2 %**, half of it photo trips.
4. **Two small defects in the code:** when the leader fails early the fixed areas stay; an extra photo trip that is no longer needed is sometimes not cancelled.
5. **Starts:** which program left its message box behind in `n7_fact_dc2`, and why all seven SLAM programs refused their scans there, is not known. Station and robots started separately on one computer can still
   get the same number; the library then searches as before.
6. **The network does not replace the depth camera** (73 % of the hall found, above 3 m most is missing).
7. The allocator is one large node; splitting it needs tests that hold its behaviour.

## Uncommitted changes

`clean_dev`, `mapscale_dev`, `assembly_dev`, `b1_dev`, `stage1_dev` and `github_pub` are clean. Older work, not touched here, is uncommitted in two worktrees; nobody has decided yet whether to commit or drop it:

| Worktree, branch | Changes |
|---|---|
| `src/ackermann_robot`, `feat/formation-transitions` | 12 new files staged (`experiments/formation_transitions/`, `experiments/results/formations/transitions/`); 5 changed files not staged: `follower_controller.py` (protected), `swarm_mission.py`, `trajectory.py` and two tests |
| `factory_dev/ackermann_robot`, `feature/factory-world` | 3 not tracked: `docs/FACTORY_LARGE_WORLD.md`, `docs/images/`, `langrobot_bringup/scripts/validation/probe_world.py` |

## Exact next step

1. The owner looks at `n7_fact_dc3`: `validation_logs/20261226/sector_division/n7_fact_dc3/map.png` and `hall_3d/sensor_camera_errors_20261226_014634/hall.ply`, and the run in RViz.
2. With the owner's yes: the same run with the wedge, to separate the code from the formation. **No Gazebo run starts without telling the owner first.**
