# Task for Claude Code: formation-anchored sector division (final plan, 2026-12-20)

Implement formation-anchored sector division for LangRobot exploration, as an alternative allocator alongside the
existing central greedy one. Do not remove the existing allocator; add this one behind one switch,
`strategy:=sector_division`, whose default keeps current behaviour.

This file is the specification. It replaces `docs/PROMPT_band_division.md` (superseded, do not follow it).
Follow `~/ackermann_ws/CLAUDE.md` for everything not said here. Work in
`~/ackermann_ws/mapscale_dev/ackermann_robot` (package `langrobot_mapscale`).

**Goal: explore as much of the warehouse as possible in the shortest time. All seven robots move from t = 0;
no robot waits for another.**

## The design

Start: `world:=warehouse layout:=formation`, the assembled column (config/start_layouts.yaml): robot1 = leader at the
front (18.6, 9.0), robot2..robot7 behind it, 2.7 m apart, heading +x. Formation frame: u along the heading from the
leader's start, v to the left. The environment is unknown: only the start poses, live poses, scans and the merged
map may be used at runtime. No map file, no ground truth, no per-world value (test/test_runtime_priors.py must pass).

1. **t = 0, everyone moves at once.**
   - The leader drives forward along the centre line until the free space ahead ends and measures `d_front`
     (its own region is at the front, so this is useful work).
   - Robots 6 and 7 turn and drive backward along the centre line until the free space ends; each reports `d_back`
     to the leader (their region is at the back).
   - Every robot keeps reporting, from its scan, how far free space reaches to its left and right.
   - Robots 2-5 start at once in PROVISIONAL regions (step 2), so nobody idles.
2. **Provisional division at t = 0.** From the start poses and the first scans: rear and front ends = the farthest
   free distance each scan shows along the centre line (behind robot7, ahead of robot1). Same rules as step 3.
3. **Re-division by the leader.** When the leader has `d_front` and at least one of robots 6/7 has reported `d_back`:
   `u_rear` = the reporter's start u - `d_back` (if both report, the farther), `u_front` = the leader's u + `d_front`,
   `L = u_front - u_rear`, four equal bands of `L / 4`: band 1 (rearmost) robots 6/7, band 2 robots 4/5, band 3
   robots 2/3, band 4 the leader. The leader publishes the new regions; robots switch at once (robots 4/5 will drive
   back into band 2). If no rear report arrives within `rear_report_timeout_s`, the back band stays open to the rear
   and the other three bands split the known stretch. Default one re-division; `max_redivisions` allows more.
4. **Left/right split at the middle of the hall's width, not at the column line.** Split every band halfway between
   the farthest left wall and the farthest right wall that ANY robot has reported (recomputed at each re-division).
   In each pair the higher-numbered robot takes the right side. Owner's to-scale check on the true map (offline, for
   reference only): splitting at the column line gives the right side about 3.3x the left side's free area; splitting
   at the middle of the width gives 124-142 m2 of free floor per robot. Inner walls hide the far right wall from most
   positions, which is why the farthest report is used.
5. **Leader band.** The leader sweeps its left side; the right side goes to the first robot that finishes its region.
6. **Sweep.** A robot takes frontiers inside its own region first, from its inner margin outward.
7. **Finished robot.** It reports completion to the leader. The leader dispatches it AT ONCE (within one allocator
   tick) to the largest uncovered region (most unknown area in the merged map), the free side of the leader band
   included. The robot cannot decline. No robot holds position waiting.
8. **End.** The mission ends when every region has reported completion, or at the time limit.
9. **Fewer robots.** Groups = pairs from the rear, then the leader. A single leftover robot takes a whole band (both
   sides). n = 2: robot2 back band, robot1 front band. n = 3: robots 2/3 back band, robot1 front band.

## Speed (owner asks: robots faster)

The speed is the Regulated Pure Pursuit `desired_linear_vel: 0.3` [m/s] in the `RPP` dict of
`launch/mapscale.launch.py`. Nav2 configs and controllers are protected (CLAUDE.md section 4), so:
- Do not edit any config file on disk. Add a launch argument `nav_speed` (default 0.3 = unchanged) that sets
  `desired_linear_vel` at launch time, recorded in the run manifest.
- Before using a higher value, report: the velocity limit in the Ackermann controller config, and any speed or
  stopping-distance assumption in the separation guard and safety supervisor (read only).
- Check 0.45 and 0.6 with ONE robot through both narrow passages (`eval/drive_through.sh`) and one 2-robot run.
  Choose the highest value with no collision, TF-lag pass, and no smeared walls (multi-observed disagreement not
  worse than at 0.3). Do not pick a value without that evidence. If the controller limit is below the value, stop
  and ask me.
- CLAUDE.md section 5 allows one changed variable per comparison: the coop baseline is rerun at the chosen speed.

## Hard rules

- Do not modify protected code (CLAUDE.md section 4, `langrobot_formation`). Wrap it.
- Do not change the existing allocator's behaviour or parameters. New behaviour sits behind the one switch.
- Do not invent parameter values. Where this plan leaves a value open (`rear_report_timeout_s`, `max_redivisions`,
  the lateral-report filter, the "finished" criterion, the chosen speed), make it a named parameter with a documented
  default and say in the report that it is provisional.
- Every new goal path goes through the separation guard and the reservation layer exactly as the existing explorer
  does. A goal path that bypasses the safety chain is a defect.
- Report before committing anything large. Stop and report after each phase.

## Phases

1. **Read and map, change nothing.** Report: where the allocator lives and how a goal reaches a robot (call chain,
   file:line); where the leader's travelled distance can be read; where every robot's position is shared and at what
   rate; whether a robot reports finishing an assignment; where scans could give left/right/ahead/behind free
   distance; what in this plan needs a new message type; the speed findings above (read only). Stop.
2. **Geometry and division, offline (pure functions, no ROS).** Bands from (u_rear, u_front, n); lateral split from
   reported walls; region of a point and of a robot; nearest uncovered frontier in a region; re-division; dispatch of
   a finished robot to the largest uncovered region; n = 1, 2, 3, 7; uneven L. Tests: four equal contiguous bands
   covering L exactly; every point in exactly one region; each robot exactly one region; never another robot's
   region; the split is at the middle of the reported width; timeout fallback leaves no gap. Stop and report.
3. **Measurement.** Leader forward run, robots 6/7 backward run, lateral reports: bounded, interruptible, timeouts as
   parameters, no map file. Report how each distance is measured and what happens on timeout. Stop.
4. **Runtime behaviour** behind the switch, as in the design. `nav_speed` launch argument. RViz markers for bands,
   split line and region labels ("Robot 5 - band 2, right"). Stop and report before running anything.
5. **Smoke runs.** Speed checks as above; then 2 robots, then 3 if the 2-robot run is clean. Report: coverage of the
   whole map, time to 25 / 50 / 75 %, duplicated-exploration ratio measured as the existing scorer does, cycles
   without work per robot, collisions, whether every region reported completion. One run is a functional check, not
   proof.
6. **Only after I say go: one 7-robot run, watched live and recorded.** `HEADLESS=0` (Gazebo and RViz on screen),
   chosen speed, `real_time_factor:=0.1`, 300 sim s, `video_bag:=<run>/video_bag`; record the desktop with
   `ffmpeg -f x11grab`, make a 10x-speed copy, and run `eval/make_video.sh`. Tell me when it is ready and wait for
   my "go" before starting, so I can watch. Compare with the coop baseline at the same speed and with the
   2026-12-20 sector run (63.0 % coverage at 300 sim s, at 0.3 m/s).

## Reporting (after each phase)

```
PHASE: <number and name>
STATUS: done | blocked | not attempted
CHANGED: <files>
EVIDENCE: <test output, command, or log path>
RESULT: <actual numbers or actual error>
RISK: <anything that could invalidate an existing run>
OPEN: <parameters left provisional, and what would settle them>
```
Never claim a phase succeeded without the evidence line.
