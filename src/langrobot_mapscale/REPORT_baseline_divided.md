# Divided exploration: 1, 2 and 7 Ackermann robots, one shared allocator

Branch `feat/divided-exploration`. Measured runs: `~/ackermann_ws/validation_logs/20261217/divided/{n1,n2,n7}`
(each holds `metrics.json`, `manifest.json`, `division.png`, `video.mp4`, `resources.csv`, `allocation.jsonl`).
All tables below are generated from those files by `eval/tables.py` (full text: `divided/tables.md`).
Same world, same start poses, same stop rule, same environment, one run per configuration.

## 1. Headline

* **n7 is a failed run.** One robot-robot collision: robot3 and robot7, gap 4 mm, at sim 86.5 s (about 57 s after the
  team start) in the crowded start area. By the rule "a run with a collision is failed", the seven-robot numbers below
  are reported but are not a valid result. n1 and n2 have 0 collisions.
* Seven robots did start and run for the full 1166 sim s with the reduced stack. The machine was saturated (CPU 97.9 % of
  8 cores, 6.9 wall s per sim s, 68 load-average peak).
* Early coverage is faster with more robots (25 %: 78 / 43 / 26 s; 50 %: 338 / 113 / 71 s for 1 / 2 / 7). Time to 75 % is
  not (n2 498 s, n7 466 s), and final coverage is the same (94.5 % vs 93.7 %).
* The division is **not** demonstrated for seven robots: 96.7 % of the team's path lies in cells another robot had
  already observed, and the trails in the seven-robot video overlap heavily in the west corridor (see §7).
  For two robots the division is partial (34 % duplicated, overlap 0.43).
* n1 stopped by the plateau rule at 57.9 % because the robot wedged and every goal was refused (§4); a repeat of the
  same configuration on slightly older code reached 94.7 %. One run per configuration is a thin basis.

## 2. Allocation: what was built

| Requirement | Built? | Where |
|---|---|---|
| One central frontier extractor on the merged map, one list | yes | `alloc.extract`, node `allocator.py` (extracts once per tick) |
| Claim registry, each frontier owned by one robot | yes | `alloc.ClaimRegistry`; a claim blocks every frontier within 3 m of its centroid; a second `grant` there is refused |
| Cost-based assignment: distance, information gain, Ackermann reachability | yes | cost = geodesic path + 0.5 x view distance + turn penalty - 0.1 x gain (unknown area within 5 m). Reachability is the Stage-1 turn/clearance model, **checked again** by the robot's own `path_is_safe` and Smac Hybrid (Dubins) |
| Greedy global assignment | yes | cheapest (robot, frontier) pair first, claim radius applied inside a round |
| Lease with timeout, released on arrival / failure / timeout | yes | 180 s; SUCCEEDED, REJECTED, ABORTED, DECLINED and LEASE_EXPIRED release it |
| Never target a frontier another robot owns | yes | registry refused 0 grants in all runs (`grants_refused_by_registry` = 0); the candidate list already excludes frontiers and goals within 3 m of another claim |
| Never target a frontier in already observed space | **partly** | a frontier with under 2 m^2 of unknown within 5 m is not offered. There is no rule "currently being observed by a teammate's sensor", and none for the space a teammate's future path will reveal |

Does not do: no handover of a claim, no prediction of where a teammate will have looked by the time a robot arrives, no
reasoning about teammates blocking each other, one central process (a single point of failure), constants fixed a priori
and not tuned (3 m, 180 s, 5 m, 2 m^2, 0.1).

## 3. Result tables

| Metric | 1 robot | 2 robots | 7 robots (**FAILED: 1 collision**) |
|---|---|---|---|
| Stop condition | PLATEAU | TIME_LIMIT | PLATEAU |
| Time start to stop (sim s) | 658 | 1201 | 1166 |
| Wall / sim ratio | 1.0 | 1.03 | 6.92 |
| Goal attempts | 49 | 130 | 612 |
| Coverage % (true reachable free) | 57.90 | 94.46 | 93.74 |
| Unknown space % | 48.87 | 15.95 | 15.98 |
| Free-space IoU | 0.573 | 0.923 | 0.906 |
| Occupied-space IoU | 0.158 | 0.313 | 0.233 |
| Team path length (m) | 59.9 | 230.8 | 525.3 |
| Collisions | 0 | 0 | **1** (robot3-robot7, 4 mm) |
| Near-collisions (gap < 0.10 m) | 2 | 0 | 8 |
| Closest gap (m) | 0.096 | 0.24 | 0.004 |
| Map merge converged | n/a | yes | yes |
| Multi-observed disagreement | n/a | 0.0081 | 0.0285 |
| Pose deliveries / central messages | 0 / 1694 | 12008 / 6165 | 244866 / 45182 |

### Division of work

| Metric | 1 robot | 2 robots | 7 robots |
|---|---|---|---|
| Time to 25 / 50 / 75 % (sim s) | 78 / 338 / not reached | 43 / 113 / 498 | 26 / 71 / 466 |
| Duplicated exploration, team (by another robot) | 0.0 | 0.342 | **0.967** |
| Duplicated, per robot (by another robot) | 0.0 | r1 0.522, r2 0.138 | 0.95 to 0.98 for each |
| Duplicated, per robot (by any robot incl. self) | 0.982 | 0.985, 0.981 | 0.97 to 0.99 |
| Overlap ratio (free cells seen by 2+ robots) | 0.0 | 0.426 | **0.909** |
| Unique coverage share per robot | 1.0 | 0.21, 0.36 | 0.0004 to 0.044 |
| First-observer share per robot | 1.0 | 0.37, 0.63 | 0.08 to 0.20 |

Reading the numbers: "by another robot" is the informative duplication measure ("incl. self" is about 0.98 everywhere,
because a robot always drives through ground it has just seen). Overlap is inflated by the 12 m LiDAR: two robots in the
same corridor see the same cells whether or not their goals differ. Metric time resolution is 5 s. Even so, 0.97 and 0.91
for seven robots say the team spent most of its driving in space someone else had already mapped. Much of that is
transit: reaching a frontier means crossing known space, and the allocation does not shorten that. I did not separate
transit from true re-exploration, so the metric overstates re-exploration.

### CPU and RAM (whole machine, psutil every 5 wall s)

| | 1 robot | 2 robots | 7 robots |
|---|---|---|---|
| CPU mean / peak (% of 8 cores) | 38.9 / 45.1 | 58.3 / 68.3 | 97.9 / 100 |
| Load average peak | 28.8 | 14.3 | 68.6 |
| RAM mean / peak (GB of 15.4) | 4.26 / 4.33 | 4.63 / 4.72 | 7.11 / 7.46 |
| nav_stack CPU (% of one core) / RSS peak GB | 12 / 0.07 | 26 / 0.15 | 140 / 1.01 |
| slam | 5 / 0.05 | 13 / 0.12 | 76 / 0.55 |
| team nodes (explorer, awareness, allocator, merger...) | 102 / 0.49 | 170 / 0.69 | 300 / 1.97 |
| gazebo server | 48 / 0.38 | 62 / 0.41 | 46 / 0.58 |

At seven robots RAM is not the limit (7.5 of 15.4 GB); CPU is. The simulation ran at about 1/7 of real time (wall/sim 6.92); everything, safety supervisor included, ran on sim time, so the
result is valid in sim time but the machine is the bottleneck.

## 4. Allocator behaviour per configuration

| | 1 | 2 | 7 |
|---|---|---|---|
| Grants | 50 | 132 | 616 |
| SUCCEEDED / REJECTED (planner refusal) | 29 / 20 | 126 / 4 | 109 / 255 |
| ABORTED / DECLINED | 0 / 0 | 0 / 0 | 131 / 117 |
| Idle allocation cycles (all robots) | 0 | 0 | 787 |
| Registry-refused grants | 0 | 0 | 0 |

With seven robots only 18 % of grants (109 of 616) ended in arrival. 255 were planner refusals (counted as results, not
faults), 131 were aborted (a teammate's claim, a stop, or the 150 s goal timeout), and 117 were declined because the
allocator's view of the robot was a status message out of date (the robot is told to give the claim back at once). Robots
3, 1 and 5 were idle for 298, 234 and 147 cycles, i.e. there were more robots than frontiers the rules would offer.

## 5. Stop condition, old and new

| | Old (`logic.team_stop`) | New (`alloc.PlateauStop`) |
|---|---|---|
| Rule | no robot driving and each robot has had 3 consecutive cycles with no frontier or only frontiers Nav2 cannot serve | explored free area rose by < 2.0 m^2 over 180 sim s, after >= 5 goals assigned |
| Cap | 1200 sim s | 1200 sim s |
| Same for 1 and 7? | the rule is per robot, so it behaves differently | one team-level number, same code |
| n1 result | STUCK at 42 s, 6.56 % | PLATEAU at 658 s, 57.9 % |
| n2 result | STUCK at 412 s, 52.04 % | TIME_LIMIT at 1201 s, 94.46 % |
| n7 result | never started | PLATEAU at 1166 s, 93.74 % (failed: collision) |

The old numbers come from the previous campaign (different code, no allocator, full Nav2). The two sets differ in more
than the stop rule, so this is a before/after of the whole system, not an isolated test of the rule.
The plateau rule is evaluated on the team's known free area from the merged map, and not on the world file.

## 6. Reduced Nav2 stack and why each part went

Identical for all three configurations (`mapscale.launch.py`; recorded in each `manifest.json` under
`environment_change_vs_previous_campaign`).

| Item | Before | Now | Why |
|---|---|---|---|
| Gazebo | server and GUI | `ign gazebo -r -s` server only, no GUI | the GUI is the largest single consumer after Nav2 |
| RViz | on | not started | replaced by a topic-rendered panel (§7) |
| per robot | slam_toolbox + full Nav2 (bt_navigator, behavior_server, waypoint_follower, smoother, velocity_smoother, planner, controller + MPPI) | slam_toolbox + planner_server (Smac Hybrid, Dubins) + controller_server with Regulated Pure Pursuit, in **one C++ process `nav_stack`** + explorer as goal follower | the five dropped servers add nothing a goal follower needs (its BT, recoveries, waypoints and smoothing are not used by this task) |
| Goal follower | BT navigate-to-pose | `explorer.py`: ComputePathToPose, its own `path_is_safe` check, FollowPath | minimal; a planner refusal is reported to the allocator |
| Container | none | one process per robot | see deviation D3 |
| LiDAR | 360 rays at 10 Hz | 360 rays at 5 Hz | rate halved; rays NOT reduced, see D1 |
| Bring-up stagger | 4 s | 15 s per robot | seven stacks starting together exceeded the lifecycle timeout |
| Lifecycle bond timeout | 30 s | 120 s | Humble has only `bond_timeout`; there is no separate service timeout |
| Explorer pose | TF listener per robot | `/team/pose` at 5 Hz | the TF listeners were the largest CPU item at n7 (found in an aborted n7 attempt) |

Seven stacks started: all seven reported "Managed nodes are active", the team start came after 158 s of wall time, and no
start-up failure occurred (`attempts.jsonl` shows 1 attempt per configuration).

## 7. Videos and my assessment

I extracted frames from each file and looked at them (no audio, no ffmpeg; OpenCV). Format: 1920 x 680, left panel the
Gazebo overhead camera (`/overhead/image` from the server's camera sensor), right panel the merged map, trails, goals and
owner lines drawn from `/map`, `/team/pose` and `/team/frontiers`. There is no RViz or Gazebo GUI process; the right panel
stands in for RViz and is **not** an RViz recording, which departs from the wording of the request.

| File | Length | Readable? | Robots in different areas? |
|---|---|---|---|
| `n1/video.mp4` | 35.0 s | Map panel yes. The Gazebo panel shows only a part of the hall, and the robot is a few pixels wide, so the ring marker is what you see | n/a, one robot |
| `n2/video.mp4` | 53.1 s | Yes. Trails in two colours, goals joined by lines to their owner | Partly. In the frame at 624 s robot 1 (red) has covered the west and south-west and robot 2 (blue) the north and east, with the trails crossing once in the middle; I looked at three frames, not the whole video |
| `n7/video.mp4` | 335.3 s | The map panel is readable; the seven trails are distinguishable by colour but the west corridor becomes a tangle. The Gazebo panel crops the west side (robot 4 is at the top edge) and the robots are nearly invisible | **No, not convincingly.** Frontier lines go to different places (blue to the north shelves, magenta to the south-east, orange to the east) but all seven trails run through the same west corridor and cross repeatedly, which is consistent with 0.97 duplication and 0.91 overlap |

So the "done" criterion "evidence robots work in different areas" is met for two robots in part and **not** for seven.
The seven-robot video exceeds 30 s and is readable, but it records a run that failed on a collision.

## 8. Diagram

`docs/architecture.png` (generator `docs/make_architecture.py`). It shows the allocation layer and the reduced stack. The
label collisions listed in the brief are fixed: the generator checks every label against box edges, arrows and other
labels, and reports 0 collisions in 12 labels. The `/map` arrow now has its head at the allocator, with a label saying
"merger to allocator"; the frame title sits above the frame line and the read-only label beside its arrow, not on it.

## 9. Faults found and fixed, and every retry

Every retry is in `divided/retries.jsonl` and in each manifest under `retries`. All three configurations were run on the
final code.

1. **Start-up deadlock (n1 attempt 1).** All 29 goals were refused and the robot never moved after its start-up drive.
   Cause: slam_toolbox only integrates a scan after 0.5 m of travel, so a stationary robot's map froze, and the path check
   refused every goal through the map's holes. A fault, not a refusal result. Fix: after 3 refusals in a row without moving,
   creep 0.7 m forward.
2. **Stale-status grant (n2 attempt 2).** The allocator granted a claim to a robot that was no longer idle; the claim was held
   180 s until its lease ran out. Fix: the robot answers DECLINED and the claim is returned at once. Also fixed: a goal near
   another robot's claim was not filtered (only the frontier was).
3. **Wedged robot (n2 attempt 2).** Both robots stopped 0.11 m from a wall (safety supervisor hold) and the planner had no
   path from inside the inflated zone. Fix: the creep reverses if it cannot move forward.
4. **TF listener CPU.** An aborted n7 attempt showed the Python explorers using most of the CPU; they now read `/team/pose`.
5. Discarded runs: `n1_attempt1_deadlock`, `n1_attempt2_before_wedge_fix` (94.72 %, 0 collisions, valid but on older code),
   `n2_attempt1_stopped_for_fix`, `n2_attempt2_wedged_stale_grant` (56.09 %), `n7_attempt1_stopped_for_fix`.
   The last n7 was stopped by me at 41 sim s, not scored.

I did not tune any parameter to raise coverage. Fixes 1 to 3 are bug fixes.

## 10. Deviations

* **D1** The request was fewer LiDAR rays. At 180 rays the map filled with unknown gaps, which the 3x3 speckle-closing in the
  Stage-1 frontier code assumes are at most 2 cells, and a 2-robot smoke run produced about 20 refusals in a row and no
  success (`div_smoke_n2_180rays`). 360 rays gave 28 successes (`div_smoke_n2`). I kept 360 and lowered the rate to 5 Hz.
* **D2** "Service timeout": only `bond_timeout` exists in Humble (30 s to 120 s).
* **D3** A custom C++ process per robot replaces the launch-time component container: loading composable nodes timed out
  under load (`div_smoke_n2_composable_timeout`).
* **D4** RPP cannot rotate in place, so the goal-checker yaw tolerance is 3.14.
* **D5** RViz is replaced by the topic-rendered panel (§7).
* **D6** The explorer doubles as the minimal goal follower.
* **D7** "Already observed" is only the information-gain filter (§2).
* **D8** n1 uses a plateau rule and so stopped before the cap, n2 did not; the stop rule is the same but the runs reached
  different states.
* **D9** The n7 run has a collision and fails. I did not repeat it: the contact has no fault I could name in the data
  (see below), so a repeat would be an unlabelled second draw.
* Smoke runs (`div_smoke_*`) are not measurements.

## 11. The single most important thing left

The seven-robot configuration collides and does not divide the work. My hypothesis for the common root (not tested): the start poses put seven
robots 1.2 m apart in the west corridor, the frontier set near the start is small, and the allocator sends several robots
through the same narrow way. The claim radius (3 m) separates goals but not routes. The next step is to make the claim
cover the route (a corridor reservation or a teammate's path as an obstacle in the planner's costmap) and to add a
robot-robot term to the safety supervisor, then rerun n7. That is a design change, not a bug fix in the sense of the rules
for this task, so I stopped here and left it for you to decide.

## 12. Git

Commits on `feat/divided-exploration` (never main, nothing pushed): allocator/stack/plateau/division metrics, manifest and
nav_stack fixes, diagram, start-up deadlock fix, DECLINED/claim/wedge/pose fixes, METRICS. This report and the final
diagram are committed in the last commit. The videos and run directories live outside the repository in
`~/ackermann_ws/validation_logs/20261217/divided/`.
