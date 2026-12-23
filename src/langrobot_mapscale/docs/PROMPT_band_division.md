> SUPERSEDED on 2026-12-20 by docs/PROMPT_sector_division.md. Do not follow this file.

# Task for Claude Code: band division test (strategy:=bands), 7 robots, warehouse, recorded

Written 2026-12-20 in a cloud chat session for the owner. Nothing here has been run. Follow
`~/ackermann_ws/CLAUDE.md` for everything this file does not say (branches, tests, protected config, result labels,
one simulation at a time, truly unknown environment). Work in `~/ackermann_ws/mapscale_dev/ackermann_robot`
(package `langrobot_mapscale`).

## Goal

A new allocation strategy `strategy:=bands` in which the formation leader divides the warehouse among the 7 robots
of the assembled column, rear to front, and a run of it that the owner watches live in Gazebo and RViz and that is
recorded. Default strategy stays `coop`; `bands` is opt-in.

## 0. Before you start

1. Read `~/ackermann_ws/CLAUDE.md`, `langrobot_mapscale/README.md`, `METRICS.md`, `REPORT_phase2_closeout.md`,
   `langrobot_mapscale/sectors.py`, `scripts/sector_leader.py`, `scripts/allocator.py`,
   `langrobot_mapscale/sector_bias.py`, `eval/rviz_check.sh`, `eval/make_video.sh`, `eval/place_formation.py`.
2. `git status` in the worktree. A cloud session (2026-12-20) left UNCOMMITTED work: `strategy:=sector_bias`
   (`langrobot_mapscale/sector_bias.py`, `test/test_sector_bias.py`, edits to `scripts/allocator.py`,
   `launch/mapscale.launch.py`, `eval/manifest.py`, `eval/rviz_check.sh`, `CMakeLists.txt`, `README.md`) and
   `eval/night_formation_video.sh`. Build, run the whole test suite and ruff. If they pass, commit it on a branch
   `claude/sector-bias` (one commit for the video script, one for sector_bias, message says "not verified in
   Gazebo"). If anything fails, stop and tell me before going on.
3. Branch `claude/band-division` from there.

## 1. The approach (owner's idea, refined)

Start: `world:=warehouse layout:=formation`, the assembled column (config/start_layouts.yaml): robot1 = leader at the
front (18.6, 9.0), robot2..robot7 behind it 2.7 m apart, all facing +x. Formation frame: u = distance along the
leader's start heading from the leader's start, v = side (left > 0, right < 0). Centre line v = 0. The leader uses
only the start poses (the one documented prior), /team/pose and the merged map. No world file, no ground truth, no
per-world value at runtime (test/test_runtime_priors.py must keep passing).

Groups, rear to front: back pair (robot6, robot7), pair (robot4, robot5), pair (robot2, robot3), leader (robot1).
In every pair the higher-numbered robot takes the right half (v < 0), the other the left half (parameter
`band_pair_right: higher|lower`, default higher).

1. t = 0: cut b0 = u of robot6's start (-13.5 m). robot6 gets BACK-LEFT {u < b0, v >= 0}, robot7 BACK-RIGHT
   {u < b0, v < 0}. Released at once.
2. Advance 1: the convoy (robot1..robot5) drives forward on the centre line keeping its start spacing (measured from
   the start poses, 2.7 m), the leader by `band_step_m` (default 8.0 = the allocator's `view_distance`; NOT tuned on
   the map). The leader's target is clipped to the farthest point on the centre line that the merged map shows as
   free; followers' targets are the leader's target minus k x spacing. The advance ends when the leader reaches its
   target, Nav2 returns a non-success result, or the leader makes no progress for `band_advance_timeout_s` (60 sim s).
3. Peel 1: u_L = the leader's u now; m = groups still in the convoy (3). b1 = b0 + (u_L - b0) / m.
   robot5 gets {b0 <= u < b1, v < 0}, robot4 {b0 <= u < b1, v >= 0}.
4. Advance 2 with robot1..robot3, then peel 2 with m = 2: b2 = b1 + (u_L - b1) / 2. robot3 right, robot2 left.
5. The leader takes FRONT {u >= b2} (both sides).
6. Blocked leader (advance < `band_min_advance_m`, default 1.0): peel the remaining pairs at once over the stretch it
   has, with the same rule.
7. A robot whose region has had no reachable frontier for `sector_done_ticks` (10) helps everywhere, as
   `sector_done:=help` does (reuse that logic, do not copy it).

Regions are open sideways (walls unknown); BACK is also open to the rear and FRONT ahead, so the 7 regions cover the
plane exactly once. A frontier belongs to a region by its centroid. Paths may cross other regions.

General n: back pair from the two rear robots, then pairs from the rear, a single leftover follower takes a whole band,
leader takes the front. n = 2: robot2 takes the whole back, robot1 the front. Only n = 7 is run; n = 2 and n = 1
must work in unit tests.

## 2. Implementation

- `langrobot_mapscale/bands.py` (pure, no ROS): the plan state machine (phases, cuts, region of a point, region of a
  robot, convoy targets, left/right rule, blocked rule, general n), JSON for /team/bands.
- `scripts/band_leader.py`: runs in the leader-slot namespace (like sector_leader.py), drives the phases from
  /team/pose and the merged map, publishes latched `/team/bands` (JSON: phase, cuts, robot -> region, convoy targets)
  and `/team/band_markers` (MarkerArray: cut lines, a translucent area per region, label "Robot K - <region>").
- `scripts/allocator.py`, `strategy:=bands`: convoy robots get the convoy target as their goal (through the normal
  claim and Nav2 path, so separation_guard and reservation stay in charge); released robots get frontiers whose
  centroid is in their region; help mode after `sector_done_ticks`. Log band events (cuts, releases, region done,
  help switch) to allocation.jsonl and allocator.json.
- Launch arguments `band_step_m`, `band_min_advance_m`, `band_advance_timeout_s`, `band_pair_right`; start
  band_leader only for `strategy:=bands`; manifest.py and rviz_check.sh pass and record them; CMakeLists install;
  README launch-argument and node tables; docs for the new topics if the repo keeps a topic list.
- `rviz/bands.rviz`: merged map, robot footprints and paths, /team/band_markers. rviz_check.sh uses it for
  `strategy:=bands`.
- `test/test_bands.py`: cut rule (b1, b2 for given u_L), every point in exactly one region after all peels,
  left/right rule, blocked leader, convoy target spacing and clipping, n = 1, 2, 7, JSON round trip. The audit test
  must still pass.
- Do NOT change: separation guard, reservation, Nav2 params, merger, SLAM configs, the `formation` layout, defaults of
  existing strategies.

## 3. Offline checks

colcon build of the package, full pytest, ruff. Fix until green. Commit (feat, "not verified in Gazebo").

Optional T4 layout: run `eval/place_formation.py` for the same 7-robot column facing west (heading 180 deg) in the
warehouse. Add it to start_layouts.yaml as `formation_west` ONLY if check_layout reports no problems; never edit
`formation`.

## 4. Runs (one at a time; dated folder validation_logs/<YYYYMMDD>/bands/)

Common args: `world:=warehouse planning_map:=true clear_no_return:=true abort_blacklists_frontier:=true
blacklist_expiry_s:=120.0 boot_mode:=scan_limited real_time_factor:=0.1 slam_profile:=light`, 7 robots, 300 sim s.

- T1 baseline: `layout:=formation strategy:=coop`, `HEADLESS=1 SAVE_MAPS=1`.
- T2 exists: `validation_logs/20261220/formation_video/n7_formation_sector_rtf0.1_slamlight` (strategy sector,
  63.0 % coverage). Do not rerun.
- T3 MAIN, watched live: `layout:=formation strategy:=bands`, `HEADLESS=0 SAVE_MAPS=1`,
  `video_bag:=<run>/video_bag`. Before starting T3, tell me it is ready and WAIT for my "go", so I can watch.
  Then:
  1. start a desktop recording, e.g.
     `ffmpeg -f x11grab -framerate 10 -video_size $(xdpyinfo | awk '/dimensions/{print $2}') -i $DISPLAY
     -c:v libx264 -preset veryfast -crf 23 <run>/screen_live.mp4` (stop it with `q`/SIGINT after the run);
  2. run rviz_check.sh with Gazebo GUI and RViz (bands.rviz) on screen;
  3. after the run: a 10x copy `ffmpeg -i screen_live.mp4 -filter:v "setpts=PTS/10" -an -c:v libx264 -preset
     veryfast -crf 23 screen_10x.mp4`, and `eval/make_video.sh <run> bands_n7.mp4 180`.
  If the TF-lag check fails with the GUI open, repeat T3 at `real_time_factor:=0.05` (still watched, recorded).
- T4 optional: `layout:=formation_west strategy:=bands`, headless, only if the layout was added.

## 5. Report

`validation_logs/<YYYYMMDD>/bands/REPORT_bands.md`, labelled per CLAUDE.md (measured vs functional check vs not run):
a table T1-T4 with coverage %, time to 25 % and 50 %, cycles without work per robot, overlap ratio
(eval/overlap_table.py), path length per robot, collisions, TF-lag pass; for T3 a timeline of cuts, releases,
region done and help switches; division.png and map.png per run; the paths of the three T3 videos. Say plainly
what is verified in Gazebo and what is not, and what you would change next. Stop and ask me if a run fails twice
for the same reason.
