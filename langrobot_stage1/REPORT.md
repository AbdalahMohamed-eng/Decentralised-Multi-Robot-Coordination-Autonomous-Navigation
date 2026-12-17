# Stage 1 report: single robot, one LiDAR, unknown factory (cloud sandbox run)

Run `stage1_run1`, 2026-12-17, one full run, not tuned. **Stop condition: `STUCK` at 241.5 s sim time. The factory was not fully mapped (coverage 52.66 %). 0 collisions.**
The start-up drive needed 2 attempts (Nav2 not yet active). The run completed only after that logged retry (see Retry log).

Comparability: ROS packages were updated on 2026-12-16; these results are NOT comparable with December results from before then.
This run was made in a cloud sandbox (a different machine and package set from the local runs): do not compare with local numbers either.
(`manifest.json` carries the "upgraded 2026-12-16 01:45 (apt upgrade)" sentence from `eval/manifest.py`. In the sandbox the package versions are the 2026-11 builds listed in `manifest.json`: `ros_package_versions_apt`.)

## Mode design and flag
`ros2 launch langrobot_stage1 stage1.launch.py mapping:=true` = one robot (`leader`), LiDAR, SLAM Toolbox online async from an empty map, Nav2, the ultrasonic safety supervisor and `scripts/explorer.py` (frontier explorer). The world file and start pose go to Gazebo only.
`mapping:=false` (default) includes the original `ackermann_simulation/sim.launch.py` unchanged.

## Formation behaviour unchanged with the flag off
- The branch only ADDS `langrobot_stage1/`: `git diff 2c9875e --stat -- . ':!langrobot_stage1'` prints nothing (checked at the start of this session, 0 lines).
- Unit tests, run in the sandbox (commands below): `langrobot_stage1/test`: **7 passed** (includes `test_mapping_is_off_by_default_and_only_includes_the_original_sim`); `langrobot_formation`: **288 passed** (145 s).
- Protected navigation/safety/control code: none was edited. The single-robot Nav2 params are derived at launch (`langrobot_stage1/logic.py: nav2_params`) from `leader_nav2_params.yaml` (unchanged): teammate observation source removed (`observation_sources: scan`), planner `allow_unknown: false`, global inflation_layer `inflation_radius 0.8`, `cost_scaling_factor 2.5`.

## Ground-truth isolation
- `eval/` is not installed (`CMakeLists.txt` installs only `launch/` and `scripts/explorer.py`, `logic.py`).
- `explorer.py` subscribes only to `/map`, `/tf`, `/tf_static`, `/clock` (confirmed in `results/stage1_run1/isolation.txt`, node info of `/mapping_explorer`) and uses Nav2 actions (NavigateToPose, ComputePathToPose, DriveOnHeading).
- `isolation.txt`, `ros2 topic info -v /eval/ground_truth`: 1 publisher (`stage1_bridge`), 2 subscribers: `stage1_recorder` and `rosbag2_recorder` (recording/scoring only). `/mapping_explorer`, `/slam_toolbox` and the Nav2 nodes are not among them.
- `frontiers.py` (in `langrobot_formation`) imports `prior_map.geodesic_distance` but never calls any world-reading function (it is only used on the explorer's own safe-cell grid, `frontiers.py:194`).

## Measured results (all from `results/stage1_run1/metrics.json` unless noted)
Produced by `./langrobot_stage1/scripts/run_stage1.sh stage1_run1 1200 7200` (then `eval/score.py` called by the script); definitions are in the `eval/score.py` docstring.

| quantity | value |
|---|---|
| stop condition (`exploration.json`) | **STUCK** (8 consecutive failed goals) |
| total sim time to stop condition | 241.5 s (explorer t 12.5 → 254.0 s in `exploration.json`) |
| wall time of the run script | 08:24:13 → 08:29:18 UTC (`stage1_attempts.jsonl`), about 5 min |
| coverage | 52.66 % |
| unknown space | 53.57 % |
| free IoU | 0.5211 |
| occupied IoU | 0.1282 |
| wall precision / recall @10 cm | 0.9941 / 0.3379 |
| mapped free area | 274.99 m2 (true reachable free: 527.16 m2) |
| path length | 38.52 m |
| mean linear velocity | 0.159 m/s (while moving: 0.297 m/s) |
| frontier goals attempted | 25 (17 SUCCEEDED, 8 REJECTED "no Nav2 path") |
| collisions | **0** |
| near-collision events (gap < 0.10 m) | 0 (minimum gap 0.371 m) |
| safety supervisor status changes (`safety_events.jsonl`) | 7: SENSOR_FAILURE(4) at t=0.05 s (LiDAR not yet streaming), CLEAR(0) at 3.05 s, then OBSTACLE_DETECTED(1)/CLEAR(0) transitions at t = 213.45, 215.25, 222.95, 232.1, 233.1 s. No SLOWING_DOWN/EMERGENCY_STOP. |
| position error (SLAM est. vs true), RMSE | 0.03 m |

Map: `map.png` (blue = true trajectory, red = start, green = true obstacle outlines; grey = unknown), `map.pgm` + `map.yaml`.

![map](results/stage1_run1/map.png)

What the map shows: the explored region is the left part of the hall; the right half behind the shelf blocks is unknown. The last 8 goals (all around x −5…−7.3, y −5…−6.3) were REJECTED with "no Nav2 path"; 9 frontiers were still left (`exploration.json: frontiers_left`). I did not diagnose why Nav2 found no path there; any explanation would be a guess.

## Retry log (every retry / non-clean event)
1. Start-up drive: `start-up drive SUCCEEDED after 2 attempt(s)` (Nav2 not yet active; `exploration.json: boot.attempts = 2`; `launch.log`). Expected, logged retry, not a failure. **This run completed only after that retry.**
2. Setup, before the run (none of these produced results): the first `debootstrap` of the jammy chroot failed (sandbox `tar` wrapper, see below), repeated once with the real tar; the first colcon build was started twice at the same time and collided (re-run alone, clean); `ackermann_bringup` needs `ackermann_hardware`, so it was built too.
3. A 40 s sim feasibility check (`feas1`, `sandbox/feasibility_check_meta.txt`, ended TIME_LIMIT, not scored, not part of results) was done before the run.
4. The first launch of the run script was killed by me within seconds, while it was in its lock-wait loop, because my own wrapper held the lock file it waits on. It had not started a simulation and wrote nothing; its empty log directory was deleted, and the run was started again unchanged. The recorded run is the second start. `stage1_attempts.jsonl` has one entry.
No run after `stage1_run1` was made; same-failure-twice rule not triggered.

## Sandbox adaptations (everything differing from the documented layout)
The sandbox is Ubuntu 24.04; Humble/Fortress need 22.04. Environment `langrobot-stage1-ros-humble` allows `packages.ros.org`, `packages.osrfoundation.org`, `repo.ros2.org`, `github.com`, `raw.githubusercontent.com` (new hosts; `packages.ros.org` presented a `*.osuosl.org` TLS certificate, so apt for ROS used `repo.ros2.org`, the ROS build-farm repo, with the ROS signing key; TLS verification was never disabled).
- Ubuntu 22.04 chroot at `/opt/jammy` via `debootstrap` (new package: `debootstrap`; needed because the host is 24.04). With the user's permission, `debootstrap` ran with `/usr/bin/tar` instead of the sandbox's `/usr/local/bin/tar` wrapper (the wrapper turns out-of-tree symlinks into files and broke the usr-merge links).
- Packages installed in the chroot (apt: ros-humble-ros-base, ros-gz-sim/bridge/interfaces, gz-ros2-control, ros2-control(+controllers), slam-toolbox, rosbag2, navigation2, robot-localization, rplidar-ros, etc., ignition-fortress 6.18.0, python numpy/scipy/opencv/pytest, colcon, libserial-dev, iproute2, procps, Mesa libs); exact lines in `sandbox/inst.sh`, `sandbox/inst2.sh`. Nav2 packages used by the run are the **source build** of `ros-navigation/navigation2` branch `humble`, commit `c8962f09db8a47b4d170240003fd035ec4610643`, overlaid on apt (`manifest.json`: `package_prefixes`).
- Workspace: `/root/ackermann_ws` inside the chroot (`WS`), repo at `$WS/src/ackermann_robot` (bind mount of the branch checkout), Nav2 at `$WS/src/navigation2`, overlay `OVERLAY=$WS/stage1_dev/ws/install/setup.bash` (`sandbox/build1.sh`, `sandbox/build2.sh`).
- Run wrapper: `unshare -Urn` is refused for processes inside a chroot, so `sim_run.sh`'s own `unshare` could not run. I created the same private net/pid/user namespace on the host first and entered the chroot inside it, with `LANGROBOT_IN_NS=1` so `sim_run.sh` skips its own unshare and lock (`sandbox/ns_chroot.sh`). `sim_run.sh`, `run_stage1.sh`, `probe.sh`, the launch file and all `eval/` scripts were NOT edited. `manifest.json` `git.*.branch/commit` are empty because the bind-mounted checkout is a git worktree; the branch head is `789bfec`.
- Headless: `gz sim -s` (via the launch file, `-r -s`), GPU-less gpu_lidar worked: the LiDAR published at about 10 Hz in the feasibility check.

## Reproduce
Host (Ubuntu 22.04 with ROS Humble, Fortress, slam_toolbox, rosbag2, Nav2 humble source in `$WS/src/navigation2`):
```bash
git fetch origin feat/stage1-single-robot-mapping && git checkout feat/stage1-single-robot-mapping
cd $WS && colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
  --packages-up-to nav2_controller nav2_planner nav2_mppi_controller nav2_smac_planner ackermann_description ackermann_bringup ackermann_simulation ackermann_msgs langrobot_msgs langrobot_formation langrobot_bringup \
  --base-paths src/navigation2 src/ackermann_robot --packages-skip langrobot_stage1
mkdir -p $WS/stage1_dev/ws && cd $WS/stage1_dev/ws && colcon build --base-paths $WS/src/ackermann_robot/langrobot_stage1
python3 -m pytest langrobot_stage1/test            # 7 passed
python3 -m pytest langrobot_formation              # 288 passed
./langrobot_stage1/scripts/run_stage1.sh stage1_run1 1200 7200
```
(WS=~/ackermann_ws, source `/opt/ros/humble/setup.bash`, `$WS/install/setup.bash` and the overlay first; in this sandbox the run was started with `sandbox/ns_chroot.sh /root/run1.sh`.) Results landed in `$WS/validation_logs/20261217/stage1_run1/` and were copied to `results/stage1_run1/`. The run is not bit-repeatable (Gazebo noise and MPPI sampling take no seed).

## Files
`results/stage1_run1/`: `map.png`, `map.pgm`, `map.yaml`, `trajectory.csv`, `metrics.json`, `manifest.json`, `exploration.json`, `isolation.txt`, `safety_events.jsonl`, `stage1_attempts.jsonl`, `launch.log`, `record.log`, `bag.log`, `meta.txt`, `sandbox/` (scripts, stdout, wall times), and the rosbag `bag/bag_0.db3` (33 MB, under the 50 MB limit, so committed).

## Limitations of the exploration policy
- Forward-only Nav2 leader config (Ackermann, min turn radius 0.8 m in `ExploreParams`); the leader behaviour tree has its BackUp recoveries replaced by Wait (`leader_nav2_bt.xml`, because followers drive behind the leader), and the explorer runs with `recovery_enabled=False`. So there is no backing up, and a dead end or a no-path state ends as `STUCK` after 8 consecutive failures. This is how this run ended.
- A start-up drive (`bootstrap_distance 2.0 m` at 0.15 m/s) is needed to let SLAM see the walls before the first frontier; it needed 2 attempts here.
- Frontier thresholds (`min_frontier_size 0.5`, `goal_clearance 0.6`, `corridor_clearance 0.35`, `view_distance 8.0`, `min_goal_distance 1.5`, `loop_margin 0.3`, `loop_max_unknown 0.7`) are copied from `swarm_factory.yaml` and untuned.
- One run, one start pose; no repeatability statistics.

## What I would tune next (nothing was tuned)
1. Allow a back-up / recovery manoeuvre (or reverse-capable planner) so a "no Nav2 path" cluster of goals can be left.
2. Inflation `0.8`/`2.5` and `goal_clearance 0.6`, which may make narrow gaps look non-traversable (hypothesis, not tested).
3. `max_consecutive_failures=8` and blacklisting of failed goals.
4. Frontier ranking (`min_goal_distance`, `view_distance`) and the 2 m start-up drive.

## Single most important thing to fix next
The exploration ends after 8 consecutive "no Nav2 path" rejections with 9 frontiers still left and only 52.66 % coverage: find out (from `launch.log` and the bag) why Nav2 returns no path to those goals, and give the explorer a recovery action instead of stopping as `STUCK`.
