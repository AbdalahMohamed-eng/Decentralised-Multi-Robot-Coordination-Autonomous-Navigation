# langrobot_mapscale

Cooperative LiDAR mapping with 1..7 Ackermann robots in Gazebo (Fortress) and ROS 2 Humble: one slam_toolbox and
one reduced Nav2 stack per robot, known-spawn-pose map merging, central frontier allocation. Metric definitions:
[METRICS.md](METRICS.md). Results and evidence: `docs/TEST_RESULTS.md` of this repository and `validation_logs/`.

Status labels: unit tests are ROS-free; nothing here is "verified" until it ran in Gazebo and was checked in RViz
(workspace CLAUDE.md section 1).

## Quick start

From the terminal use `./langrobot` ([guide](../../docs/features/terminal.md)). Guides: [sector division](../../docs/features/sector-division.md),
[map merging](../../docs/features/map-merging.md), [testing](../../docs/features/testing.md). The scripts behind it, one command per task:

```bash
bash eval/division_go.sh my_run                                       # 7 robots, depot, LiDAR: build, tests, Gazebo, checklist
WORLD=warehouse LAYOUT=formation bash eval/division_go.sh my_run 900   # another world (or the path of an .sdf file)
LAYOUT='formation:wedge:0.9@6,1,0' bash eval/division_go.sh my_run     # any formation: name : spacing [m] @ leader x, y [m], yaw [deg]
N=2 SENSOR=rgbd bash eval/division_go.sh my_run 900                    # depth cameras instead of LiDARs
FAIL="robot4 60" bash eval/division_go.sh my_run                       # robot4's computer dies 60 s after the start
VIDEO=0 ...                                                            # no video: about 6 minutes faster
bash eval/test_fast.sh                                                 # all unit tests, about 25 s
python3 eval/fastsim_batch.py all <new folder>                         # ~40 missions without Gazebo (PLANNED results only)
```

`eval/fastsim.py` runs the real Python nodes on a simulated clock without Gazebo, SLAM and Nav2 (its header lists what is
simplified). Use it to try worlds, formations, sensors and failures quickly; a result counts only after a Gazebo run.

### What the team does when something fails

| Failure | Behaviour | Where |
|---|---|---|
| a robot is silent for 8 s (power, computer, radio) | claim and route released, its region taken over by the nearest finished robot, it stays an obstacle for planner and guard | `health.py`, `allocator.check_team`, `reservation.py`, `separation_guard.py` |
| its explorer hangs, the pose goes on | the same after 24 s without `/team/status` | `health.py` |
| its SLAM or its odometry stops | SLAM: the last correction and the odometry go on (`slam` false). Odometry: it says nothing instead of an old place, teammates treat it as silent | `team_awareness.py` |
| a goal is taken back before Nav2 has accepted it | it is cancelled as soon as Nav2 accepts it; no answer for 15 s: given back | `explorer.py` |
| the leader is lost before the division | a division made from the present poses becomes final, also when only `division_leader.py` is silent for `div_first_timeout_s`; robots with a camera share the whole hall (`Allocator.share_the_hall`) | `sector_division.fallback_division` |
| the leader is lost while it measures | the last division becomes final; the leader's job goes to the others | `sector_division.freeze_division` |
| 5 goals in a row fail without moving (stuck, dead sensor) | the robot rests 120 s, its region is taken over, then it is tried again | `health.py` |
| a robot's SLAM never takes in a scan, or stops for 8 s | before the start it is started again (after 30 s when a teammate is placed, 60 s else, at most three times; `slam_guard.json`); such a robot is not ready, gets no goals and gives its work back | `slam_guard.py`, `slam_watch.py`, `health.py` (`no_map`) |
| 8 goals in a row refused by its planner, creeps between them or not | as with 5 failed ones | `health.py` |
| a robot comes back | it is told to drop its old goal and gets work again | `allocator.on_status` |
| a robot does not hear the station for 10 s, or loses its own pose for 2 s | it stops (zero command into the safety chain) | `separation_guard.py` |
| a scan is missing for 0.5 s | it stops (as before) | `ultrasonic_safety` |
| a robot is not ready at the start (scan, own map, Nav2) | the others start without it after `start_timeout_s` (60 s) | `coordinator.py` |
| two robots block each other | the higher number makes way, the other waits until it has moved | `sector_division.give_way` |
| a robot is held next to a parked one | the parked one makes way (where it stands, once everybody helps everywhere), the goal area is not black-listed | `explorer.py`, `allocator.dispatch_make_way` |
| the station computer fails | every robot stops; the mission is over (no standby station) | known limitation |

### Physical robots (NOT TESTED ON A ROBOT)

```bash
# on every robot (its own computer), K = its number, the same n / layout / sensor everywhere:
ros2 launch langrobot_mapscale mapscale.launch.py mode:=robot robot:=robotK n:=2 layout:=formation:column:1.0@0,0,0 \
    sensor:=lidar lidar_port:=/dev/ttyUSB0 ultrasonic_port:=/dev/ttyUSB1 strategy:=sector_division planning_map:=true boot_mode:=scan_limited nav_speed:=0.2
# on one computer:
ros2 launch langrobot_mapscale mapscale.launch.py mode:=station n:=2 layout:=formation:column:1.0@0,0,0 \
    sensor:=lidar strategy:=sector_division planning_map:=true stop_rule:=completion time_limit:=1200 start_timeout_s:=60
```

`mode:=robot` starts this robot's ros2_control (`ackermann_hardware`), odometry filter, LiDAR driver (`sllidar_ros2`), SLAM,
Nav2 and the whole safety chain; `mode:=station` starts the team nodes. Place the robots at the start poses with a tape measure:
the map merging relies on them. Camera: name the topics of its driver with `depth_topic:=`, `color_topic:=` and `color_depth_topic:=`
(32FC1 m or 16UC1 mm; `camera_info` is read from beside them), check the mount with `eval/camera_check.py` and put its real pose, field
of view and range into `config/sensors.yaml`. The start of a
robot with a camera can be tried against the simulation: `SPLIT=1 CAMERA_DRIVER=1` before `eval/division_go.sh` (`eval/camera_driver.py` stands in for the driver).
Leave the robots standing for 10 s after the start: the gyro's bias is
measured while the wheels stand still (`gyrobias.py`). **Read `docs/hardware/LANGROBOT_REAL_ROBOT_READINESS.md` first:
the robots do not move without a driver for the ultrasonic sensors, and there is no hardware emergency stop yet.**

### Worlds (owner's decision 2026-12-22)

| World | `WORLD=` | Use |
|---|---|---|
| factory | `factory_real` (30 x 20 m) | normal tests |
| warehouse | `depot` (30 x 15 m) | normal tests |
| plant | `factory_plant` (60 x 40 m) | only when a feature is finished: final test on a large plant, with faster robots and a faster simulation |

`factory`, `warehouse` and `factory_large` (simple shapes) stay for comparison with earlier runs.

### Realistic factory

`WORLD=factory_real LAYOUT=row_default bash eval/division_go.sh my_run 900`: the factory hall with racks, machines, a welding cell, a conveyor, floor
markings, windows and roof trusses. `worlds/make_factory_real.py` generates it from `factory.sdf`; nothing is downloaded. Every contact outline is that of
`factory.sdf`, and up to 0.42 m height everything a robot can hit is drawn within 3 cm of its place (`test/test_factory_real.py`). `factory.sdf` is unchanged.

`WORLD=factory_plant` is a large plant, 60 x 40 m (four times that floor area): two production lines of 32 m with robot arms, machines and inspection tunnels,
12 CNC machines, three presses, welding cells, a drying oven, four pallet racks, assembly islands, silos, forklifts, an office and a goods-in area. Its
layout is its own (`worlds/make_factory_plant.py`), so its results do not compare with `factory`. Same rule for what is drawn (`test/test_factory_plant.py`).

## Build, test, run

```bash
cd ~/ackermann_ws/mapscale_dev/ws && colcon build --base-paths ../ackermann_robot/langrobot_mapscale
cd ~/ackermann_ws/mapscale_dev/ackermann_robot/langrobot_mapscale && bash eval/test_fast.sh
python3 eval/check_worlds.py                    # worlds and start layouts against the true maps (offline)
eval/drive_through.sh <log_root> warehouse      # Gazebo + RViz: one robot drives through each narrow passage
ros2 launch langrobot_mapscale mapscale.launch.py n:=2 world:=warehouse layout:=spread rviz:=true
WORLD=warehouse LAYOUT=spread eval/run_scaling.sh <run_name> 2     # recorded, manifested, scored run
```

## Launch arguments (`launch/mapscale.launch.py`; defaults reproduce the 1/2/7 campaign)

| Argument | Default | Meaning |
|---|---|---|
| n | 1 | team size (at most the poses of the layout: 7) |
| world | factory | name in `config/worlds.yaml` or path of `<name>.sdf` |
| layout | row_default | layout in `config/start_layouts.yaml`; robot k takes pose k. Or `formation:<name>[:<spacing m>]@<x>,<y>,<yaw deg>`: any formation of the `langrobot_formation` catalogue (column, double_column, row, wedge, v, circle, ...) or `scatter`, with the leader slot at that pose, in any world (`layouts.formation_poses`) |
| odometry | wheel_gyro | robots without scan matching and physical robots: `wheel_gyro` = way of the rear axle + gyro (ADR 0004) or `ekf` = robot_localization as until 2026-12-22 |
| camera_info | auto | use the lens data that the camera publishes: every picture is brought into the shape of `sensors.yaml`; without lens data no scan and no picture. auto: on a physical robot |
| depth_topic, color_topic, color_depth_topic | (empty) | `mode:=robot`: topic names of the camera driver; empty = `/robotK/depth`, `/robotK/color_front/image`, `/robotK/color_front/depth_image` |
| picture_depth | auto | save the depth beside every colour picture (needed to train the 2D-to-3D network). auto: in the simulation only |
| picture_rule | all | `all`: every 0.3 m or 15 deg a picture is kept on the robot and counts for the photo round; the few that are enough are chosen after the drive (`langrobot_depth3d/choose.py`, ADR 0014), and a photo trip must add 8 pieces instead of 4. `needed`: a picture is saved only when it shows a surface that is not photographed enough yet (`picture_sides`, views.Wanted; needs the merged map) |
| picture_sides | one_side | what a surface needs (views.RULES). `one_side`: 2 pictures from anywhere (a robot is sent only for the first, ADR 0012; when a picture is judged, a second one of the same surface counts 0.34), and 1 of every square metre of open floor; for a depth camera or a network that looks at one picture. `three_sides`: 3 pictures at least 25 deg apart, no floor; for methods that compare pictures (ADR 0010) |
| wall_height_m | 5.0 | [m] the photo round also asks for the outer walls up to this height: one picture from as far away as the camera needs for it, with the D455 on its mast 4.5 to 6 m (views.Tops); only with picture_rule `all`. 0: a photo from 0.6 to 4 m away is enough, as before 2026-12-26. Enter the height of the real hall; when no place shows the camera so much, the log says so and nothing is asked for |
| div_turn_room_m | 1.2 | strategy sector_division: [m] a robot that starts forward stops with this much free in front of a wall or rack, so that it can turn away from it (turning radius 0.8 m; a robot with a larger one needs more). Behind a teammate it stops later: the teammate drives on |
| picture_hold_s | 2.0 | picture_rule `needed`: [s] a picture waits at most so long for a better one of the same things (views.BestView); 0 = saved at once, as before 2026-12-25 |
| taken_cost | auto | a metre over floor that only teammates drove over counts so much more on the way to a frontier. auto: 1 with a camera and strategy sector_division, else 0 |
| joint_tours | auto | goals from one plan for the whole team: a tour per robot, driving ones included, for places to explore and for photo places (tours.py, ADR 0013). The photo round ends when no place is worth its way for anybody. auto: with a camera and strategy sector_division |
| quick_goals | auto | a robot asks for its next goal 1 s after an arrival instead of 3 s; what it sees from there is left out until the map shows it (4 s). auto: as joint_tours |
| view_taken_cost | 1.0 | picture round: a metre over floor that only teammates drove over counts so much more; 0 = every way is alike |
| view_per_m | 0.75 | picture round: pieces of surface (0.25 m) or squares of floor per metre of way that a place must bring |
| view_slow_s | 30.0 | [s] nothing left to explore and less than 1 % more finished surfaces in that time: the mission ends |
| view_near_m | 0.0 | [m] try 4: a robot that still explores first photographs what waits this near. Off, because it cost time in the warehouse (offline, 2026-12-24) |
| camera_noise | false | simulation: the depth camera makes the errors of a real one (`sensors.yaml`, `noise`: provisional values) |
| wall_place | true | depth camera: the distance to walls that this robot or a teammate has seen before corrects the place (wallplace.py, ADR 0010); needs `wall_heading` |
| wall_heading | true | depth camera: the walls in view correct the heading, because they stand at right angles in a hall; `false` where they do not |
| sensor | lidar | profile of `config/sensors.yaml`: `lidar` (360 deg, 12 m) or `rgbd` (forward depth camera, 87 deg, 6 m; `depth_scan.py`), `rgbd_mast` (the same 0.35 m high, 15 deg up) or `d455_mast` (Intel RealSense D455 on that mast, numbers of its data sheet; run once in Gazebo, 5bw of docs/TEST_RESULTS.md). Goals, map clearing, division and SLAM ranges follow the profile |
| mode, robot, hardware, use_sim_time | sim, '', true, auto | `sim`: everything here in Gazebo; `robot` / `station`: physical robots (see above); `gazebo`: only the simulator, to try `robot` and `station` against it |
| serial_device, baud_rate, i2c_device, lidar_port, ultrasonic_port | robot.xacro defaults, /dev/ttyUSB0, '' | mode robot with hardware |
| nav_team_map | auto | the planner's static map is `/robotK/map_nav`: the merged map with every teammate at its present place, 0.9 m clear of parked ones (`logic.stamp_teammates`). auto = only with strategy sector_division |
| start_timeout_s | 60 | [s] start without robots that are not ready this long after the first ready one; 0: wait for all, for ever |
| div_min_hop_m | 4.0 | strategy sector_division: preferred shortest drive per goal (PROVISIONAL); 0 = nearest spot that sees the frontier |
| seed | 0 | drives every random choice (today: start jitter only) |
| start_jitter_xy / start_jitter_yaw | 0.0 / 0.0 | [m] / [rad] uniform +- jitter of the start poses, seeded |
| stop_rule | plateau | plateau or completion (METRICS.md) |
| completion_ticks | 30 | ticks of the completion rule |
| nav_allow_unknown | false | Smac planner may plan through unknown cells (diagnosis only) |
| clear_no_return | false | with planning_map only: /map_planning also frees unknown cells along each robot's no-return rays (+inf in /robotK/scan and /robotK/scan_filtered) up to 10 m from the SLAM-estimated sensor pose, never through a cell occupied in /map. SIMULATION ASSUMPTION: on a real LiDAR +inf can also come from glass or dark surfaces. /map, SLAM and scoring unchanged |
| planning_map | false | merger also publishes /map_planning (logic.gap_fill: unknown gaps <= 3 cells between free cells, never within 0.10 m of an occupied cell, full canvas size); Nav2 global costmap static layer, explorer path check and allocator reachability / path cost use it. Frontiers, gain and scoring stay on /map |
| explorer | true | false: no explorer, allocator or coordinator (eval/drive_through.sh only) |
| claim_radius, gain_weight, gain_discount, release_stale_claims, stale_ticks | 3.0, 0.1, false, false, 3 | frontier allocation (scripts/allocator.py) |
| abort_blacklists_frontier | false | after a Nav2 ABORTED, that frontier (frontier key) is not offered to that robot again until its next SUCCEEDED (alloc.FrontierBlacklist); false = goal-area black-list only (0.75 m) |
| blacklist_expiry_s | 0.0 | [sim s] > 0: a failed goal area (REJECTED / ABORTED / lease expired) is also forgotten this long after the failure, so a robot without a success is never starved (alloc.GoalAreaBlacklist); 0 = cleared only on the robot's next SUCCEEDED |
| boot_mode | fixed_2m | `scan_limited`: the start-up drive (2 m) and the nudge creep (0.7 m) go at most as far as the latest raw scan shows free in the swept corridor (0.20 m half width) minus the ultrasonic stopping distance + 0.3 m (0.41 m at 0.15 m/s), and are skipped if that is under 0.5 m (logic.free_along / creep_length); both still drive through the ultrasonic supervisor. `fixed_2m` = the original open-loop drive, which assumes free space (a hidden prior). Thesis runs use scan_limited |
| diagnostic_fixed_canvas | (empty) | DIAGNOSTIC ONLY, never in a result: x0,y0,width_cells,height_cells of a fixed merge canvas (a per-world bound); empty = the growing canvas |
| strategy | coop | `sector`: the robot in the formation's leader slot (`sector_leader.py`) divides the plane into n unbounded equal angular sectors around the start formation's centre, measured from the leader's heading, and maps robots to sectors by slot direction (Hungarian, `sectors.py`); each robot only takes frontiers in its sector, with the same cost, claims, black-lists and safety layers as `coop`. Published on `/team/sectors`, recorded in the manifest (`sector_plan`) |
| strategy (`sector_bias`) | coop | **UNVERIFIED IN GAZEBO (2026-12-20, offline tests only: `test/test_sector_bias.py`).** `sector_bias`: the same leader plan as `sector` (`sector_leader.py`, `/team/sectors`), used as a cost penalty instead of a hard boundary (`sector_bias.py`): a frontier outside the robot's sector costs `sector_bias_m` x (angle past the sector edge / largest possible angle past it), on top of the `alloc.rank` cost, and the penalty fades linearly to 0 at `sector_fade_s` after the team start; afterwards the allocation is `coop`. No frontier is removed, so `sector_done` does not apply. Grants log `sector_penalty_m`; allocation.jsonl logs `sector_bias_faded` |
| strategy (`bands`) | coop | One complete Gazebo run (docs/TEST_RESULTS.md 5o), replaced by `sector_division`. `bands`: start from the assembled column (`layout:=formation`). The robot in the leader slot (`band_leader.py`, `bands.py`) works in the formation frame of its start pose (u along its heading, v left > 0). At the team start it cuts b0 at the u of the front robot of the rear pair and releases that pair to {u < b0} (higher-numbered robot right, v < 0). The rest of the column (the convoy) then advances on the centre line by `band_step_m` (clipped to the free centre line on the merged map; followers keep their start offsets); when the advance ends (leader goal result, or no progress for `band_advance_timeout_s`) the rear-most pair is peeled: b_new = b_prev + (u_leader - b_prev) / m, m = groups left incl. the leader. A leader that advanced less than `band_min_advance_m` peels every group at once with the same rule; the leader finally takes {u >= last cut}. Convoy goals go through the normal claim (not exclusive: 2.7 m spacing), Nav2, route reservation and separation guard; a follower is sent once the robot ahead drives. Released robots take only frontiers whose centroid is in their region; help mode as `sector_done:=help` (`bands.BandState` = `sectors.SectorState`). Published on `/team/bands` and `/team/band_markers`, saved as `bands.json`; events in allocation.jsonl (`band_*`, `convoy_*`, `region_done`, `help_switch`) |
| band_step_m, band_min_advance_m, band_advance_timeout_s, band_pair_right, band_train_gap_m | 8.0, 1.0, 60.0, higher, 3.0 | strategy bands: [m] leader advance per step (= the allocator's view_distance; owner, not tuned); [m] shorter advance = blocked leader; [sim s] no leader progress this long ends an advance; which robot of a pair takes the right half (`higher` or `lower` numbered); [m] convoy train spacing: a follower leaves when the robot ahead drives and is this far ahead (route reservation 8 s × 0.25 m/s + 0.9 m = 2.9 m; added 2026-12-20, owner: "all robots move together") |
| strategy (`sector_division`) | coop | Ran in Gazebo many times (docs/TEST_RESULTS.md 5p to 5bb); not yet approved in RViz. Spec `docs/features/sector-division.md` plus the owner's fixes of 2026-12-20. Start from the assembled column; nobody waits blocked. **Start-up:** at t = 0 robots 6/7 (the rear group) back out (explorer `boot_direction` -1, `measure.ReverseCreep`: a closed loop on the live raw scan through the safety chain; robot 6 waits until robot 7 has made room, then follows); it ends `div_reverse_hold_s` after the space behind runs out, at `measure_max_run_m` or `measure_timeout_s`. d_back = distance backed + free distance still seen behind (`sector_division.RearReport`). The leader (`division_leader.py`, `sector_division.DivisionPlan`, formation frame of its start pose: u ahead, v left) leaves forward at t = 0 and measures along the centre line (`measure.MeasureRun`, steps of at most `measure_max_step_m`, kept `measure_goal_margin_m` short of the wall, until the free space ends, `measure_max_run_m` or `measure_timeout_s`; an early end is a lower bound). A refused or failed step is never re-sent unchanged: the next step is half as long, back to full after a success; below `measure_min_step_m` the run ends `blocked` (lower bound). All move together: at the same t = 0 robots 2-5 creep forward behind the robot in front (explorer `boot_follow`, `measure.TrainCreep` +1, the same closed loop as the rear creep), each only as far as its creep stop (`DivisionPlan.creep_stops`, `/team/division` `creep_stop_u`: its region's centre, at least `div_follow_clear_m` behind the stop of the robot in front, not behind its region's rear edge or its start); a follower at its stop has departed. A follower short of its stop follows the leader as a train in column order: it gets a `kind: depart` goal on the centre line `div_follow_clear_m` behind the robot in front (never past its stop) as soon as that is at least `measure_min_step_m` ahead; the start-up ends when the last follower's first step has succeeded or at `div_depart_timeout_s` (`startup` in `/team/division`). No wall in sight in the leader's run: the farthest wall ahead seen in any live report since, else at least the LiDAR's 12 m. Every robot reports its free distance ahead / behind / left / right (`free_extent.py`, `/team/free_extent`). **Division:** a provisional one from the first scans; once the leader's run and the rear reports are in (or after `div_rear_report_timeout_s`; then the back band stays open to the rear) one re-division (`div_max_redivisions`) into 4 equal bands: band 1 = 6/7, band 2 = 4/5, band 3 = 2/3, band 4 = leader; left / right split at the middle between the farthest left and right walls reported (`div_lateral_report_max_m`); the higher-numbered robot of a pair takes the right (`div_pair_right`); the leader sweeps the left of its band, the right side is free (grey). Measure / depart goals go through the normal chain (claim, explorer, Nav2, route reservation, separation guard, ultrasonic safety); their claims do not close frontiers to others. Robots not measuring or departing take only frontiers in their own region, the stripe nearest the inner margin first. **DONE** (`sector_division.DivisionState.update`): a region is done only when ALL hold: the start-up is over; a robot working in it has been inside it; `sector_done_ticks` ticks without a reachable frontier, counted only after the start-up; and the unknown share of its box (region clipped to the measured ends and side walls) in the merged map is below `div_done_unknown_frac`. **Stalled:** a region with `sector_done_ticks` ticks without a reachable frontier that is not DONE releases its robots (dispatched as below) and takes no robot for `div_stall_ticks` ticks, then opens again; it can still become DONE. **Make way:** a parked idle robot named in a teammate's route refusal ('parked conflict with robotK') gets one `kind: make_way` goal `div_make_way_m` ahead (toward the blocked goal) and aside (to its region's side), inside the measured box. **Dispatch:** a robot whose region is done or stalled goes at once to the open region with the most unknown area that has no helper yet (at most one helper per region; the owner is not a helper); ties by straight-line distance to the region (not the path distance); with no free region it waits (no region) and is dispatched again each tick. With every region done no frontier is offered, so `stop_rule:=completion` ends the run; otherwise `time_limit`. Published on `/team/division`, `/team/division_markers`, `/team/division_active`; saved as `division.json`; events in allocation.jsonl (`division`, `measure_*`, `depart_*`, `region_done` with `unknown_frac`, `region_stalled`, `region_reopened`, `make_way_*`, `sector_switch`) |
| div_direction | vertical | strategy sector_division: how the leader cuts the hall. `vertical`: bands across its way, each split left / right (every Gazebo run up to n7_rel_r19). `horizontal`: lanes along its way, each split rear / front; every robot gets the lane half that makes the ways short. `auto`: the leader estimates both when it has measured the hall and takes the faster one (`direction.py`, docs/adr/0003). Try the choice without Gazebo: `python3 eval/direction_check.py --suite --out <new folder>`. **`horizontal` and `auto` are UNVERIFIED IN GAZEBO.** |
| nav_speed | 0.3 | [m/s] RPP `desired_linear_vel` of every robot, written into the generated Nav2 YAML at launch (no config file changes); refused above `NAV_SPEED_LIMIT` 0.5 (wheel joint limit 15.38 rad/s, `ackermann_description/urdf/base.xacro:36`; also separation_guard MAX_SPEED) |
| div_pair_right, div_rear_report_timeout_s, div_max_redivisions, div_redivide_min_change_m, div_lateral_report_max_m, measure_timeout_s, measure_max_run_m, measure_max_step_m, measure_min_step_m, measure_goal_margin_m, extent_rate_hz | higher, 90.0, 1, 1.0, 11.5, 60.0, 30.0, 8.0, 1.0, 1.0, 1.0 | strategy sector_division. PROVISIONAL values, not measured (origin of each in `sector_division.py` / `measure.py`): rear timeout = run timeout + 30 s; lateral reading at the LiDAR's 12 m max range - 0.5 is not a wall; max step = view distance; min step = band min advance; goal margin = inflation 0.8 + 0.2 m; 1 Hz report |
| div_follow_clear_m, div_depart_timeout_s, div_reverse_hold_s, div_done_unknown_frac, div_stall_ticks, div_make_way_m | 3.0, 60.0, 3.0, 0.20, 30, 3.0 | strategy sector_division start-up and DONE rule (owner 2026-12-20). PROVISIONAL, not measured: follow gap = band_train_gap_m (route reservation 8 s x 0.25 m/s + 0.9 m); depart timeout = measure_timeout_s; reverse hold = 1.5 SLAM update intervals (2 s); unknown share 0.20: obstacles stay unknown inside, so 0 is unreachable; stall 30 ticks = 3 x sector_done_ticks; make-way 3.0 m = follow gap; to be checked in runs |
| div_done_stalled_unknown_m2 | 0.0 (off) | strategy sector_division, owner's option (b) of 2026-12-21: a region with no reachable frontier for `sector_done_ticks` ticks after the start-up is also DONE when less than this unknown area [m2] is left in its box, even if no robot has been inside it (`region_done` events and `allocator.json` `regions_done` carry `done_by`: `owner_rule` or `small_unknown`). 0 keeps the DONE rule unchanged. Reason: helpers2 run 2026-12-21, robot 5 looped between two stalled regions with 0.4-2.1 m2 unknown and visited=False. **UNVERIFIED IN GAZEBO** (offline tests `test/test_division_runtime.py`); no value is measured yet |
| sector_bias_m, sector_fade_s | 20.0, 120.0 | strategy sector_bias: [m of path cost] at the team start for a frontier straight opposite the robot's sector; [sim s] until the penalty is 0. PLANNED starting values, not measured (origin in `sector_bias.py`) |
| sector_done | help | strategy sector: `help` = a robot whose sector had no reachable frontier for `sector_done_ticks` ticks moves to the nearest unfinished sector (logged, `/team/sectors_active`, allocator.json `sector_switches`); `stop` = it stays idle |
| sector_done_ticks | 10 | allocator ticks (1 per sim s) without a reachable frontier before a sector is done |
| formation_leader_slot | 0 | index in the start layout of the formation's leader (catalogue slot 0); no robot name is hard-coded |
| real_time_factor | (world file) | Gazebo pacing, set through `/world/<name>/set_physics` after start-up (`physics.txt`); the world file is unchanged. All nodes and metrics use sim time |
| video_bag | (empty) | EVAL ONLY: directory of a zstd rosbag of light topics (`eval/video_feed.py`: overhead camera 1 Hz JPEG, merged map 0.2 Hz, robot markers) for `eval/make_video.sh` |
| video_camera_hfov | 1.0 | EVAL ONLY: [rad] horizontal field of view of the overhead video camera (`worlds.yaml` `overhead_camera` gives its pose); recorded in the manifest. 1.0 keeps the camera unchanged. The depot camera is at 8 m under the roof, so 1.0 shows only about 9 m of the ~40 m hall; 2.4 shows about 41 x 27 m, with wide-angle stretch at the edges. Accepted 0.1-2.8. No runtime node reads it |
| separation_guard, reservation | true, true | inter-robot safety layers |
| time_limit | 1200.0 | [sim s] hard cap after the team start |
| gui, rviz, rviz_config | false, false, '' | Gazebo GUI; RViz with `rviz/overlap.rviz`. `eval/rviz_check.sh`: `GUI=1` sets gui:=true (watched run, recorded in the manifest as `gazebo_gui`); strategy bands uses `rviz/bands.rviz`, sector_division `rviz/division.rviz` |
| out_dir | ~/.ros/langrobot_mapscale | node logs (allocator.json, merger.json, run.json, ...) |

## Nodes

| Node (executable) | Per | Subscribes | Publishes | Parameters |
|---|---|---|---|---|
| map_merger (merger.py) | team | `/robotK/map` | `/map` (latched) | n_robots, start_poses, out_dir, planning_map, clear_no_return (growing canvas; also `/map_planning` when planning_map) |
| frontier_allocator (allocator.py) | team | `/map`, `/team/pose`, `/team/status`, `/team/result`, `/team/start`, `/team/sectors` (strategy sector or sector_bias), `/team/bands` (strategy bands), `/team/division` (strategy sector_division) | `/team/assign` (strategy bands: convoy goals carry `kind: convoy`, `advance`; strategy sector_division: measurement goals carry `kind: measure`, `seq`), `/team/frontiers`, `/team/frontier_markers`, `/team/claim_markers`, `/team/allocator_status`, `/team/sectors_active` (strategy sector or bands: working sector / region per robot, done ones, empty ticks), `/team/division_active` (strategy sector_division: the same, region ids in `/team/division` order) | n_robots, out_dir, claim_radius, gain_weight, gain_discount, release_stale_claims, stale_ticks, abort_blacklists_frontier, planning_map, strategy, sector_done, sector_done_ticks, sector_bias_m, sector_fade_s |
| sector_leader (sector_leader.py) | team, in the leader's namespace; only strategy sector or sector_bias | `/team/sectors_active` | `/team/sectors` (latched JSON plan: centre, heading, sectors, robot_sector), `/team/sector_markers` (latched: boundaries, fills, "Robot K - SECTOR" labels) | n_robots, start_poses, formation_leader_slot |
| band_leader (band_leader.py) | team, in the leader's namespace; only strategy bands | `/team/start`, `/team/pose`, `/map` (`/map_planning` with planning_map), `/team/assign`, `/team/result`, `/team/sectors_active` | `/team/bands` (latched JSON: phase, advance, frame, cuts, regions, convoy, convoy targets, parameters, events), `/team/band_markers` (latched: cut lines, region fills, "Robot K - REGION" labels, convoy targets); file `bands.json` | n_robots, start_poses, formation_leader_slot, band_step_m, band_min_advance_m, band_advance_timeout_s, band_pair_right, planning_map, out_dir |
| division_leader (division_leader.py) | team, in the leader's namespace; only strategy sector_division | `/team/start`, `/team/pose`, `/team/status`, `/team/free_extent`, `/team/assign`, `/team/result`, `/team/division_active` | `/team/division` (latched JSON: phase, frame, ends, edges, v_split, regions with owners, labels, measuring robots, measure / depart targets, startup, departed, box, lateral walls, events), `/team/division_markers` (latched: band cuts, split line, region fills, "Robot K - band B, side" labels, measurement targets); file `division.json` | n_robots, start_poses, formation_leader_slot, div_*, measure_*, out_dir |
| free_extent (free_extent.py) | robot; only strategy sector_division | `/robotK/scan_filtered`, `/team/pose` | `/team/free_extent` (JSON: robot, t, pose, u, v, wall_m ahead/behind/left/right, travel_m ahead/behind; null = no wall within range) | robot_name, start_poses, formation_leader_slot, rate_hz, half_width_m |
| video_feed (eval/video_feed.py) | team; EVAL ONLY, only with video_bag | `/overhead/image`, `/map`, `/team/pose` | `/video/overhead/compressed` (JPEG, 1 Hz sim), `/video/map` (every 5 sim s), `/video/robots` (labelled arrows) | n_robots |
| team_coordinator (coordinator.py) | team | `/team/status`, `/team/pose`, `/team/result`, `/team/assign`, `/map`, `/robotK/map`, `/team/allocator_status` | `/team/start`, `/team/stop` | n_robots, time_limit, stop_rule, completion_ticks, plateau_eps_m2, plateau_window_s, min_attempts, out_dir |
| route_reservation (reservation.py) | team | `/team/route_request`, `/team/route_release`, `/team/pose` | `/team/route_reply` | out_dir |
| mapping_explorer (explorer.py) | robot | `/map`, `/team/assign`, `/team/start`, `/team/stop`, `/team/route_reply` | `/team/status`, `/team/result`, `/team/route_request`, `/team/route_release`, `/robotK/cmd_vel` (start-up drive) | robot_name, n_robots, out_dir, settle_time, goal_timeout, path_clearance, use_reservation, boot_mode, boot_direction (1; -1 = reverse start-up creep, set by the launch for the sector_division rear group), boot_follow (false; true = forward start-up creep behind the robot in front, set by the launch for sector_division robots 2-5), boot_reverse_max_m, boot_reverse_timeout_s, boot_reverse_hold_s (from measure_max_run_m, measure_timeout_s, div_reverse_hold_s) |
| team_awareness (team_awareness.py) | robot | `/robotK/scan`, `/team/pose`, TF, with nav_map also `/map_planning` or `/map` and `/team/nav_relax` | `/team/pose`, `/robotK/scan_filtered`, `/robotK/teammates_cloud`, `/robotK/map_nav` (nav_map), `/robotK/scan_slam` (free_rays: sensor rgbd) | robot_name, n_robots, spawn_pose, cluster_filter, nav_map, map_topic, free_rays |
| depth_scan (depth_scan.py) | robot; only sensor rgbd | `/robotK/depth` (sensor_msgs/Image) | `/robotK/scan` | scan_frame, fov, height, obstacle_height, range, pitch, max_rate_hz (10) |
| static_frames (static_frames.py) | one per launch, outside every robot's namespace | `/team/pose`, `/team/start` (only for the SLAM guard) | `/tf_static`: where each robot started in the map, and where the lens of its camera sits | parents, children, poses (x, y, z, yaw per frame), guard_robots, out_dir: with them it also restarts a SLAM that takes in no scan before the start (slam_guard.py) |
| ultrasonic_serial (ultrasonic_serial.py) | physical robot with `ultrasonic_port` | serial board, protocol in `usonic.py` | `/robotK/ultrasonic/<name>` | port, names, fov, min_range, max_range |
| wheel_gyro_odometry (wheel_gyro_odometry.py) | robot; sensor rgbd or `hardware:=true` | `/robotK/imu_broadcaster/imu`, wheel odometry, `/robotK/scan_filtered`, `/team/wall_direction`, `/team/walls` | `/robotK/odom_filtered` (`/robotK/odom` on physical robots), TF odom -> base_footprint, `/team/wall_direction`, `/team/walls` | odom_frame, base_frame, robot_name, start_x, start_y, start_yaw, wall_heading, wall_place, sensor_in_base, range |
| imu_bias (imu_bias.py) | robot; only with `odometry:=ekf` | `/robotK/imu_broadcaster/imu`, wheel odometry | `/robotK/imu_corrected` (read by the odometry filter) | none (constants in gyrobias.py) |
| separation_guard (separation_guard.py) | robot | `/team/pose`, `/robotK/cmd_vel_guard_in` | `/robotK/cmd_vel_nominal`, `/team/guard` | robot_name, n_robots, out_dir (protected node) |
| nav_stack (src/nav_stack.cpp) | robot | Nav2 | Nav2 | generated Nav2 YAML (leader_nav2_params.yaml reduced at launch) |
| slam_toolbox, ultrasonic_safety, controllers | robot | — | — | from ackermann_bringup / langrobot_formation (not in this package) |

Message payloads on `/team/*` are JSON in `std_msgs/String` (typed interfaces are a later phase).

## Configuration files

- `config/start_layouts.yaml`: world -> layout -> poses (row_default and spread: 7; passage_*: 1, the start of a
  drive-through test). `eval/check_worlds.py` checks every layout.
- `config/sensors.yaml`: the exploration sensor profiles (launch argument `sensor`).
- `config/worlds.yaml` (optional: a world without an entry is scored from its world file and has no overhead camera): per world the eval scoring canvas (not used by any runtime node), the scoring box, the overhead camera, the file, and the narrow
  passages (start layout, centre, goal, width) that `eval/drive_through.sh` drives through in Gazebo.
- `worlds/make_worlds.py`: generates `warehouse.sdf`, the ONE world of the experiments, from the pinned base;
  `worlds/factory_large.sdf` and `worlds/ground_truth/factory_large*` are copied unchanged from
  feature/factory-world (7f8df26). `worlds/ground_truth/` is scoring data and is not installed.

## Priors (what the stack knows in advance)
- **Known start poses: the one remaining prior.** Each robot's spawn pose in a common frame, set once in the launch
  file (`config/start_layouts.yaml`, launch/mapscale.launch.py:171) and given to the spawner, the spawn TF (:229),
  team_awareness `spawn_pose` (:252) and the merger `start_poses` (:280). Removal = Phase 8 (map registration).
- Nothing else: no prebuilt map, no world file, no ground truth, no per-world parameter in any runtime node
  (`test/test_runtime_priors.py`). The merge canvas grows with the map. `config/worlds.yaml` feeds Gazebo (world
  file, overhead camera), RViz (view) and eval/ only.

## Known limitations

- The measured experiments run in one world, `worlds/warehouse.sdf`; other worlds were functional checks (docs/TEST_RESULTS.md).
- Gazebo sensor noise is unseeded (no seed option in Fortress): repeated runs are not replays.
- The drive-through test (`eval/drive_through.sh`) scores the robot as the 0.2 m Nav2 circle on the true map, not its
  rectangular body: a lower bound on contact, not proof of none.
- The layouts hold 7 poses; the separation guard ranks robots by `layouts.robot_index` (any n).
- `eval/rviz_check.sh` records what `rviz/division.rviz` shows into `<run>/replay_bag` (`REPLAY_BAG=0`: not); `eval/replay.sh <run> [speed]`, or `./langrobot replay`, plays it.
- `eval/rviz_check.sh` always uses FastRTPS (`RMW_IMPLEMENTATION=rmw_fastrtps_cpp`), whatever the calling shell sets:
  CycloneDDS runs out of participant indices with 7 robots. `manifest.json` `rmw_implementation` records the middleware.
- **FastRTPS takes 100 participants on one computer** (one per process that uses ROS). Above it most processes stop hearing the clock and the team never starts. Seven D455
  robots have 88 lasting ones; `test_launch_modes.py` keeps it there. Before adding a process per robot, put the work into one that exists.
  `config/dds_one_computer.xml` gives the start more time and the pictures more room (docs/TEST_RESULTS.md 5bv).
  Every program that the launch file starts has a message box of its own (`dds_numbers.py`, 5cj). `python3 eval/message_start_test.py` checks a start without Gazebo.
  `eval/drive_through.sh` and `eval/run_scaling.sh` still inherit it from the shell (recorded, not fixed).
- Every finished robot may help in other regions, at most two helpers per region (`div_help_mode:=share`, owner's decision 2026-12-22; `leader` = the rule
  before). A robot without a region cleans up closed regions meanwhile.
- A frontier that is still there after two goals reached for it is given up: it does not keep its region open. The checklist lists its length and
  place, and allows it when the coverage is at least 98 % (owner's decision 2026-12-22).
- strategy sector_division: a closed (DONE) region gives out no more goals. When every region is closed and at least 1 m of
  frontier is left (`sector_division.work_beyond`), the team goes on with the coop allocation (`allocator.json`
  `cooperative_from`); less than that stays unscanned. `frontier_left_m` is the value when the region closed.
- Objects that are wider below or above the LiDAR plane (0.214 m) are not seen: pallets under crates, stairs, forks, table tops. The planner
  keeps 0.30 m, enough for a pallet edge of 0.15 m, not for an overhang (n7_rel_r11: collision with the stairs' contact block of depot.sdf,
  corrected since).
- A robot that is stuck with turning wheels gets a wrong position (n7_rel_r11: 1.4 m, 104 deg). `slip.py` notices it after about 2 s from the scan,
  stops the goal and backs the robot out (`slips` in `exploration_robotK.json`). It does not repair the position; that is up to SLAM.
- The station (allocator, merger, coordinator, reservation) is a single point of failure: without it the robots stop.
- sensor rgbd: PROVISIONAL camera values, narrower and shorter view than the LiDAR (slower missions); reversing relies on the
  ultrasonic sensors only. Start poses must be known (measured on real robots). The map is built on wheel + gyro odometry and
  nothing corrects its drift; the team explores cooperatively from the start, without hall regions (docs/adr/0002).
- `manifest.json` `machine_load_at_start.timing_usable`: only runs with a quiet machine are timing measurements.
- The coverage estimate of the coordinator is approximate (see METRICS.md) and is never a stop condition.
- Costmaps read the raw `/robotK/scan`, slam_toolbox reads `/robotK/scan_filtered`.
- strategy sector_division (UNVERIFIED IN GAZEBO): a backward run needs room for a forward U-turn (turning radius
  0.8 m, no reverse); in the 0.8 m column it was refused in the 2026-12-20 depot run (aborted at sim t 45 s). It is
  only tried when the rear wall is out of sight; a failed step is retried until `measure_timeout_s`, then the
  distance is a lower bound or none (back band open). A robot owning two regions
  after a re-division (the free side it took) works one of them at a time. The RViz view of `rviz/division.rviz` is
  the warehouse view of `rviz/bands.rviz`.
