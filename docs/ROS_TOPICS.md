# ROS topics: langrobot_mapscale

What the topics mean. The complete list by node, with types and parameters, is generated from the code: [reference/nodes.md](reference/nodes.md).

- `/team/*`, `/robotK/*`, `/map*`: exploration (`langrobot_mapscale`). Payloads on `/team/*` are JSON in `std_msgs/String` unless stated.
- `/langrobot/*`, `/leader/*`, `/follower_K/*`: leader and followers, formations (`langrobot_formation`). Typed messages of `langrobot_msgs`.

A topic change updates this file and every consumer in the same commit.

## Team topics (global names)

| Topic | Type | Publisher | Subscribers | Notes |
|---|---|---|---|---|
| `/map` | nav_msgs/OccupancyGrid | map_merger | frontier_allocator, band_leader, team_coordinator, mapping_explorer, video_feed | latched, merged map |
| `/map_planning` | nav_msgs/OccupancyGrid | map_merger (planning_map) | frontier_allocator, band_leader, view_planner, picture_recorder (only with picture_rule:=needed), Nav2 static layer | gap-filled copy |
| `/team/start` | String | team_coordinator | allocator, mapping_explorer, band_leader, division_leader | latched |
| `/team/stop` | String | team_coordinator | mapping_explorer | stop condition |
| `/team/pose` | String | team_awareness (each robot) | allocator, coordinator, reservation, guard, leaders, free_extent, video_feed, static_frames (SLAM guard), view_planner | 5 Hz; robot, t (when it was there), x, y, yaw, slam (true: placed by its own SLAM; false: start pose or last correction, and odometry) |
| `/team/status` | String | mapping_explorer | allocator, coordinator, division_leader | 2 Hz, `state` IDLE/..., `assignment` (id of the goal it holds) |
| `/team/assign` | String | frontier_allocator | mapping_explorer, coordinator, band_leader, division_leader, view_planner | `kind: convoy` (bands), `kind: measure` or `kind: depart` (a follower leaving the column) + `seq`, `kind: make_way` + `for` (a parked robot moving out of a teammate's route) (sector_division); `kind: visit`, `make_way`, `nudge` (creep ahead a little, no goal); `kind: view` (picture round); `kind: look` (into a gap that the exploration gave up); no `kind`: a place to explore; `way_max` [m] (looks into gaps, photo places): a robot whose own plan is longer gives the job back |
| `/team/result` | String | mapping_explorer | allocator, coordinator, band_leader, division_leader, view_planner | one per goal; `way_m` [m] with `DECLINED`: the way it planned, longer than `way_max`; it does not drive it |
| `/team/pictures` | String | picture_recorder | view_planner, picture_recorder of the other robots | `pictures:=true`: one per saved picture: robot, camera, x, y, yaw, fov |
| `/team/views` | String | view_planner | frontier_allocator | places where pictures are missing, and how many pieces are finished; a place with `from` [x, y] is a narrow aisle that is driven through from there over `via` [x, y]; `open` true: its other end is not seen yet. `aisles` lists all narrow aisles, also those not worth a drive; `still` [[goal id, gain], ...]: what the photo that a robot is driving to still adds, below 1 the allocator calls the robot back |
| `/team/view_markers` | MarkerArray | view_planner | RViz | green: finished, orange: pictures missing; 1.2 m above the others: the tops of the outer walls |
| `/team/route_request`, `/team/route_release` | String | mapping_explorer | route_reservation | |
| `/team/route_reply` | String | route_reservation | mapping_explorer | |
| `/team/wall_direction` | geometry_msgs/Vector3Stamped | wheel_gyro_odometry (each camera robot) | wheel_gyro_odometry of the others | 1 Hz; `frame_id` robot, `x` direction of the walls in the map [rad] as this robot has measured it itself, `y` its standard deviation [rad]; all robots use the weighted mean |
| `/team/walls` | String | wheel_gyro_odometry (each camera robot) | wheel_gyro_odometry of the others | every 2 s; JSON `robot`, `walls`: a list of `[x1, y1, x2, y2, front x, front y, standard deviation]` in the map [m], every wall this robot has stored itself |
| `/team/guard` | String | separation_guard | (logs) | |
| `/team/allocator_status` | String | frontier_allocator | team_coordinator, separation_guard | stop_rule completion; 1 Hz heartbeat of the station (silent for 10 s: the robots stop) |
| `/team/nav_relax` | String | mapping_explorer | team_awareness | `robot`, `until`: plan with small teammate discs, no way around a parked one was found |
| `/team/frontiers`, `/team/frontier_markers`, `/team/claim_markers` | String / MarkerArray | frontier_allocator | RViz, video bag | |
| `/team/sectors`, `/team/sector_markers` | String / MarkerArray | sector_leader | allocator, RViz | strategy sector, sector_bias |
| `/team/sectors_active` | String | frontier_allocator | sector_leader, band_leader | strategy sector, bands |
| `/team/bands`, `/team/band_markers` | String / MarkerArray | band_leader | allocator, RViz | strategy bands |
| `/team/division` | String | division_leader | frontier_allocator, mapping_explorer (boot_follow), video bag | NEW, strategy sector_division; latched. Fields include `measure_targets` (each with `kind` measure / depart), `startup` (true until every robot has left the column: no region DONE before), `departed`, `direction` (vertical / horizontal, since 2026-12-23), `frame` (the frame of the regions and of `box`: with horizontal it is the formation frame turned by 90 degrees), `start_frame` (the formation frame, for `creep_stop_u`), `box` (measured hall ends and side walls, in `frame`), `creep_stop_u` (robots 2-5: where the forward start-up creep ends; read by mapping_explorer) |
| `/team/division_markers` | MarkerArray | division_leader | RViz (`rviz/division.rviz`), video bag | NEW; latched |
| `/team/division_active` | String | frontier_allocator | division_leader, video bag | NEW; latched; `working`, `done`, `stalled`, `empty_ticks` |
| `/team/free_extent` | String | free_extent (each robot) | division_leader | NEW; 1 Hz (`extent_rate_hz`); `seen`: directions inside the sensor's field of view |

## Robot topics (added 2026-12-22)

| Topic | Type | Publisher | Subscribers | Notes |
|---|---|---|---|---|
| `/robotK/ultrasonic/<name>` | sensor_msgs/Range | ultrasonic_sim_adapter (simulation), ultrasonic_serial (physical robot) | ultrasonic_safety | 8 sensors; inf = nothing in range, nan = sensor broken |
| `/robotK/odom_filtered` | nav_msgs/Odometry | wheel_gyro_odometry (ekf_filter_node with `odometry:=ekf`) | - (its TF odom -> base_footprint is what the others use) | sensor rgbd; `/robotK/odom` on physical robots |
| `/robotK/imu_corrected` | sensor_msgs/Imu | imu_bias | ekf_filter_node (only with `odometry:=ekf`) | yaw rate without the gyro's bias |
| `/robotK/map_nav` | nav_msgs/OccupancyGrid | team_awareness (nav_map) | Nav2 global costmap static layer | latched; merged map with the teammates stamped in |
| `/robotK/depth` | sensor_msgs/Image | depth camera (or Gazebo bridge) | depth_scan | only `sensor:=rgbd`; 32FC1 [m] or 16UC1 [mm] |
| `/robotK/camera_info` | sensor_msgs/CameraInfo | camera driver | depth_scan | only `camera_info:=true` (auto on a robot): lens data of the depth picture; without them no scan. With `depth_topic:=` both names are those of the driver |
| `/robotK/scan` | sensor_msgs/LaserScan | LiDAR driver, Gazebo bridge, or depth_scan (`sensor:=rgbd`) | team_awareness, Nav2, ultrasonic_safety, explorer, merger | +inf = nothing in range, NaN = not measured |
| `/robotK/scan_slam` | sensor_msgs/LaserScan | team_awareness (free_rays) | slam_toolbox | only `sensor:=rgbd`; rays that saw nothing are given as free |
| `/video/overhead/compressed`, `/video/map`, `/video/robots` | CompressedImage / OccupancyGrid / MarkerArray | video_feed | video bag | EVAL ONLY |

## Per-robot topics (`/robotK/...`)

| Topic | Publisher | Subscribers |
|---|---|---|
| `scan` | Gazebo bridge | team_awareness, costmaps, ultrasonic_safety |
| `scan_filtered` | team_awareness | slam_toolbox, free_extent (sector_division) |
| `teammates_cloud` | team_awareness | Nav2 costmaps |
| `color_front/camera_info` | camera driver (`camera_info:=true`, auto on a robot) | picture_recorder: lens data of the colour picture; without them no picture |
| `color_front/image`, `color_front/depth_image` | Gazebo bridge `picture_bridge` (`pictures:=true`) | picture_recorder |
| `team_grid` | team_awareness (camera robots) | Nav2 local costmap: teammates where they are now, drawn anew 5 times a second |
| `map` | slam_toolbox | map_merger |
| `cmd_vel_guard_in` -> `cmd_vel_nominal` | twist_stamper -> separation_guard | ultrasonic_safety -> controller |

## Leader and followers (`/langrobot/...`)

| Topic | Type | Publisher | Subscribers | Notes |
|---|---|---|---|---|
| `leader_state` | LeaderState | leader_state_publisher | followers, fleet_monitor, metrics, RViz markers | 20 Hz; pose, speed, curvature, distance driven |
| `leader_trajectory` | LeaderTrajectory | leader_state_publisher | followers | 10 Hz; the driven path with the distance at every point |
| `follower_states` | FollowerState | every follower | the other followers, scan filter, fleet_monitor | 20 Hz each |
| `safety_state` | String | fleet_monitor | every ultrasonic_safety | 10 Hz; without it every robot stops |
| `estop` | Bool | operator (`fleet_cli estop`) | fleet_monitor, every ultrasonic_safety | true = stop now; released only with `reset` and `resume` |
| `fleet_status`, `fleet_events` | String | fleet_monitor | operator, swarm_mission | state and reason per robot |
| `formation_plan`, `formation_status`, `formation_assignment`, `formation_activation` | FormationPlan, FormationStatus, FormationAssignment, String | swarm_mission, formation_manager | followers, command line, RViz | latched |
| `mission_phase`, `mission_command` | String | swarm_mission / operator | command line, visualizer | |
| `/<robot>/safety_status` | SafetyStatus | ultrasonic_safety | fleet_monitor | why this robot is slow or stopped |

Services: `/langrobot/configure_formation` (ConfigureFormation: preview or execute any catalogue shape), `/langrobot/set_formation` (SetFormation: by number).
The leader drives with Nav2's action `/leader/navigate_to_pose`; RViz sends `/leader/goal_pose`.
