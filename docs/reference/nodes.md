# Nodes, topics and parameters

Written by `tools/make_reference.py` from the source code. Do not edit it by hand: change the code and run the tool again.
What each team topic means is in [ROS_TOPICS.md](../ROS_TOPICS.md). Nodes of Nav2, SLAM Toolbox and Gazebo are listed in the
[system design](../system-design.md).

## Exploring, mapping and sector division (`langrobot_mapscale`)

### frontier_allocator

`src/langrobot_mapscale/scripts/allocator.py`. Central frontier allocator.

| | Type | Name |
|---|---|---|
| listens to | OccupancyGrid | `/map` |
| listens to | OccupancyGrid | `/map_planning` |
| listens to | String | `/team/start` |
| listens to | String | `/team/pose` |
| listens to | String | `/team/status` |
| listens to | String | `/team/result` |
| publishes | String | `/team/assign` |
| publishes | String | `/team/frontiers` |
| publishes | MarkerArray | `/team/frontier_markers` |
| publishes | MarkerArray | `/team/claim_markers` |
| listens to | String | `/team/sectors` |
| listens to | String | `/team/bands` |
| publishes | String | `/team/sectors_active` |
| listens to | String | `/team/views` |
| listens to | String | `/team/division` |
| publishes | String | `/team/division_active` |
| publishes | String | `/team/allocator_status` |

| Parameter | Default |
|---|---|
| n_robots | `1` |
| out_dir | `'~/.ros/langrobot_mapscale'` |
| claim_radius | `alloc.CLAIM_RADIUS` |
| gain_weight | `alloc.GAIN_WEIGHT` |
| gain_discount | `False` |
| release_stale_claims | `False` |
| stale_ticks | `alloc.STALE_TICKS` |
| blacklist_expiry_s | `0.0` |
| strategy | `'coop'` |
| sector_bias_m | `sector_bias.DEFAULT_BIAS_M` |
| sector_fade_s | `sector_bias.DEFAULT_FADE_S` |
| sector_done | `'help'` |
| sector_done_ticks | `10` |
| div_done_unknown_frac | `sector_division.DEFAULT_DONE_UNKNOWN_FRAC` |
| div_stall_ticks | `sector_division.DEFAULT_STALL_TICKS` |
| div_max_helpers | `sector_division.DEFAULT_MAX_HELPERS` |
| div_share_min_m2 | `sector_division.DEFAULT_SHARE_MIN_M2` |
| div_done_stalled_unknown_m2 | `sector_division.DEFAULT_DONE_STALLED_UNKNOWN_M2` |
| div_goal_in_region | `True` |
| div_goal_region_margin_m | `sector_division.DEFAULT_GOAL_REGION_MARGIN_M` |
| div_visit_tries | `sector_division.DEFAULT_VISIT_TRIES` |
| div_goal_strict | `True` |
| div_help_mode | `sector_division.DEFAULT_HELP_MODE` |
| div_done_after_stalls | `sector_division.DEFAULT_DONE_AFTER_STALLS` |
| div_done_rule | `sector_division.DEFAULT_DONE_RULE` |
| div_inside_view_m | `DEFAULT_INSIDE_VIEW_M` |
| sensor_range | `12.0` |
| sensor_fov | `2 * math.pi` |
| nav_reverse | `False` |
| curve_radius_m | `0.0` |
| div_min_hop_m | `sector_division.DEFAULT_MIN_HOP_M` |
| view_round | `False` |
| view_time_s | `900.0` |
| view_per_m | `VIEW_PER_M` |
| taken_cost | `TAKEN_COST` |
| view_taken_cost | `VIEW_TAKEN_COST` |
| view_slow_s | `VIEW_SLOW_S` |
| view_near_m | `VIEW_NEAR_M` |
| div_make_way_m | `sector_division.DEFAULT_MAKE_WAY_M` |
| joint_tours | `False` |
| quick_goals | `False` |
| abort_blacklists_frontier | `False` |
| robot_lost_s | `health.DEFAULT_LOST_S` |
| robot_unfit_s | `health.DEFAULT_UNFIT_S` |
| div_first_timeout_s | `30.0` |
| planning_map | `False` |

### band_leader

`src/langrobot_mapscale/scripts/band_leader.py`. Band division of the formation leader (strategy:=bands).

| | Type | Name |
|---|---|---|
| publishes | String | `/team/bands` |
| publishes | MarkerArray | `/team/band_markers` |
| listens to | OccupancyGrid | `<topic>` |
| listens to | String | `/team/start` |
| listens to | String | `/team/pose` |
| listens to | String | `/team/assign` |
| listens to | String | `/team/result` |
| listens to | String | `/team/sectors_active` |

| Parameter | Default |
|---|---|
| n_robots | `1` |
| start_poses | `[0.0]` |
| formation_leader_slot | `0` |
| band_step_m | `bands.DEFAULT_STEP_M` |
| band_min_advance_m | `bands.DEFAULT_MIN_ADVANCE_M` |
| band_advance_timeout_s | `bands.DEFAULT_ADVANCE_TIMEOUT_S` |
| band_pair_right | `'higher'` |
| band_train_gap_m | `bands.DEFAULT_TRAIN_GAP_M` |
| out_dir | `'~/.ros/langrobot_mapscale'` |
| planning_map | `False` |

### team_coordinator

`src/langrobot_mapscale/scripts/coordinator.py`. Starts the team together and applies ONE stop condition, chosen by the parameter stop_rule:

| | Type | Name |
|---|---|---|
| listens to | String | `/team/status` |
| listens to | String | `/team/pose` |
| listens to | String | `/team/result` |
| listens to | String | `/team/assign` |
| listens to | OccupancyGrid | `/map` |
| listens to | String | `/team/allocator_status` |
| listens to | OccupancyGrid | `/<n>/map` |
| publishes | String | `/team/start` |
| publishes | String | `/team/stop` |

| Parameter | Default |
|---|---|
| n_robots | `1` |
| time_limit | `1200.0` |
| plateau_eps_m2 | `2.0` |
| plateau_window_s | `180.0` |
| min_attempts | `5` |
| stop_rule | `'plateau'` |
| completion_ticks | `alloc.COMPLETION_TICKS` |
| out_dir | `'~/.ros/langrobot_mapscale'` |
| robot_lost_s | `health.DEFAULT_LOST_S` |
| start_timeout_s | `0.0` |

### depth_scan

`src/langrobot_mapscale/scripts/depth_scan.py`. Depth camera -> LaserScan for sensor:=rgbd (config/sensors.yaml).

| | Type | Name |
|---|---|---|
| publishes | LaserScan | `scan` |
| listens to | Image | `depth` |
| listens to | CameraInfo | `camera_info` |

| Parameter | Default |
|---|---|
| scan_frame | `'camera_link'` |
| fov | `1.5184` |
| height | `0.1194` |
| obstacle_height | `[0.04, 0.4]` |
| range | `[0.3, 6.0]` |
| pitch | `0.0` |
| min_pixels | `1` |
| floor_slack_deg | `0.0` |
| camera_info | `False` |
| image | `[320, 200]` |
| noise_seed | `-1` |
| max_rate_hz | `10.0` |

### division_leader

`src/langrobot_mapscale/scripts/division_leader.py`. Formation-anchored sector division, the leader's side (strategy:=sector_division).

| | Type | Name |
|---|---|---|
| publishes | String | `/team/division` |
| publishes | MarkerArray | `/team/division_markers` |
| listens to | String | `/team/start` |
| listens to | String | `/team/pose` |
| listens to | String | `/team/status` |
| listens to | String | `/team/free_extent` |
| listens to | String | `/team/assign` |
| listens to | String | `/team/result` |
| listens to | String | `/team/division_active` |

| Parameter | Default |
|---|---|
| n_robots | `1` |
| start_poses | `[0.0]` |
| measure_timeout_s | `measure.DEFAULT_RUN_TIMEOUT_S` |
| measure_max_run_m | `measure.DEFAULT_MAX_RUN_M` |
| measure_max_step_m | `measure.DEFAULT_MAX_STEP_M` |
| measure_min_step_m | `measure.DEFAULT_MIN_STEP_M` |
| measure_goal_margin_m | `measure.DEFAULT_GOAL_MARGIN_M` |
| formation_leader_slot | `0` |
| div_pair_right | `'higher'` |
| div_rear_report_timeout_s | `sd.DEFAULT_REAR_REPORT_TIMEOUT_S` |
| div_max_redivisions | `sd.DEFAULT_MAX_REDIVISIONS` |
| div_redivide_min_change_m | `sd.DEFAULT_REDIVIDE_MIN_CHANGE_M` |
| div_lateral_report_max_m | `sd.DEFAULT_LATERAL_REPORT_MAX_M` |
| div_follow_clear_m | `sd.DEFAULT_FOLLOW_CLEAR_M` |
| div_depart_timeout_s | `sd.DEFAULT_DEPART_TIMEOUT_S` |
| sensor_range | `sd.LIDAR_MAX_RANGE_M` |
| div_direction | `sd.DEFAULT_DIRECTION` |
| out_dir | `'~/.ros/langrobot_mapscale'` |

### mapping_explorer

`src/langrobot_mapscale/scripts/explorer.py`. Goal executor, one per robot.

| | Type | Name |
|---|---|---|
| listens to | OccupancyGrid | `/map (parameter map_topic)` |
| listens to | String | `/team/start` |
| listens to | String | `/team/stop` |
| listens to | String | `/team/pose` |
| listens to | String | `/team/assign` |
| listens to | String | `/team/route_reply` |
| publishes | String | `/team/route_request` |
| publishes | String | `/team/route_release` |
| publishes | String | `/team/status` |
| publishes | String | `/team/result` |
| publishes | String | `/team/nav_relax` |
| uses action | FollowPath | `/<ns>/follow_path` |
| uses action | ComputePathToPose | `/<ns>/compute_path_to_pose` |
| publishes | Twist | `/<ns>/cmd_vel` |
| listens to | String | `/team/division` |
| listens to | LaserScan | `/<ns>/scan` |
| listens to | LaserScan | `/<ns>/scan_filtered` |

| Parameter | Default |
|---|---|
| robot_name | `'robot1'` |
| out_dir | `'~/.ros/langrobot_mapscale'` |
| settle_time | `3.0` |
| arrival_time | `self.settle` |
| goal_timeout | `150.0` |
| path_clearance | `0.28` |
| run_out | `False` |
| nav_reverse | `False` |
| use_reservation | `False` |
| map_topic | `'/map'` |
| nav_map | `False` |
| sensor_in_base | `list(LIDAR_IN_BASE)` |
| boot_mode | `'fixed_2m'` |
| boot_direction | `1` |
| boot_follow | `False` |
| boot_reverse_keep_clear_m | `0.0` |
| boot_reverse_max_m | `30.0` |
| boot_reverse_timeout_s | `60.0` |
| boot_reverse_hold_s | `3.0` |
| boot_turn_room_m | `TURN_ROOM_M` |

### free_extent

`src/langrobot_mapscale/scripts/free_extent.py`. Free-space extents of one robot along the formation axes (strategy:=sector_division, phase 3).

| | Type | Name |
|---|---|---|
| publishes | String | `/team/free_extent` |
| listens to | LaserScan | `/<ns>/scan_filtered` |
| listens to | String | `/team/pose` |

| Parameter | Default |
|---|---|
| robot_name | `'robot1'` |
| start_poses | `[0.0, 0.0, 0.0]` |
| formation_leader_slot | `0` |
| half_width_m | `measure.LATERAL_HALF_WIDTH_M` |
| sensor_in_base | `list(logic.LIDAR_IN_BASE)` |
| rate_hz | `1.0` |

### imu_bias

`src/langrobot_mapscale/scripts/imu_bias.py`. IMU -> odometry filter with the gyro's yaw bias removed (gyrobias.GyroBias).

| | Type | Name |
|---|---|---|
| publishes | Imu | `imu_corrected` |
| listens to | Odometry | `wheels` |
| listens to | Imu | `imu` |

### map_merger

`src/langrobot_mapscale/scripts/merger.py`. Known-spawn-pose map fusion.

| | Type | Name |
|---|---|---|
| listens to | OccupancyGrid | `/<name>/map` |
| publishes | OccupancyGrid | `/map` |
| listens to | LaserScan | `/<name>/scan` |
| listens to | LaserScan | `/<name>/scan_filtered` |
| publishes | OccupancyGrid | `/map_planning` |

| Parameter | Default |
|---|---|
| n_robots | `1` |
| start_poses | `Parameter.Type.DOUBLE_ARRAY` |
| diagnostic_fixed_canvas | `[0.0]` |
| out_dir | `''` |
| planning_map | `False` |
| clear_no_return | `False` |
| no_return_range | `NO_RETURN_RANGE` |
| no_return_free | `False` |

### picture_recorder

`src/langrobot_mapscale/scripts/picture_recorder.py`. Saves the colour pictures of the robots with the place and direction of the camera (launch argument pictures:=true).

| | Type | Name |
|---|---|---|
| listens to | OccupancyGrid | `/map_planning (parameter map_topic)` |
| listens to | String | `/team/pictures` |
| publishes | String | `/team/pictures` |
| listens to | Image | `<topic + '/image'>` |
| listens to | CameraInfo | `<topic + '/camera_info'>` |
| listens to | Image | `<topic + '/depth_image'>` |

| Parameter | Default |
|---|---|
| robots | `Parameter.Type.STRING_ARRAY` |
| cameras | `Parameter.Type.STRING_ARRAY` |
| mounts | `Parameter.Type.DOUBLE_ARRAY` |
| map_frame | `'map'` |
| base_link | `'base_footprint'` |
| fov | `1.0711` |
| jpeg_quality | `95` |
| step_m | `0.3` |
| turn_deg | `15.0` |
| min_free_gb | `3.0` |
| save_depth | `True` |
| out_dir | `''` |
| hold_s | `views.HOLD_S` |
| save_rule | `'all'` |
| sides | `views.STANDARD` |
| map_topic | `'/map_planning'` |
| max_rate_hz | `5.0` |
| camera_info | `False` |
| image | `[640, 400]` |

### route_reservation

`src/langrobot_mapscale/scripts/reservation.py`. Route reservation:

| | Type | Name |
|---|---|---|
| publishes | String | `/team/route_reply` |
| listens to | String | `/team/pose` |
| listens to | String | `/team/route_request` |
| listens to | String | `/team/route_release` |

| Parameter | Default |
|---|---|
| out_dir | `'~/.ros/langrobot_mapscale'` |
| v_res | `ir.V_RES` |
| robot_lost_s | `health.DEFAULT_LOST_S` |

### sector_leader

`src/langrobot_mapscale/scripts/sector_leader.py`. Sector assignment of the formation leader (strategy:=sector).

| | Type | Name |
|---|---|---|
| publishes | String | `/team/sectors` |
| publishes | MarkerArray | `/team/sector_markers` |
| listens to | String | `/team/sectors_active` |

| Parameter | Default |
|---|---|
| n_robots | `1` |
| start_poses | `[0.0]` |
| formation_leader_slot | `0` |

### separation_guard

`src/langrobot_mapscale/scripts/separation_guard.py`. Per-robot inter-robot safety term, between the navigation commands and the ultrasonic supervisor.

| | Type | Name |
|---|---|---|
| publishes | TwistStamped | `/<ns>/cmd_vel_nominal` |
| publishes | String | `/team/guard` |
| listens to | String | `/team/pose` |
| listens to | String | `/team/allocator_status` |
| listens to | TwistStamped | `/<ns>/cmd_vel_guard_in` |

| Parameter | Default |
|---|---|
| robot_name | `'robot1'` |
| out_dir | `'~/.ros/langrobot_mapscale'` |

### slam_guard

`src/langrobot_mapscale/scripts/slam_guard.py`. Starts a SLAM program that came up deaf again, before the mission (logic and reasons:

| | Type | Name |
|---|---|---|
| listens to | String | `/team/pose` |
| listens to | String | `/team/start` |

### team_awareness

`src/langrobot_mapscale/scripts/team_awareness.py`. One per robot:

| | Type | Name |
|---|---|---|
| publishes | String | `/team/pose` |
| publishes | LaserScan | `/<ns>/scan_filtered` |
| publishes | PointCloud2 | `/<ns>/teammates_cloud` |
| listens to | String | `/team/pose` |
| listens to | LaserScan | `/<ns>/scan` |
| publishes | OccupancyGrid | `/<ns>/team_grid` |
| publishes | OccupancyGrid | `/<ns>/map_nav` |
| listens to | OccupancyGrid | `/map (parameter map_topic)` |
| listens to | String | `/team/nav_relax` |
| publishes | LaserScan | `/<ns>/scan_slam` |

| Parameter | Default |
|---|---|
| robot_name | `'robot1'` |
| n_robots | `1` |
| spawn_pose | `Parameter.Type.DOUBLE_ARRAY` |
| cluster_filter | `True` |
| team_grid | `False` |
| nav_map | `False` |
| map_topic | `'/map'` |
| free_rays | `False` |

### ultrasonic_serial

`src/langrobot_mapscale/scripts/ultrasonic_serial.py`. Ultrasonic sensors of a physical robot:

| | Type | Name |
|---|---|---|
| publishes | Range | `ultrasonic/<s['name']>` |

| Parameter | Default |
|---|---|
| port | `''` |

### view_planner

`src/langrobot_mapscale/scripts/view_planner.py`. Which objects still need pictures, and from where (views.py).

| | Type | Name |
|---|---|---|
| listens to | OccupancyGrid | `/map_planning (parameter map_topic)` |
| listens to | String | `/team/pictures` |
| listens to | String | `/team/pose` |
| listens to | String | `/team/assign` |
| listens to | String | `/team/result` |
| publishes | String | `/team/views` |
| publishes | MarkerArray | `/team/view_markers` |

| Parameter | Default |
|---|---|
| camera_yaws | `[0.0]` |
| camera_fovs | `[1.0]` |
| save_rule | `'all'` |
| camera_up_deg | `0.0` |
| camera_z | `0.35` |
| wall_height_m | `0.0` |
| image | `[640, 400]` |
| out_dir | `''` |
| sides | `views.STANDARD` |
| offers | `40` |
| map_topic | `'/map_planning'` |

### wheel_gyro_odometry

`src/langrobot_mapscale/scripts/wheel_gyro_odometry.py`. Odometry of a robot without scan matching:

| | Type | Name |
|---|---|---|
| publishes | Odometry | `odom_filtered` |
| listens to | Imu | `imu` |
| listens to | Odometry | `wheels` |
| listens to | LaserScan | `scan` |
| publishes | Vector3Stamped | `/team/wall_direction` |
| listens to | Vector3Stamped | `/team/wall_direction` |
| publishes | String | `/team/walls` |
| listens to | String | `/team/walls` |

| Parameter | Default |
|---|---|
| odom_frame | `'odom'` |
| base_frame | `'base_footprint'` |
| sensor_in_base | `[0.0, 0.0, 0.0]` |
| range | `[0.3, 6.0]` |
| robot_name | `''` |
| start_yaw | `0.0` |
| start_x | `0.0` |
| start_y | `0.0` |
| wall_heading | `False` |
| wall_place | `False` |

## Leader, followers, formations and safety (`langrobot_formation`)

### fleet_cli

`src/langrobot_formation/langrobot_formation/fleet_cli.py`. Operator tool for the SOFTWARE stop (not a substitute for a hardware emergency stop).

| | Type | Name |
|---|---|---|
| publishes | String | `/langrobot/operator_command` |
| publishes | Bool | `/langrobot/estop` |
| listens to | String | `/langrobot/fleet_status` |

### fleet_monitor

`src/langrobot_formation/langrobot_formation/fleet_monitor.py`. Fleet monitor = swarm coordinator for safety:

| | Type | Name |
|---|---|---|
| listens to | PoseStamped | `/<leader>/goal_pose` |
| listens to | GoalStatusArray | `/<leader>/navigate_to_pose/_action/status` |
| publishes | PoseStamped | `/<leader>/goal_pose` |
| publishes | String | `/langrobot/safety_state` |
| publishes | String | `/langrobot/leader_wait` |
| publishes | String | `/langrobot/leadership` |
| publishes | String | `/langrobot/fleet_status` |
| publishes | String | `/langrobot/fleet_events` |
| listens to | String | `/langrobot/operator_command` |
| listens to | Bool | `/langrobot/estop` |
| listens to | String | `/langrobot/hold_request` |
| listens to | FormationAssignment | `/langrobot/formation_assignment` |
| listens to | String | `/langrobot/coordinator_heartbeat` |
| listens to | LeaderState | `/langrobot/leader_state` |
| listens to | FollowerState | `/langrobot/follower_states` |
| listens to | SafetyStatus | `/<r>/safety_status` |
| listens to | Odometry | `/<r>/odom` |
| listens to | TwistStamped | `/<r>/cmd_vel_stamped` |
| uses service | CancelGoal | `/<leader>/navigate_to_pose/_action/cancel_goal` |

| Parameter | Default |
|---|---|
| registry_file | `''` |
| navigation_capable | `[self.leader]` |
| coordinator_timeout | `3.0` |
| require_coordinator | `False` |

### follower_controller

`src/langrobot_formation/langrobot_formation/follower_controller.py`. Follower formation controller (one instance per follower).

| | Type | Name |
|---|---|---|
| listens to | Odometry | `/<robot>/odom` |
| listens to | String | `/langrobot/leadership` |
| listens to | TransformStamped | `/langrobot/<robot>/map_to_odom` |
| publishes | TwistStamped | `<cmd_topic>` |
| publishes | FollowerState | `/langrobot/follower_states` |
| listens to | LeaderState | `/langrobot/leader_state` |
| listens to | LeaderTrajectory | `/langrobot/leader_trajectory` |
| listens to | FollowerState | `/langrobot/follower_states` |
| listens to | FormationAssignment | `/langrobot/formation_assignment` |
| listens to | String | `<activation_topic>` |

| Parameter | Default |
|---|---|
| robot_name | `'follower_1'` |
| robot_id | `0` |
| slot_index | `1` |
| global_frame | `'map'` |
| base_frame | `f'{self.robot}/base_footprint'` |
| control_rate | `20.0` |
| stale_timeout | `0.5` |
| localization | `'external'` |
| initial_pose | `[0.0, 0.0, 0.0]` |
| odom_reference_offset | `0.13` |
| odom_timeout | `0.5` |
| max_correction_jump | `0.3` |
| require_lease | `False` |
| stale_peer_after | `1.0` |
| stale_peer_margin | `0.3` |
| radio_loss | `0.0` |
| cmd_topic | `f'/{self.robot}/cmd_vel_stamped'` |
| activation_topic | `''` |

### formation_cli

`src/langrobot_formation/langrobot_formation/formation_cli.py`. Operator command line for formations.

| | Type | Name |
|---|---|---|
| listens to | FormationStatus | `/langrobot/formation_status` |
| uses service | SetFormation | `/langrobot/set_formation` |

### formation_cli

`src/langrobot_formation/langrobot_formation/formation_cli_v2.py`. Universal formation CLI (sub-commands of formation_cli; reference:

| | Type | Name |
|---|---|---|
| listens to | FormationPlan | `/langrobot/formation_plan` |
| listens to | String | `/langrobot/mission_phase` |
| uses service | ConfigureFormation | `/langrobot/configure_formation` |
| listens to | FormationStatus | `/langrobot/formation_status` |

### formation_manager

`src/langrobot_formation/langrobot_formation/formation_manager.py`. Formation manager:

| | Type | Name |
|---|---|---|
| publishes | FormationStatus | `/langrobot/formation_status` |
| publishes | FormationAssignment | `/langrobot/formation_assignment` |
| publishes | String | `/langrobot/hold_request` |
| publishes | PoseStamped | `/<leader>/goal_pose` |
| listens to | String | `/langrobot/safety_state` |
| listens to | String | `/langrobot/fleet_status` |
| listens to | LeaderState | `/langrobot/leader_state` |
| listens to | LeaderTrajectory | `/langrobot/leader_trajectory` |
| listens to | FollowerState | `/langrobot/follower_states` |
| listens to | OccupancyGrid | `/map` |
| listens to | GoalStatusArray | `/<leader>/navigate_to_pose/_action/status` |
| listens to | String | `/langrobot/formation_activation` |
| offers service | SetFormation | `/langrobot/set_formation` |
| listens to | String | `/langrobot/mission_phase` |
| uses service | ConfigureFormation | `/langrobot/mission/configure_formation` |
| offers service | ConfigureFormation | `/langrobot/configure_formation` |

| Parameter | Default |
|---|---|
| registry_file | `''` |
| corridor_half_width | `0.25` |
| initial_path_offsets | `[0.0]` |
| initial_lateral_offsets | `[0.0]` |

### formation_visualizer

`src/langrobot_formation/langrobot_formation/formation_visualizer.py`. RViz markers for the formation (publishes /langrobot/formation_markers at 5 Hz).

| | Type | Name |
|---|---|---|
| publishes | MarkerArray | `/langrobot/formation_markers` |
| listens to | FollowerState | `/langrobot/follower_states` |
| listens to | LeaderState | `/langrobot/leader_state` |
| listens to | SafetyStatus | `/<n>/safety_status` |

| Parameter | Default |
|---|---|
| global_frame | `'map'` |
| robots | `['leader']` |
| robot_ids | `[1]` |
| robot_colors | `[0.8, 0.8, 0.8]` |
| trail_points | `400` |

### langrobot_goal_sender

`src/langrobot_formation/langrobot_formation/goal_sender.py`. Send NavigateToPose goals to the leader's Nav2 (sequentially) and report the results.

| | Type | Name |
|---|---|---|
| uses action | NavigateToPose | `/<ns>/navigate_to_pose` |
| uses service | CancelGoal | `/<ns>/navigate_to_pose/_action/cancel_goal` |
| publishes | PoseStamped | `/langrobot/leader_goal` |
| listens to | LeaderState | `/langrobot/leader_state` |

### leader_state_publisher

`src/langrobot_formation/langrobot_formation/leader_state_publisher.py`. Leader communication node.

| | Type | Name |
|---|---|---|
| publishes | LeaderState | `/langrobot/leader_state` |
| publishes | LeaderTrajectory | `/langrobot/leader_trajectory` |
| publishes | Path | `/langrobot/leader_trajectory_path` |
| listens to | Odometry | `/<leader>/odom` |
| listens to | GoalStatusArray | `/<leader>/navigate_to_pose/_action/status` |
| listens to | PoseStamped | `/langrobot/reseed_trajectory` |
| listens to | String | `/langrobot/trajectory_control` |

| Parameter | Default |
|---|---|
| leader_name | `'leader'` |
| robot_id | `0` |
| global_frame | `'map'` |
| base_frame | `f'{self.leader}/base_footprint'` |
| state_rate | `20.0` |
| trajectory_rate | `10.0` |
| sample_spacing | `0.05` |
| history_length | `12.0` |
| seed_length | `6.0` |
| publish_enabled | `True` |
| localization_timeout | `1.0` |

### metrics_logger

`src/langrobot_formation/langrobot_formation/metrics_logger.py`. Formation metrics from the running simulation.

| | Type | Name |
|---|---|---|
| listens to | OccupancyGrid | `/map` |
| listens to | TFMessage | `/langrobot/ground_truth` |
| listens to | FollowerState | `/langrobot/follower_states` |
| listens to | LeaderState | `/langrobot/leader_state` |
| listens to | String | `/langrobot/mission_phase` |

| Parameter | Default |
|---|---|
| robots | `['leader'] + [f'follower_{i}' for i in range(1, 7)]` |
| period | `0.5` |
| footprint_length | `0.34` |
| footprint_width | `0.2` |
| output_dir | `'~/.ros/langrobot_metrics'` |
| leader_spawn | `[0.0, 0.0, 0.0]` |

### mission_cli

`src/langrobot_formation/langrobot_formation/mission_cli.py`. Operator commands for the swarm mission (swarm_sim.launch.py, operator_flow:=true).

| | Type | Name |
|---|---|---|
| listens to | String | `/langrobot/mission_phase` |
| listens to | String | `/langrobot/assembly_preview` |
| listens to | String | `/langrobot/exploration_status` |
| publishes | String | `/langrobot/mission_command` |

### sim_positioning

`src/langrobot_formation/langrobot_formation/sim_positioning.py`. Simulated external positioning for the followers (UWB / RTK / motion-capture stand-in).

| | Type | Name |
|---|---|---|
| publishes | TransformStamped | `/langrobot/<ns>/map_to_odom` |
| listens to | Odometry | `/<ns>/odom` |
| listens to | TFMessage | `/langrobot/ground_truth` |

| Parameter | Default |
|---|---|
| robots | `[f'follower_{i}' for i in range(1, 7)]` |
| leader_spawn | `[0.0, 0.0, 0.0]` |
| noise_xy | `0.02` |
| noise_yaw | `0.01` |
| filter_alpha | `0.2` |
| rate | `10.0` |
| seed | `-1` |
| global_frame | `'map'` |

### swarm_mission

`src/langrobot_formation/langrobot_formation/swarm_mission.py`. LangRobot swarm mission:

| | Type | Name |
|---|---|---|
| publishes | String | `/langrobot/mission_phase` |
| publishes | String | `/langrobot/coordinator_heartbeat` |
| listens to | String | `/langrobot/safety_state` |
| publishes | String | `/langrobot/formation_activation` |
| publishes | PoseStamped | `/langrobot/reseed_trajectory` |
| publishes | String | `/langrobot/trajectory_control` |
| listens to | LeaderTrajectory | `/langrobot/leader_trajectory` |
| listens to | String | `/langrobot/mission_command` |
| publishes | String | `/langrobot/exploration_status` |
| publishes | String | `/langrobot/assembly_preview` |
| listens to | GoalStatusArray | `/<leader_ns>/navigate_to_pose/_action/status` |
| listens to | PoseStamped | `/<leader_ns>/goal_pose` |
| publishes | MarkerArray | `/langrobot/mission_markers` |
| publishes | TwistStamped | `/<r>/<cmd_topic>` |
| listens to | SafetyStatus | `/<r>/safety_status` |
| listens to | LeaderState | `/langrobot/leader_state` |
| listens to | FollowerState | `/langrobot/follower_states` |
| listens to | TFMessage | `/langrobot/ground_truth` |
| listens to | OccupancyGrid | `<e.get('map_topic', '/map')>` |
| uses action | NavigateToPose | `/<leader_ns>/navigate_to_pose` |
| uses action | ComputePathToPose | `/<leader_ns>/compute_path_to_pose` |
| publishes | FormationPlan | `/langrobot/formation_plan` |
| offers service | ConfigureFormation | `/langrobot/mission/configure_formation` |
| uses service | CancelGoal | `/<leader_ns>/navigate_to_pose/_action/cancel_goal` |
| listens to | String | `/langrobot/fleet_status` |
| listens to | TwistStamped | `/<r>/cmd_vel_stamped` |

| Parameter | Default |
|---|---|
| config_file | `''` |
| world_file | `''` |
| leader_spawn | `[0.0, 0.0, 0.0]` |
| seed | `0` |
| explore | `True` |
| operator_flow | `False` |
| max_exploration_time | `2400.0` |
| report_dir | `'~/.ros/langrobot_missions'` |
| registry_file | `''` |
| assembly_mode | `'simultaneous'` |
| cmd_topic | `'cmd_vel_stamped'` |
| safety_enabled | `False` |

### teammate_scan_filter

`src/langrobot_formation/langrobot_formation/teammate_scan_filter.py`. Remove teammate (follower) returns from the leader's LiDAR scan for SLAM.

| | Type | Name |
|---|---|---|
| publishes | LaserScan | `<out_topic>` |
| listens to | LaserScan | `<in_topic>` |
| listens to | FollowerState | `/langrobot/follower_states` |
| publishes | PointCloud2 | `/leader/teammates_cloud` |

| Parameter | Default |
|---|---|
| global_frame | `'map'` |
| fallback_frame | `'leader/odom'` |
| mask_radius | `0.35` |
| expected_followers | `6` |
| startup_timeout | `30.0` |
| stale_after | `1.0` |
| stale_margin | `0.3` |
| input_topic | `'/leader/scan'` |
| output_topic | `'/leader/scan_filtered'` |
| footprint_length | `0.34` |
| footprint_width | `0.2` |

### ultrasonic_safety

`src/langrobot_formation/langrobot_formation/ultrasonic_safety.py`. Per-robot ultrasonic safety supervisor and command arbiter (one instance in each /<ns>).

| | Type | Name |
|---|---|---|
| publishes | TwistStamped | `/<ns>/cmd_vel_stamped` |
| listens to | Bool | `/langrobot/estop` |
| listens to | String | `/langrobot/safety_state` |
| listens to | LaserScan | `<scan_topic>` |
| listens to | String | `<wait_topic>` |
| publishes | SafetyStatus | `/<ns>/safety_status` |
| listens to | Range | `/<ns>/ultrasonic/<s>` |
| listens to | TwistStamped | `/<ns>/cmd_vel_nominal` |
| listens to | Odometry | `/<ns>/odom` |

| Parameter | Default |
|---|---|
| robot_id | `0` |
| robot_name | `'leader'` |
| config_file | `''` |
| nominal_timeout | `0.25` |
| require_safety_authority | `False` |
| heartbeat_timeout | `0.5` |
| required_scan_topic | `''` |
| scan_timeout | `0.5` |
| wait_topic | `''` |
| radio_loss | `0.0` |

### ultrasonic_sim_adapter

`src/langrobot_formation/langrobot_formation/ultrasonic_sim_adapter.py`. SIMULATION ONLY:

| | Type | Name |
|---|---|---|
| publishes | Range | `<key>` |
| listens to | LaserScan | `/<ns>/ultrasonic/<arr>/scan` |

| Parameter | Default |
|---|---|
| robots | `['leader']` |
| sensors | `['front', 'front_left', 'front_right']` |
| field_of_view | `0.2618` |
| min_range | `0.03` |
| max_range | `2.5` |
| rear_field_of_view | `0.5236` |
| drop | `['']` |
| invalid | `['']` |
| stuck_clear | `['']` |
| frozen | `['']` |
| config_file | `''` |
| front_array_x | `0.17` |
| rear_array_x | `-0.175` |
