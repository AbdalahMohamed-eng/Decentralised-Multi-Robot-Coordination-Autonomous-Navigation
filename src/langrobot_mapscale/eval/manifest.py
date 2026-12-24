#!/usr/bin/env python3
"""Run manifest.    manifest.py <run_dir> <n> --world W.sdf --time-limit S [--layout L --seed K ...] [--trial K]

Resolves the start poses exactly as the launch file does (layouts.py: layout, then seeded jitter) and refuses
(exit 2) a layout that fails eval/check_worlds.check_layout on the true map.

seed: drives every random choice of the stack. Today the only one is the optional start-pose jitter (off by
default); allocation tie-breaks are deterministic (alloc.assign sorts by cost, then robot, then frontier). Gazebo
Fortress (ign gazebo 6) has no seed option, so its sensor noise (LiDAR gaussian, stddev 0.01 m) is UNSEEDED:
repeated runs with the same seed are repeated runs, not replays. They are told apart by `trial`."""
import argparse
import datetime
import hashlib
import json
import os
import platform
import re
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
REPO = os.path.dirname(PKG)
sys.path.insert(0, os.path.join(PKG, 'langrobot_mapscale'))
sys.path.insert(0, HERE)
import check_worlds  # noqa: E402
import layouts  # noqa: E402
import sectors  # noqa: E402
import worldmap  # noqa: E402

ROS_PACKAGES = ['rclcpp', 'fastrtps', 'rmw-fastrtps-cpp', 'cyclonedds', 'rmw-cyclonedds-cpp', 'slam-toolbox', 'navigation2', 'gz-ros2-control',
                'controller-manager', 'ackermann-steering-controller', 'ros-gz-sim', 'ros-gz-bridge', 'tf2-ros',
                'rviz2']


def constants(path, names):
    text = open(path).read()
    return {n: re.search(rf'^{n}\s*=\s*([^#\n]+)', text, re.M).group(1).strip() for n in names}


def run(*cmd):
    return subprocess.run(cmd, capture_output=True, text=True, check=False).stdout.strip()


def sha(path):
    with open(path, 'rb') as fh:
        return hashlib.sha256(fh.read()).hexdigest()


def git(repo):
    return {'path': repo, 'branch': run('git', '-C', repo, 'rev-parse', '--abbrev-ref', 'HEAD'),
            'commit': run('git', '-C', repo, 'rev-parse', 'HEAD'),
            'uncommitted': run('git', '-C', repo, 'status', '--porcelain').splitlines()[:30]}


def installed_code():
    """Does the installed package (what ros2 launch runs) equal the source tree whose commit is recorded? Run n7_rel_r6b
    (2026-12-22) ran the build of commit c2f7bc2 while its manifest said 88379b8."""
    try:
        from ament_index_python.packages import PackageNotFoundError, get_package_prefix
        prefix = get_package_prefix('langrobot_mapscale')
    except (ImportError, PackageNotFoundError):                  # no ROS here (unit tests)
        return {'prefix': None, 'differs': None}
    differs = []
    for sub, src in (('lib', 'scripts'), ('lib', 'langrobot_mapscale'), ('share', 'launch'), ('share', 'config')):
        base = os.path.join(prefix, sub, 'langrobot_mapscale', *([src] if sub == 'share' else []))
        for f in sorted(os.listdir(os.path.join(PKG, src))):
            path = os.path.join(PKG, src, f)
            if not f.endswith(('.py', '.yaml')) or f == '__init__.py' or not os.path.isfile(path):
                continue
            inst = os.path.join(base, f)
            if not os.path.exists(inst) or sha(inst) != sha(path):
                differs.append(f'{src}/{f}')
    return {'prefix': prefix, 'differs': differs}


# A run is usable as a timing measurement (wall/sim, CPU, latencies) only if the machine was quiet when it started
# (owner's rule, 2026-12-19: no timing while another session loads the machine). Thresholds chosen, not measured:
TIMING_LOAD1_MAX = 2.0        # 1-min load average before the launch (8 hardware threads)
TIMING_PROC_CPU_MAX = 25.0    # [% of one core] no other process above this


def machine_load():
    """Load average and the processes using CPU now (before this run's launch), and whether timing is usable."""
    load1, load5, load15 = os.getloadavg()
    busy = []
    try:
        out = subprocess.run(['ps', '-eo', 'pid=,pcpu=,etimes=,args=', '--sort=-pcpu'], capture_output=True,
                             text=True, timeout=10).stdout.splitlines()
        for line in out[:15]:
            pid, pcpu, etimes, args = line.split(None, 3)
            if float(pcpu) > TIMING_PROC_CPU_MAX and int(pid) != os.getpid():
                busy.append({'pid': int(pid), 'pcpu': float(pcpu), 'elapsed_s': int(etimes), 'cmd': args[:160]})
    except (OSError, subprocess.SubprocessError, ValueError) as e:
        busy.append({'error': str(e)})
    return {'loadavg_1_5_15': [round(load1, 2), round(load5, 2), round(load15, 2)], 'busy_processes': busy,
            'timing_usable': load1 <= TIMING_LOAD1_MAX and not busy,
            'rule': f'load1 <= {TIMING_LOAD1_MAX} and no process > {TIMING_PROC_CPU_MAX} % of one core'}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('run_dir')
    ap.add_argument('n', type=int)
    ap.add_argument('--world', required=True)
    ap.add_argument('--time-limit', type=float, required=True)
    # frontier allocation; defaults = the 1/2/7 campaign (launch arguments of the same names)
    ap.add_argument('--claim-radius', type=float, default=3.0)
    ap.add_argument('--gain-weight', type=float, default=0.1)
    ap.add_argument('--gain-discount', choices=['true', 'false'], default='false')
    ap.add_argument('--release-stale-claims', choices=['true', 'false'], default='false')
    ap.add_argument('--abort-blacklists-frontier', choices=['true', 'false'], default='false')
    ap.add_argument('--blacklist-expiry-s', type=float, default=0.0)
    ap.add_argument('--boot-mode', choices=['fixed_2m', 'scan_limited'], default='fixed_2m')
    ap.add_argument('--stale-ticks', type=int, default=3)
    ap.add_argument('--trial', type=int, default=None, help='repeat index of this configuration')
    # experiment foundations (launch arguments of the same names; defaults = the 1/2/7 campaign)
    ap.add_argument('--layout', default=layouts.DEFAULT_LAYOUT)
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--sensor', default='lidar', help='profile of config/sensors.yaml')
    ap.add_argument('--odometry', choices=['wheel_gyro', 'ekf'], default='wheel_gyro', help='used without scan matching (depth camera)')
    ap.add_argument('--wall-heading', choices=['true', 'false'], default='true')
    ap.add_argument('--nav-team-map', choices=['auto', 'true', 'false'], default='auto')
    ap.add_argument('--start-jitter-xy', type=float, default=0.0)
    ap.add_argument('--start-jitter-yaw', type=float, default=0.0)
    ap.add_argument('--stop-rule', choices=['plateau', 'completion'], default='plateau')
    ap.add_argument('--completion-ticks', type=int, default=30)
    ap.add_argument('--nav-allow-unknown', choices=['true', 'false'], default='false')
    ap.add_argument('--planning-map', choices=['true', 'false'], default='false')
    ap.add_argument('--clear-no-return', choices=['true', 'false'], default='false')
    ap.add_argument('--diagnostic-fixed-canvas', default='')
    ap.add_argument('--real-time-factor', default='')
    ap.add_argument('--headless', choices=['0', '1'], default='0')
    ap.add_argument('--video-camera-hfov', type=float, default=1.0)
    ap.add_argument('--slam-profile', default='')
    ap.add_argument('--strategy', choices=['coop', 'sector', 'sector_bias', 'bands', 'sector_division'],
                    default='coop')
    ap.add_argument('--nav-speed', type=float, default=0.3)
    ap.add_argument('--div-direction', choices=['auto', 'vertical', 'horizontal'], default='vertical')
    ap.add_argument('--div-pair-right', choices=['higher', 'lower'], default='higher')
    ap.add_argument('--div-rear-report-timeout-s', type=float, default=90.0)
    ap.add_argument('--div-max-redivisions', type=int, default=1)
    ap.add_argument('--div-redivide-min-change-m', type=float, default=1.0)
    ap.add_argument('--div-lateral-report-max-m', type=float, default=11.5)
    ap.add_argument('--measure-timeout-s', type=float, default=60.0)
    ap.add_argument('--measure-max-run-m', type=float, default=30.0)
    ap.add_argument('--measure-max-step-m', type=float, default=12.0)
    ap.add_argument('--measure-min-step-m', type=float, default=1.0)
    ap.add_argument('--measure-goal-margin-m', type=float, default=1.0)
    ap.add_argument('--extent-rate-hz', type=float, default=1.0)
    ap.add_argument('--div-follow-clear-m', type=float, default=3.0)
    ap.add_argument('--div-depart-timeout-s', type=float, default=60.0)
    ap.add_argument('--div-reverse-hold-s', type=float, default=3.0)
    ap.add_argument('--div-done-unknown-frac', type=float, default=0.20)
    ap.add_argument('--div-stall-ticks', type=int, default=30)
    ap.add_argument('--div-make-way-m', type=float, default=3.0)
    ap.add_argument('--div-max-helpers', type=int, default=2)
    ap.add_argument('--div-share-min-m2', type=float, default=10.0)
    ap.add_argument('--div-done-stalled-unknown-m2', type=float, default=0.0)
    ap.add_argument('--div-goal-in-region', default='true')
    ap.add_argument('--div-goal-region-margin-m', type=float, default=0.5)
    ap.add_argument('--div-visit-tries', type=int, default=2)
    ap.add_argument('--div-goal-strict', default='true')
    ap.add_argument('--div-help-mode', default='leader')
    ap.add_argument('--div-done-after-stalls', type=int, default=2)
    ap.add_argument('--div-done-rule', default='frontiers')
    ap.add_argument('--div-inside-view-m', type=float, default=11.0)
    ap.add_argument('--div-rear-keep-clear-m', type=float, default=1.5)
    ap.add_argument('--band-step-m', type=float, default=8.0)
    ap.add_argument('--band-min-advance-m', type=float, default=1.0)
    ap.add_argument('--band-advance-timeout-s', type=float, default=60.0)
    ap.add_argument('--band-pair-right', choices=['higher', 'lower'], default='higher')
    ap.add_argument('--band-train-gap-m', type=float, default=3.0)
    ap.add_argument('--gui', choices=['0', '1'], default='0')
    ap.add_argument('--sector-bias-m', type=float, default=20.0)
    ap.add_argument('--sector-fade-s', type=float, default=120.0)
    ap.add_argument('--sector-done', choices=['help', 'stop'], default='help')
    ap.add_argument('--sector-done-ticks', type=int, default=10)
    ap.add_argument('--formation-leader-slot', type=int, default=0)
    ap.add_argument('--nav-reverse', choices=['auto', 'true', 'false'], default='auto')
    ap.add_argument('--pictures', choices=['true', 'false'], default='false')
    ap.add_argument('--picture-step-m', type=float, default=0.3)
    ap.add_argument('--picture-turn-deg', type=float, default=15.0)
    ap.add_argument('--picture-rule', choices=['needed', 'all'], default='all')
    ap.add_argument('--view-near-m', type=float, default=0.0)
    ap.add_argument('--view-round', choices=['true', 'false'], default='true')
    ap.add_argument('--view-time-s', type=float, default=900.0)
    ap.add_argument('--allow-layout-problems', choices=['0', '1'], default='0',
                    help='1: run although check_layout reports problems (owner decision, one run; recorded)')
    ap.add_argument('--explorer', choices=['true', 'false'], default='true',
                    help='false: drive-through test, no explorer/allocator/coordinator')
    a = ap.parse_args()
    wname = layouts.world_name(a.world)
    wcfg = check_worlds.world_config(layouts.load(os.path.join(PKG, 'config', 'worlds.yaml')), wname, a.world)
    sensor_file = os.path.join(PKG, 'config', 'sensors.yaml')
    sensor = layouts.sensor_profile(sensor_file, a.sensor)
    table = layouts.load(os.path.join(PKG, 'config', 'start_layouts.yaml'))
    start = layouts.jitter(layouts.poses(table, wname, a.layout, a.n), a.seed, a.start_jitter_xy, a.start_jitter_yaw)
    code = installed_code()
    if code['differs'] and os.environ.get('ALLOW_STALE_INSTALL') != '1':
        raise SystemExit('the installed langrobot_mapscale is not this source tree, build it first (colcon build):\n  '
                         + '\n  '.join(code['differs']))
    problems = check_worlds.check_layout(worldmap.true_map(a.world), start)
    if problems and a.allow_layout_problems != '1':
        raise SystemExit('start layout refused:\n  ' + '\n  '.join(problems))
    foundations = {'world_name': wname, 'layout': a.layout, 'seed': a.seed, 'start_jitter_xy': a.start_jitter_xy,
                   'start_jitter_yaw': a.start_jitter_yaw, 'stop_rule': a.stop_rule,
                   'completion_ticks': a.completion_ticks, 'explorer': a.explorer == 'true',
                   'nav_allow_unknown': a.nav_allow_unknown == 'true', 'planning_map': a.planning_map == 'true',
                   'clear_no_return': a.clear_no_return == 'true',
                   'diagnostic_fixed_canvas': a.diagnostic_fixed_canvas,
                   'real_time_factor': a.real_time_factor or 'world file',
                   'headless': a.headless == '1', 'gazebo_gui': a.gui == '1', 'slam_profile': a.slam_profile,
                   'video_camera_hfov': a.video_camera_hfov}
    foundation_defaults = {'world_name': 'factory', 'layout': layouts.DEFAULT_LAYOUT, 'seed': 0, 'start_jitter_xy': 0.0,
                           'start_jitter_yaw': 0.0, 'stop_rule': 'plateau', 'completion_ticks': 30,
                           'explorer': True, 'nav_allow_unknown': False,
                           'planning_map': False, 'clear_no_return': False,
                           'diagnostic_fixed_canvas': '', 'real_time_factor': 'world file',
                           'headless': False, 'gazebo_gui': False, 'slam_profile': '', 'video_camera_hfov': 1.0}
    alloc_launch = {'claim_radius': a.claim_radius, 'gain_weight': a.gain_weight,
                    'gain_discount': a.gain_discount == 'true',
                    'release_stale_claims': a.release_stale_claims == 'true',
                    'stale_ticks': a.stale_ticks,
                    'abort_blacklists_frontier': a.abort_blacklists_frontier == 'true',
                    'blacklist_expiry_s': a.blacklist_expiry_s, 'boot_mode': a.boot_mode,
                    'strategy': a.strategy, 'sector_done': a.sector_done, 'sector_done_ticks': a.sector_done_ticks,
                    'formation_leader_slot': a.formation_leader_slot,
                    'nav_reverse': a.nav_reverse, 'pictures': a.pictures == 'true', 'picture_step_m': a.picture_step_m, 'picture_turn_deg': a.picture_turn_deg,
                    'picture_rule': a.picture_rule, 'view_near_m': a.view_near_m,
                    'view_round': a.view_round == 'true', 'view_time_s': a.view_time_s,
                    'sector_bias_m': a.sector_bias_m, 'sector_fade_s': a.sector_fade_s,
                    'band_step_m': a.band_step_m, 'band_min_advance_m': a.band_min_advance_m,
                    'band_advance_timeout_s': a.band_advance_timeout_s, 'band_pair_right': a.band_pair_right,
                    'band_train_gap_m': a.band_train_gap_m, 'nav_speed': a.nav_speed,
                    'div_direction': a.div_direction, 'div_pair_right': a.div_pair_right, 'div_rear_report_timeout_s': a.div_rear_report_timeout_s,
                    'div_max_redivisions': a.div_max_redivisions,
                    'div_redivide_min_change_m': a.div_redivide_min_change_m,
                    'div_lateral_report_max_m': a.div_lateral_report_max_m, 'measure_timeout_s': a.measure_timeout_s,
                    'measure_max_run_m': a.measure_max_run_m, 'measure_max_step_m': a.measure_max_step_m,
                    'measure_min_step_m': a.measure_min_step_m, 'measure_goal_margin_m': a.measure_goal_margin_m,
                    'extent_rate_hz': a.extent_rate_hz, 'div_follow_clear_m': a.div_follow_clear_m,
                    'div_depart_timeout_s': a.div_depart_timeout_s, 'div_reverse_hold_s': a.div_reverse_hold_s,
                    'div_done_unknown_frac': a.div_done_unknown_frac, 'div_stall_ticks': a.div_stall_ticks,
                    'div_make_way_m': a.div_make_way_m, 'div_max_helpers': a.div_max_helpers,
                    'div_share_min_m2': a.div_share_min_m2, 'div_rear_keep_clear_m': a.div_rear_keep_clear_m,
                    'div_done_stalled_unknown_m2': a.div_done_stalled_unknown_m2,
                    'div_goal_in_region': str(a.div_goal_in_region).lower() == 'true',
                    'div_goal_region_margin_m': a.div_goal_region_margin_m, 'div_visit_tries': a.div_visit_tries,
                    'div_goal_strict': str(a.div_goal_strict).lower() == 'true', 'div_help_mode': a.div_help_mode,
                    'div_done_after_stalls': a.div_done_after_stalls, 'div_done_rule': a.div_done_rule,
                    'div_inside_view_m': a.div_inside_view_m}
    defaults = {'claim_radius': 3.0, 'gain_weight': 0.1, 'gain_discount': False, 'release_stale_claims': False,
                'stale_ticks': 3, 'abort_blacklists_frontier': False, 'blacklist_expiry_s': 0.0,
                'boot_mode': 'fixed_2m', 'strategy': 'coop', 'sector_done': 'help', 'sector_done_ticks': 10,
                'formation_leader_slot': 0, 'nav_reverse': 'auto', 'pictures': False,
                'picture_step_m': 0.3, 'picture_turn_deg': 15.0, 'picture_rule': 'all', 'view_near_m': 0.0, 'view_round': True, 'view_time_s': 900.0,
                'sector_bias_m': 20.0, 'sector_fade_s': 120.0, 'band_step_m': 8.0,
                'band_min_advance_m': 1.0, 'band_advance_timeout_s': 60.0, 'band_pair_right': 'higher',
                'band_train_gap_m': 3.0, 'nav_speed': 0.3, 'div_direction': 'vertical', 'div_pair_right': 'higher',
                'div_rear_report_timeout_s': 90.0,
                'div_max_redivisions': 1, 'div_redivide_min_change_m': 1.0, 'div_lateral_report_max_m': 11.5,
                'measure_timeout_s': 150.0, 'measure_max_run_m': 30.0, 'measure_max_step_m': 12.0,
                'measure_min_step_m': 1.0, 'measure_goal_margin_m': 1.0, 'extent_rate_hz': 1.0,
                'div_follow_clear_m': 3.0, 'div_depart_timeout_s': 150.0, 'div_reverse_hold_s': 3.0,
                'div_done_unknown_frac': 0.20, 'div_stall_ticks': 30, 'div_make_way_m': 3.0,
                'div_max_helpers': 2, 'div_share_min_m2': 10.0, 'div_rear_keep_clear_m': 1.5,
                'div_done_stalled_unknown_m2': 0.0, 'div_goal_in_region': True, 'div_goal_region_margin_m': 0.5,
                'div_visit_tries': 2, 'div_goal_strict': True, 'div_help_mode': 'share', 'div_done_after_stalls': 2,
                'div_done_rule': 'frontiers', 'div_inside_view_m': 11.0}
    os.makedirs(a.run_dir, exist_ok=True)
    configs = ['langrobot_bringup/config/leader_nav2_params.yaml', 'langrobot_bringup/config/ultrasonic.yaml', 'ackermann_bringup/config/slam.yaml',
               'ackermann_bringup/config/controllers.yaml', 'ackermann_description/urdf/robot.xacro',
               'ackermann_description/urdf/sensors.xacro', 'langrobot_mapscale/METRICS.md',
               'langrobot_mapscale/config/slam_light.yaml', 'langrobot_mapscale/config/slam_depth.yaml']
    data = {
        'created': datetime.datetime.now().astimezone().isoformat(timespec='seconds'),
        'comparability': 'ROS 2 Humble packages were upgraded on 2026-12-16 01:45; not comparable with earlier '
                         'December results.',
        'robots': a.n, 'start_poses_world': dict(zip(layouts.names(a.n), start, strict=False)),
        # strategy sector / sector_bias: the plan the leader publishes on /team/sectors (sectors.plan of the same
        # start poses)
        'sector_plan': (sectors.plan(start, a.formation_leader_slot, layouts.names(a.n))
                        if a.strategy in ('sector', 'sector_bias') else None),
        'layout': dict(layouts.layout_record(start), name=a.layout,
                       source='langrobot_mapscale/config/start_layouts.yaml',
                       source_sha256=sha(os.path.join(PKG, 'config', 'start_layouts.yaml')),
                       jitter={'xy_m': a.start_jitter_xy, 'yaw_rad': a.start_jitter_yaw},
                       check_layout_problems=problems,
                       check_layout_overridden=bool(problems) and a.allow_layout_problems == '1'),
        'sensor': dict(sensor, name=a.sensor, source_sha256=sha(sensor_file)), 'nav_team_map': a.nav_team_map,
        'extra_launch_arguments': os.environ.get('ARGS', ''),              # ARGS of division_go.sh, e.g. pictures:=true camera_noise:=true
        'odometry': None if a.sensor == 'lidar' else {'source': a.odometry, 'wall_heading': a.wall_heading == 'true'},
        'seed': a.seed,
        'seed_note': 'drives the start-pose jitter, the only random choice of the stack (tie-breaks are '
                     'deterministic); Gazebo sensor noise is UNSEEDED (ign gazebo Fortress has no seed option), so '
                     'runs with one seed are repeated runs, told apart by trial',
        'trial': a.trial,
        'world': {'file': os.path.basename(a.world), 'name': wname, 'sha256': sha(a.world),
                  'config': wcfg, 'config_sha256': sha(os.path.join(PKG, 'config', 'worlds.yaml'))},
        'canvas': {'origin': wcfg['canvas']['origin'], 'size_cells': wcfg['canvas']['size'], 'res_m': 0.05,
                   'use': 'eval/score.py scoring canvas only; no runtime node receives it'},
        'merge_canvas': 'grows with the map (logic.grow_canvas): union of the local SLAM map extents, no per-world '
                        'bounds, the same for every world',
        'runtime_priors': {
            'known_start_poses': 'the ONE remaining prior: every robot\'s spawn pose in a common frame (map_merge-style '
                                 'known initial poses), used by the merger (placing local maps), team_awareness and the '
                                 'spawn TF (teammate poses). Removal = Phase 8 (map registration).',
            'none_of': 'no prebuilt map, no world file, no ground truth, no per-world parameter in any runtime node '
                       '(test/test_runtime_priors.py)',
            'simulation_assumptions': ['clear_no_return (if on): +inf range = nothing within the sensor range']},
        'score_box': wcfg['score_box'],
        'config_sha256': {c: sha(os.path.join(REPO, c)) for c in configs},
        'time_limit_sim_s': a.time_limit,
        'environment_change_vs_previous_campaign': {
            'applies_to': 'every configuration (n1, n2, n7) identically',
            'gazebo': 'server only (-s), no GUI; no RViz process during the run',
            'video_source': 'Gazebo overhead camera topic /overhead/image + map panel drawn from /map, /team/pose, '
                            '/team/frontiers',
            'per_robot_stack': 'slam_toolbox (own process) + ONE nav_stack process (src/nav_stack.cpp: '
                               'controller_server with Regulated Pure Pursuit, planner_server with Smac Hybrid, '
                               'lifecycle manager in one executor; not a component container); minimal goal '
                               'follower = explorer.py (ComputePathToPose, then FollowPath)',
            'dropped': ['bt_navigator', 'behavior_server', 'waypoint_follower', 'smoother_server',
                        'velocity_smoother', 'MPPI controller'],
            'lidar': {'samples': 360, 'update_rate_hz': 5, 'previous': '360 rays at 10 Hz'},
            'launch_constants': constants(os.path.join(PKG, 'launch', 'mapscale.launch.py'),
                                          ['NAV_STAGGER_S', 'BOND_TIMEOUT_S', 'LIDAR_SAMPLES', 'LIDAR_RATE_HZ']),
            'allocation_constants': constants(os.path.join(PKG, 'langrobot_mapscale', 'alloc.py'),
                                              ['CLAIM_RADIUS', 'LEASE_S', 'GAIN_RADIUS', 'MIN_GAIN_M2',
                                               'GAIN_WEIGHT']),
            'inter_robot_safety': {
                'change_kind': 'SAFETY FIX (separation guard) + SAFETY/ROUTING layer (route reservation); both on in n1, n2, n7',
                'separation_guard': 'per robot, between twist_stamper and the unchanged ultrasonic supervisor; predicts '
                                    'teammates from /team/pose (5 Hz, no ground truth)',
                'reservation': 'central node reservation.py, independent of allocator.py; explorer asks after planning, '
                               'up to 3 tries, then BLOCKED; stall watchdog 25 s / 0.15 m',
                'constants': constants(os.path.join(PKG, 'langrobot_mapscale', 'interrobot.py'),
                                       ['FOOTPRINT_R', 'MARGIN', 'D_HARD', 'D_SLOW', 'HORIZON', 'YIELD_AFTER',
                                        'R_RES', 'T_WIN', 'V_RES', 'R_PARK', 'SAMPLE'])},
            'teammate_filter': {
                'change_kind': 'BUG FIX (teammate returns survived in the scan SLAM sees when published poses were off); '
                               'same code in n1, n2, n7',
                'mechanism': 'stage 1 unchanged: 0.30 m exclusion disc around each published pose; stage 2 new: remove '
                             'robot-sized scan clusters (extent <= 0.45 m, not touched by a nearer return) that have a '
                             'point within 1.00 m of a published pose. Inputs: the scan and /team/pose only',
                'constants': constants(os.path.join(PKG, 'langrobot_mapscale', 'logic.py'),
                                       ['CLUSTER_GATE', 'CLUSTER_GAP', 'CLUSTER_MAX'])},
            'stop_rule': ('PLATEAU: explored free area up by <= 2.0 m^2 for 180 sim s after >= 5 goal attempts '
                          '(coordinator.py defaults); hard cap = time_limit_sim_s') if a.stop_rule == 'plateau' else
                         (f'COMPLETION: for {a.completion_ticks} consecutive allocator ticks no frontier offered to any '
                          'idle robot (allocator) and no robot driving; hard cap = time_limit_sim_s'),
            'experiment_foundations': {
                'change_kind': 'EXPERIMENT VARIABLES (world, start layout, seed/jitter, stop rule); defaults = the '
                               '1/2/7 campaign',
                'launch_arguments': foundations,
                'differs_from_campaign': {k: v for k, v in foundations.items() if v != foundation_defaults[k]}},
            'overlap_reduction': {
                'change_kind': 'EXPERIMENT VARIABLE (frontier allocation only); all defaults = the 1/2/7 campaign',
                'launch_arguments': alloc_launch,
                'differs_from_campaign': {k: v for k, v in alloc_launch.items() if v != defaults[k]},
                'mechanism': 'claim_radius: exclusion radius of claims and within-round assignment; gain_weight: '
                             'weight of information gain in the cost; gain_discount: gain counts only open-unknown '
                             'cells farther than view_distance from every other active claim goal (no line of '
                             'sight); release_stale_claims: a claim whose (discounted) gain stays below MIN_GAIN_M2 '
                             'for stale_ticks allocator ticks is cancelled without black-listing',
                'constants': constants(os.path.join(PKG, 'langrobot_mapscale', 'alloc.py'), ['STALE_TICKS'])}},
        'installed_code': code,
        'git': {'mapscale': git(REPO), 'underlay': os.environ.get('LANGROBOT_UNDERLAY') or None},
        # the middleware this run's processes inherit; None: not set, ROS 2 Humble uses its default (rmw_fastrtps_cpp)
        'rmw_implementation': os.environ.get('RMW_IMPLEMENTATION') or None,
        'dds_profile': os.path.basename(os.environ.get('FASTRTPS_DEFAULT_PROFILES_FILE') or '') or None,       # None: Fast DDS as it comes
        'ros_package_versions_apt': {p: run('dpkg-query', '-W', '-f=${Version}', f'ros-humble-{p}') or None
                                     for p in ROS_PACKAGES},
        'gazebo': run('ign', 'gazebo', '--versions'),
        'host': {'kernel': platform.release(), 'cpus': os.cpu_count()},
        'machine_load_at_start': machine_load(),
        'attempts': [],
    }
    with open(os.path.join(a.run_dir, 'manifest.json'), 'w') as fh:
        json.dump(data, fh, indent=1)


if __name__ == '__main__':
    main()
