#!/usr/bin/env python3
"""Run manifest.    manifest.py <run_dir> --world W.sdf --start X Y YAW --seed N --time-limit S"""
import argparse
import datetime
import hashlib
import json
import os
import platform
import re
import subprocess

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
WS = os.path.expanduser('~/ackermann_ws')
ROS_PACKAGES = ['rclcpp', 'fastrtps', 'rmw-fastrtps-cpp', 'slam-toolbox', 'gz-ros2-control', 'controller-manager',
                'ackermann-steering-controller', 'ros-gz-sim', 'ros-gz-bridge', 'tf2-ros', 'rosbag2']


def run(*cmd):
    return subprocess.run(cmd, capture_output=True, text=True, check=False).stdout.strip()


def sha(path):
    with open(path, 'rb') as fh:
        return hashlib.sha256(fh.read()).hexdigest()


def git(repo):
    return {'path': repo, 'branch': run('git', '-C', repo, 'rev-parse', '--abbrev-ref', 'HEAD'),
            'commit': run('git', '-C', repo, 'rev-parse', 'HEAD'),
            'uncommitted': run('git', '-C', repo, 'status', '--porcelain').splitlines()}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('run_dir')
    ap.add_argument('--world', required=True)
    ap.add_argument('--start', type=float, nargs=3, required=True)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--time-limit', type=float, required=True)
    a = ap.parse_args()
    os.makedirs(a.run_dir, exist_ok=True)
    configs = ['langrobot_bringup/config/robots.yaml', 'langrobot_bringup/config/leader_nav2_params.yaml',
               'langrobot_bringup/config/leader_nav2_bt.xml', 'langrobot_bringup/config/ultrasonic.yaml',
               'ackermann_bringup/config/slam.yaml', 'ackermann_bringup/config/controllers.yaml',
               'ackermann_description/urdf/robot.xacro', 'ackermann_description/urdf/base.xacro',
               'ackermann_description/urdf/sensors.xacro', 'ackermann_description/urdf/ultrasonic.xacro']
    sensors = open(os.path.join(REPO, 'ackermann_description/urdf/sensors.xacro')).read()
    lidar = sensors[sensors.index('type="gpu_lidar"'):]
    value = lambda tag: re.search(rf'<{tag}>([^<]+)</{tag}>', lidar).group(1)  # noqa: E731
    versions = {p: run('dpkg-query', '-W', '-f=${Version}', f'ros-humble-{p}') or None for p in ROS_PACKAGES}
    prefixes = {p: run('ros2', 'pkg', 'prefix', p) for p in
                ('nav2_controller', 'nav2_planner', 'nav2_mppi_controller', 'nav2_smac_planner', 'slam_toolbox')}
    data = {
        'created': datetime.datetime.now().astimezone().isoformat(timespec='seconds'),
        'comparability': 'ROS 2 Humble packages were upgraded on 2026-12-16 01:45 (apt upgrade). '
                         'NOT comparable with December results from before that upgrade.',
        'factory': {'file': os.path.basename(a.world), 'sha256': sha(a.world),
                    'last_commit': run('git', '-C', REPO, 'log', '-1', '--format=%h %ad', '--date=short', '--',
                                       'langrobot_bringup/worlds/factory.sdf')},
        'robot_config': {'robot': 'leader (robots.yaml), namespaced, one instance',
                         'files_sha256': {c: sha(os.path.join(REPO, c)) for c in configs}},
        'start_pose_world': a.start,
        'sensor_config': {'lidar': {t: value(t) for t in ('samples', 'min_angle', 'max_angle', 'min', 'max',
                                                          'stddev')}, 'lidar_rate_hz': 10,
                          'ultrasonic': '3 front + 5 rear, config/ultrasonic.yaml'},
        'seed': {'value': a.seed, 'note': 'label only: start pose is fixed; Gazebo sensor noise and MPPI '
                                          'sampling take no seed, so runs are not bit-repeatable'},
        'time_limit_sim_s': a.time_limit,
        'git': {'stage1': git(REPO), 'underlay_source': git(os.path.join(WS, 'src/ackermann_robot')),
                'navigation2': git(os.path.join(WS, 'src/navigation2'))},
        'ros_package_versions_apt': versions,
        'package_prefixes': prefixes,
        'host': {'kernel': platform.release(), 'cpus': os.cpu_count()},
    }
    data['git']['navigation2']['uncommitted'] = data['git']['navigation2']['uncommitted'][:20]
    with open(os.path.join(a.run_dir, 'manifest.json'), 'w') as fh:
        json.dump(data, fh, indent=1)


if __name__ == '__main__':
    main()
