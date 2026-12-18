#!/usr/bin/env python3
"""Experiment record: everything needed to say which software and world produced a run.

    manifest.py <run_dir> --world W.sdf --seed N [--config F ...] [--set key=value ...]
"""
import argparse
import datetime
import hashlib
import json
import os
import platform
import subprocess

REPO = os.path.expanduser('~/ackermann_ws/src/ackermann_robot')
PACKAGES = ['ros-humble-rclcpp', 'ros-humble-fastrtps', 'ros-humble-rmw-fastrtps-cpp', 'ros-humble-slam-toolbox',
            'ros-humble-nav2-bringup', 'ros-humble-gz-ros2-control', 'ros-humble-controller-manager']


def sha256(path):
    with open(path, 'rb') as fh:
        return hashlib.sha256(fh.read()).hexdigest()


def _run(cmd):
    return subprocess.run(cmd, capture_output=True, check=False).stdout


def git_state(repo=REPO):
    """Commit plus a hash of every uncommitted change, so a dirty tree is still identified."""
    h = hashlib.sha256(_run(['git', '-C', repo, 'diff', 'HEAD', '--binary']))
    for name in sorted(_run(['git', '-C', repo, 'ls-files', '--others', '--exclude-standard', '-z']).split(b'\0')):
        if name:
            h.update(name + bytes.fromhex(sha256(os.path.join(repo, name.decode()))))
    return {'commit': _run(['git', '-C', repo, 'rev-parse', 'HEAD']).decode().strip(),
            'dirty': bool(_run(['git', '-C', repo, 'status', '--porcelain'])),
            'uncommitted_sha256': h.hexdigest()}


def package_versions():
    out = {}
    for p in PACKAGES:
        v = _run(['dpkg-query', '-W', '-f=${Version}', p]).decode()
        out[p] = v or None
    return out


def build(world, seed, configs=(), extra=None):
    return {'created': datetime.datetime.now().astimezone().isoformat(timespec='seconds'),
            'seed': seed,
            'world': {'file': os.path.basename(world), 'sha256': sha256(world)},
            'configs': {os.path.basename(c): sha256(c) for c in configs},
            'git': git_state(),
            'packages': package_versions(),
            'host': {'machine': platform.machine(), 'kernel': platform.release(), 'cpus': os.cpu_count()},
            **(extra or {})}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('run_dir')
    ap.add_argument('--world', required=True)
    ap.add_argument('--seed', type=int, required=True)
    ap.add_argument('--config', action='append', default=[])
    ap.add_argument('--set', action='append', default=[], metavar='KEY=VALUE')
    a = ap.parse_args()
    os.makedirs(a.run_dir, exist_ok=True)
    with open(os.path.join(a.run_dir, 'run.json'), 'w') as fh:
        json.dump(build(a.world, a.seed, a.config, dict(s.split('=', 1) for s in a.set)), fh, indent=1)


if __name__ == '__main__':
    main()
