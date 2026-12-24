#!/usr/bin/env python3
"""Failure injection in a Gazebo run: at a mission time, kill every process of one robot (its computer dies; its body stays
where it is). EVAL ONLY.   inject_failure.py <run_dir> <robotK> <seconds after the team start>
Started by eval/rviz_check.sh when FAIL="robot4 60" is set. Writes <run_dir>/injected_failure.json."""
import json
import os
import re
import signal
import sys
import time


def robot_processes(robot, proc='/proc'):
    """Pids of the ROS nodes of this robot: started with -r __ns:=/<robot>. Its fixed frames come from a process of the whole team
    and stay, as a static transform does anyway."""
    mark = re.compile(rf'__ns:=/{re.escape(robot)}(\s|$)')
    out = []
    for pid in filter(str.isdigit, os.listdir(proc)):
        try:
            with open(os.path.join(proc, pid, 'cmdline'), 'rb') as fh:
                cmd = fh.read().replace(b'\0', b' ').decode(errors='replace')
        except OSError:
            continue
        if mark.search(cmd) and '/lib/' in cmd and int(pid) != os.getpid():
            out.append((int(pid), cmd.strip()[:160]))
    return out


def main():
    run, robot, at = sys.argv[1], sys.argv[2], float(sys.argv[3])
    if not re.fullmatch(r'robot\d+', robot):
        raise SystemExit(f'not a robot name: {robot}')
    while True:
        time.sleep(1.0)
        try:
            with open(os.path.join(run, 'run.json')) as fh:
                r = json.load(fh)
        except (OSError, ValueError):
            continue
        if r.get('result'):
            return                                        # the mission ended before the failure time
        if r.get('t_start') is not None and r['t_end'] - r['t_start'] >= at:
            break
    hit = [p for p in robot_processes(robot) if 'division_leader' not in p[1]]     # that one is a node of the station
    for pid, _ in hit:
        try:
            os.kill(pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
    with open(os.path.join(run, 'injected_failure.json'), 'w') as fh:
        json.dump({'robot': robot, 'asked_at_s': at, 'mission_time_s': round(r['t_end'] - r['t_start'], 1),
                   'killed': [c for _, c in hit]}, fh, indent=1)


if __name__ == '__main__':
    main()
