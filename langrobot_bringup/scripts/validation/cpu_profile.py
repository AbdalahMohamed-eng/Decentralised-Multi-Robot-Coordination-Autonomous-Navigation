#!/usr/bin/env python3
"""Per-process CPU and memory of a running LangRobot simulation, from /proc (no extra tools).

    cpu_profile.py <seconds> <out.json>
CPU % = share of ONE core over the window. Processes are named by their ROS node (__node:=) or
executable, so the many python3 processes can be told apart."""
import json
import os
import re
import sys
import time

TICK = os.sysconf('SC_CLK_TCK')
KEYS = ('ign gazebo', 'ros2', 'rviz2', 'langrobot', 'nav2', 'slam_toolbox', 'controller', 'planner', 'bt_navigator',
        'behavior', 'smoother', 'velocity', 'waypoint', 'lifecycle', 'parameter_bridge', 'robot_state_publisher',
        'ultrasonic', 'follower', 'leader', 'fleet', 'formation', 'swarm', 'teammate', 'metrics', 'sim_positioning')


def procs():
    out = {}
    for pid in os.listdir('/proc'):
        if not pid.isdigit():
            continue
        try:
            cmd = open(f'/proc/{pid}/cmdline', 'rb').read().replace(b'\0', b' ').decode(errors='ignore')
            st = open(f'/proc/{pid}/stat').read().rsplit(')', 1)[1].split()
            rss = int(open(f'/proc/{pid}/statm').read().split()[1]) * os.sysconf('SC_PAGE_SIZE')
        except OSError:
            continue
        if not any(k in cmd for k in KEYS) or 'cpu_profile' in cmd or 'shell-snapshots' in cmd:
            continue
        node = re.search(r'__node:=(\S+)', cmd)
        ns = re.search(r'__ns:=(\S+)', cmd)
        name = node[1] if node else os.path.basename(cmd.split()[1] if cmd.startswith(('/usr/bin/python3', 'python3'))
                                                     and len(cmd.split()) > 1 else cmd.split()[0])
        if 'ign gazebo' in cmd:
            name = 'gazebo ' + ('server' if 'server' in cmd else 'gui' if 'gui' in cmd else 'launcher')
        out[int(pid)] = (f'{ns[1].strip("/")}/{name}' if ns else name, int(st[11]) + int(st[12]), rss)
    return out


def main(dur, path):
    a, t0 = procs(), time.time()
    time.sleep(dur)
    b, dt = procs(), time.time() - t0
    rows = {}
    for pid, (name, ticks, rss) in b.items():
        if pid in a:
            cpu = 100.0 * (ticks - a[pid][1]) / TICK / dt
            r = rows.setdefault(name, [0.0, 0, 0])
            r[0] += cpu
            r[1] += rss
            r[2] += 1
    total = sum(r[0] for r in rows.values())
    res = {'window_s': round(dt, 1), 'total_cpu_percent_of_one_core': round(total, 1), 'cores': os.cpu_count(),
           'processes': {k: {'cpu_pct': round(v[0], 1), 'rss_mb': round(v[1] / 2**20, 1), 'count': v[2]}
                         for k, v in sorted(rows.items(), key=lambda x: -x[1][0])}}
    json.dump(res, open(path, 'w'), indent=1)
    print(f'total {total:.0f}% of one core over {dt:.0f} s ({os.cpu_count()} cores)')
    for k, v in list(res['processes'].items())[:25]:
        print(f"  {v['cpu_pct']:6.1f}%  {v['rss_mb']:7.1f} MB  x{v['count']:<2} {k}")


if __name__ == '__main__':
    main(float(sys.argv[1]), sys.argv[2])
