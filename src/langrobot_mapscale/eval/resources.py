#!/usr/bin/env python3
"""CPU and RAM sampler for one run (reads /proc through psutil; nothing to do with the mapping stack).

    resources.py <out.csv>      one row per 5 wall seconds until interrupted
Columns: wall_s, cpu_total_pct (of all cores = 100), load1, ram_used_gb, ram_total_gb, then CPU % (of one
core) and RSS [GB] summed per group (see GROUPS)."""
import csv
import os
import signal
import sys
import time

import psutil

# first matching group wins; the last group collects every other process of the simulation
GROUPS = [('gazebo', ('ruby', 'gz sim', 'ign gazebo')), ('nav_stack', ('nav_stack',)), ('slam', ('slam_toolbox',)),
          ('team_nodes', ('explorer.py', 'allocator.py', 'coordinator.py', 'merger.py', 'team_awareness.py')),
          ('interrobot', ('separation_guard.py', 'reservation.py')),
          ('safety', ('ultrasonic', 'twist_stamper')),
          ('measurement', ('record.py', 'capture.py', 'resources.py')),
          ('other_ros', ('/opt/ros/', 'ackermann_ws', 'langrobot', 'ros2'))]


def group_of(p):
    try:
        cmd = ' '.join(p.cmdline())
    except (psutil.NoSuchProcess, psutil.AccessDenied):
        return None
    if not cmd:
        return None
    for g, keys in GROUPS:
        if any(k in cmd for k in keys):
            return g
    return None


def main():
    run = [True]
    signal.signal(signal.SIGINT, lambda *_: run.__setitem__(0, False))
    signal.signal(signal.SIGTERM, lambda *_: run.__setitem__(0, False))
    names = [g for g, _ in GROUPS]
    fh = open(sys.argv[1], 'w', newline='', buffering=1)
    out = csv.writer(fh)
    out.writerow(['wall_s', 'cpu_total_pct', 'load1', 'ram_used_gb', 'ram_total_gb'] +
                 [f'{g}_cpu' for g in names] + [f'{g}_rss_gb' for g in names])
    t0, procs = time.time(), {}
    psutil.cpu_percent(None)
    while run[0]:
        time.sleep(5.0)
        cpu, rss = dict.fromkeys(names, 0.0), dict.fromkeys(names, 0.0)
        for p in psutil.process_iter():
            g = group_of(p)
            if g is None:
                continue
            q = procs.setdefault(p.pid, p)
            try:
                cpu[g] += q.cpu_percent(None)
                rss[g] += q.memory_info().rss / 2 ** 30
            except (psutil.NoSuchProcess, psutil.AccessDenied):
                pass
        vm = psutil.virtual_memory()
        out.writerow([round(time.time() - t0, 1), psutil.cpu_percent(None), round(os.getloadavg()[0], 2),
                      round((vm.total - vm.available) / 2 ** 30, 2), round(vm.total / 2 ** 30, 2)] +
                     [round(cpu[g], 1) for g in names] + [round(rss[g], 2) for g in names])


if __name__ == '__main__':
    main()
