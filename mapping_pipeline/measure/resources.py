#!/usr/bin/env python3
"""Computer load during a run: whole-machine CPU and RAM, and loopback traffic, one row per second.

    resources.py <run_dir>     -> <run_dir>/resources.jsonl   (stop with SIGINT / SIGTERM)

Run inside the simulation's private network namespace: 'lo' then carries only this run's DDS and
Gazebo traffic. That is ALL traffic of the run, not only the data exchanged between robots.
CPU and RAM are whole-machine figures, so keep the machine otherwise idle.
"""
import json
import os
import signal
import sys
import time


def cpu_times():
    with open('/proc/stat') as fh:
        v = [int(x) for x in fh.readline().split()[1:9]]
    return sum(v), v[3] + v[4]          # total, idle + iowait


def ram_used_mb():
    info = {}
    with open('/proc/meminfo') as fh:
        for line in fh:
            key, value = line.split(':')
            info[key] = int(value.split()[0])
    return (info['MemTotal'] - info['MemAvailable']) // 1024


def lo_bytes():
    with open('/proc/net/dev') as fh:
        for line in fh:
            name, _, rest = line.partition(':')
            if name.strip() == 'lo':
                return int(rest.split()[0])
    return 0


def summarise(rows):
    if not rows:
        return {}
    return {'cpu_mean_pct': round(sum(r['cpu'] for r in rows) / len(rows), 1),
            'cpu_max_pct': max(r['cpu'] for r in rows),
            'ram_max_mb': max(r['ram_mb'] for r in rows),
            'lo_total_mb': round((rows[-1]['lo'] - rows[0]['lo']) / 1e6, 1)}


def main():
    stop = []
    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, lambda *_: stop.append(1))
    os.makedirs(sys.argv[1], exist_ok=True)
    total, idle = cpu_times()
    with open(os.path.join(sys.argv[1], 'resources.jsonl'), 'w', buffering=1) as fh:
        while not stop:
            time.sleep(1.0)
            t2, i2 = cpu_times()
            busy = 100.0 * (1.0 - (i2 - idle) / max(t2 - total, 1))
            total, idle = t2, i2
            fh.write(json.dumps({'wall': round(time.time(), 1), 'cpu': round(busy, 1),
                                 'ram_mb': ram_used_mb(), 'lo': lo_bytes()}) + '\n')


if __name__ == '__main__':
    main()
