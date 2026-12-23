#!/usr/bin/env python3
"""Markdown tables for REPORT.md straight from the run directories (no numbers typed by hand).

    tables.py <log_root>      -> prints markdown to stdout (n1, n2, n7)
"""
import json
import os
import sys

RUNS = [('n1', '1 robot'), ('n2', '2 robots'), ('n7', '7 robots')]


def load(root, name):
    out = {}
    for f in ('metrics.json', 'run.json', 'manifest.json'):
        p = os.path.join(root, name, f)
        out[f.split('.')[0]] = json.load(open(p)) if os.path.exists(p) else None
    return out


def get(d, *keys, default='n/a'):
    for k in keys:
        if not isinstance(d, dict) or k not in d:
            return default
        d = d[k]
    if isinstance(d, dict) and 'not_computed' in d:
        return d['not_computed']
    return d


def row(label, cells):
    return '| ' + label + ' | ' + ' | '.join(str(c) for c in cells) + ' |'


def main():
    root = sys.argv[1]
    data = {n: load(root, n) for n, _ in RUNS}
    head = '| Metric | ' + ' | '.join(t for _, t in RUNS) + ' |\n|---|' + '---|' * len(RUNS)
    m = {n: (data[n]['metrics'] or {}) for n, _ in RUNS}
    r = {n: (data[n]['run'] or {}) for n, _ in RUNS}

    def col(fn):
        return [fn(n) for n, _ in RUNS]

    print('### Result table\n')
    print(head)
    rows = [
        ('Stop condition', col(lambda n: get(m[n], 'stop_condition'))),
        ('Time start to stop (sim s)', col(lambda n: get(m[n], 'time_start_to_stop_sim_s'))),
        ('Wall / sim ratio', col(lambda n: get(m[n], 'wall_to_sim_time_ratio'))),
        ('Goal attempts', col(lambda n: get(m[n], 'goal_attempts'))),
        ('Coverage % (true reachable free)', col(lambda n: get(m[n], 'coverage_pct'))),
        ('Unknown space %', col(lambda n: get(m[n], 'unknown_pct'))),
        ('Free-space IoU', col(lambda n: get(m[n], 'free_iou'))),
        ('Occupied-space IoU', col(lambda n: get(m[n], 'occupied_iou'))),
        ('Path length per robot (m)', col(lambda n: ', '.join(f'{k[5:]}: {v}' for k, v in
                                                                get(m[n], 'path_length_m', 'per_robot', default={}).items()))),
        ('Path length, team (m)', col(lambda n: get(m[n], 'path_length_m', 'team'))),
        ('Collisions', col(lambda n: get(m[n], 'safety', 'collisions'))),
        ('Near-collisions (gap < 0.10 m)', col(lambda n: get(m[n], 'safety', 'near_collisions'))),
        ('Closest gap to anything (m)', col(lambda n: get(m[n], 'safety', 'min_gap_m'))),
        ('Map merge converged', col(lambda n: get(m[n], 'map_merge_converged'))),
        ('Cells seen by 2+ robots that disagree', col(lambda n: get(m[n], 'multi_observed_disagreement', 'fraction'))),
        ('Inter-robot messages (pose deliveries)', col(lambda n: get(m[n], 'inter_robot_messages', 'total'))),
        ('Robot to central (uploads / status / results)', col(lambda n: '{} / {} / {}'.format(
            *[get(m[n], 'robot_to_central_messages', k) for k in ('map_uploads', 'status', 'goal_results')]))),
        ('Central to robot (assignments)', col(lambda n: get(m[n], 'central_to_robot_messages', 'assignments'))),
    ]
    for label, cells in rows:
        print(row(label, cells))

    print('\n### Division of work\n')
    print(head)
    drows = [
        ('Time to 25 % coverage (sim s)', col(lambda n: get(m[n], 'time_to_coverage_sim_s', 'since_team_start', '25_pct'))),
        ('Time to 50 % coverage (sim s)', col(lambda n: get(m[n], 'time_to_coverage_sim_s', 'since_team_start', '50_pct'))),
        ('Time to 75 % coverage (sim s)', col(lambda n: get(m[n], 'time_to_coverage_sim_s', 'since_team_start', '75_pct'))),
        ('Overlap ratio (free cells seen by 2+ robots)', col(lambda n: get(m[n], 'division', 'overlap_ratio'))),
        ('Duplicated exploration, team, by another robot', col(lambda n: get(m[n], 'division', 'duplicated_exploration_team_by_another_robot'))),
        ('Duplicated exploration per robot (by another robot / by any robot incl. self)', col(lambda n: '<br>'.join(
            f'{k[5:]}: {v["in_cells_observed_earlier_by_another_robot"]} / {v["in_cells_observed_earlier_by_any_robot_incl_self"]}'
            for k, v in get(m[n], 'division', 'duplicated_exploration_per_robot', default={}).items()))),
        ('Unique coverage share per robot', col(lambda n: ', '.join(
            f'{k[5:]}: {v}' for k, v in get(m[n], 'division', 'unique_coverage_share', default={}).items()))),
        ('First-observer share per robot', col(lambda n: ', '.join(
            f'{k[5:]}: {v}' for k, v in get(m[n], 'division', 'first_observer_share', default={}).items()))),
    ]
    for label, cells in drows:
        print(row(label, cells))

    print('\n### CPU and RAM (psutil, every 5 wall s, whole simulation)\n')
    print(head)
    res = {n: get(m[n], 'resources', default={}) for n, _ in RUNS}
    crow = [
        ('CPU total, mean / peak (% of 8 cores)', col(lambda n: f"{get(res[n], 'cpu_total_pct_of_8_cores_mean')} / {get(res[n], 'cpu_total_pct_peak')}")),
        ('Load average (1 min), peak', col(lambda n: get(res[n], 'load1_peak'))),
        ('RAM used, mean / peak (GB of 15.4)', col(lambda n: f"{get(res[n], 'ram_used_gb_mean')} / {get(res[n], 'ram_used_gb_peak')}")),
    ]
    for g in ('gazebo', 'nav_stack', 'slam', 'team_nodes', 'safety', 'measurement', 'other_ros'):
        crow.append((f'{g}: CPU mean (% of one core) / RSS peak (GB)', col(lambda n, g=g: '{} / {}'.format(
            get(res[n], 'by_group_cpu_pct_of_one_core_mean', g), get(res[n], 'by_group_rss_gb_peak', g)))))
    for label, cells in crow:
        print(row(label, cells))

    print('\n### Allocator and executor counters\n')
    print(head)
    arow = []
    for n, _ in RUNS:
        p = os.path.join(root, n, 'allocator.json')
        a = json.load(open(p)) if os.path.exists(p) else {}
        goals = {}
        for f in os.listdir(os.path.join(root, n)) if os.path.isdir(os.path.join(root, n)) else []:
            if f.startswith('exploration_robot'):
                g = json.load(open(os.path.join(root, n, f)))
                goals[f[12:-5]] = (len(g['goals']), len(g.get('nudges', [])))
        arow.append((a, goals))
    for label, fn in [
        ('Assignments granted', lambda a, g: a.get('granted', 'n/a')),
        ('Released by result', lambda a, g: a.get('released', 'n/a')),
        ('Planner refusals (REJECTED)', lambda a, g: a.get('refusals', 'n/a')),
        ('Grants refused by the registry (a robot was about to get a claimed place)', lambda a, g: a.get('grants_refused_by_registry', a.get('ownership_violations', 'n/a'))),
        ('Frontier extractions', lambda a, g: a.get('extractions', 'n/a')),
        ('Idle cycles with no assignment, per robot', lambda a, g: a.get('no_work_cycles', 'n/a')),
        ('Goals / nudges per robot', lambda a, g: ', '.join(f'{k[5:]}: {v[0]}/{v[1]}' for k, v in sorted(g.items()))),
    ]:
        print(row(label, [fn(a, g) for a, g in arow]))


if __name__ == '__main__':
    main()
