#!/usr/bin/env python3
"""With / without inter-robot safety, side by side, straight from metrics.json (nothing typed by hand).

    compare.py <baseline_root> <new_root>     baseline_root holds n1 n2 n7 (re-scored with the current score.py)
"""
import json
import os
import sys

CONF = [('n1', '1 robot'), ('n2', '2 robots'), ('n7', '7 robots')]


def load(root, n):
    p = os.path.join(root, n, 'metrics.json')
    return json.load(open(p)) if os.path.exists(p) else {}


def g(d, *keys, default='n/a'):
    for k in keys:
        if not isinstance(d, dict) or k not in d:
            return default
        d = d[k]
    if isinstance(d, dict) and 'not_computed' in d:
        return 'not reached'
    return default if d is None else d


def main():
    base, new = sys.argv[1], sys.argv[2]
    rows = [
        ('Stop condition', lambda m: g(m, 'stop_condition')),
        ('Sim time to stop (s)', lambda m: g(m, 'time_start_to_stop_sim_s')),
        ('Coverage % (final)', lambda m: g(m, 'coverage_pct')),
        ('Time to 25 % (sim s)', lambda m: g(m, 'time_to_coverage_sim_s', 'since_team_start', '25_pct')),
        ('Time to 50 % (sim s)', lambda m: g(m, 'time_to_coverage_sim_s', 'since_team_start', '50_pct')),
        ('Time to 75 % (sim s)', lambda m: g(m, 'time_to_coverage_sim_s', 'since_team_start', '75_pct')),
        ('Total path length (m)', lambda m: g(m, 'path_length_m', 'team')),
        ('Goal attempts', lambda m: g(m, 'goal_attempts')),
        ('Min robot-robot centre distance (m)', lambda m: g(m, 'safety', 'min_robot_centre_distance_m')),
        ('Min robot-robot outline gap (m), only reported below 0.8 m', lambda m: g(m, 'safety', 'min_robot_gap_m')),
        ('Robot-robot contacts (gap <= 5 mm)', lambda m: g(m, 'safety', 'robot_contacts')),
        ('Deepest penetration (mm)', lambda m: g(m, 'safety', 'deepest_robot_penetration_mm')),
        ('Contacts with obstacles / all contacts', lambda m: '{} / {}'.format(
            (g(m, 'safety', 'collisions', default=0) or 0) - (g(m, 'safety', 'robot_contacts', default=0) or 0),
            g(m, 'safety', 'collisions'))),
        ('Duplicated exploration, team (by another robot)', lambda m: g(m, 'division', 'duplicated_exploration_team_by_another_robot')),
        ('Overlap ratio', lambda m: g(m, 'division', 'overlap_ratio')),
        ('CPU mean / peak (% of 8 cores)', lambda m: '{} / {}'.format(g(m, 'resources', 'cpu_total_pct_of_8_cores_mean'), g(m, 'resources', 'cpu_total_pct_peak'))),
        ('RAM mean / peak (GB)', lambda m: '{} / {}'.format(g(m, 'resources', 'ram_used_gb_mean'), g(m, 'resources', 'ram_used_gb_peak'))),
        ('Wall / sim ratio', lambda m: g(m, 'wall_to_sim_time_ratio')),
    ]
    for key, title in CONF:
        b, w = load(base, key), load(new, key)
        print(f'\n### {title}\n\n| Metric | Without (baseline) | With guard + reservation |\n|---|---|---|')
        for label, f in rows:
            print(f'| {label} | {f(b)} | {f(w)} |')
        # new-layer counters
        r = os.path.join(new, key, 'reservation.json')
        if os.path.exists(r):
            q = json.load(open(r))
            print(f'| Reservation requests / granted / denied (route, parked) | n/a | {q["requests"]} / {q["granted"]} / '
                  f'{q["denied_route"]}, {q["denied_parked"]} |')
        gs = [json.load(open(os.path.join(new, key, f))) for f in sorted(os.listdir(os.path.join(new, key)))
              if f.startswith('guard_robot') and f.endswith('.json')]
        if gs:
            tot = {k: sum(x['counts'][k] for x in gs) for k in gs[0]['counts']}
            eps = sum(len(x['episodes']) for x in gs)
            print(f'| Guard: commands changed / of commands; slow, stop, stop_inside, yield_back | n/a | '
                  f'{tot["changed"]} / {tot["commands"]}; {tot["slow"]}, {tot["stop"]}, {tot["stop_inside"]}, {tot["yield_back"]} ({eps} episodes) |')


if __name__ == '__main__':
    main()
