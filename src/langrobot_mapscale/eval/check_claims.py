#!/usr/bin/env python3
"""Check of the claim rules from one run's logs (evaluator; reads only allocation.jsonl, estimate.csv, allocator.json).

    check_claims.py <run_dir>    -> claims_check.json in run_dir, summary on stdout

1. Claim separation: at every grant, the distance from the new claim's frontier centroid and goal to every other
   active claim's centroid and goal. The registry rule is: no pair closer than claim_radius (from allocator.json);
   robots of different regions (grants with 'region', strategy sector_division): no closer than TRANSIT_RADIUS_M.
2. Stale releases: for each, the held time, the gain at release and, if estimate.csv exists, how far each robot was
   from the released frontier at that moment (which robot was mapping the area).
"""
import csv
import json
import math
import os
import sys


TRANSIT_RADIUS_M = 1.2      # = langrobot_mapscale.alloc.TRANSIT_RADIUS (test_reliability.py checks it)


def main():
    run = sys.argv[1]
    params = json.load(open(os.path.join(run, 'allocator.json'))).get('params', {})
    radius = params.get('claim_radius', 3.0)
    live, pairs, stale = {}, [], []
    for line in open(os.path.join(run, 'allocation.jsonl')):
        e = json.loads(line)
        if e['event'] == 'grant':
            new = (tuple(e['centroid']), tuple(e['goal'][:2]))
            for robot, (cen, goal, region) in live.items():
                if robot == e['robot']:
                    continue
                d = min(math.dist(a, b) for a in new for b in (cen, goal))
                apart = None not in (region, e.get('region')) and region != e['region']
                pairs.append({'t': e['t'], 'new': f"{e['robot']}#{e['id']}", 'other': robot, 'min_dist_m': round(d, 2),
                              'rule_m': min(radius, TRANSIT_RADIUS_M) if apart else radius})
            live[e['robot']] = (*new, e.get('region'))
        elif e['event'] in ('release', 'called_off', 'expire', 'stale_release'):
            live.pop(e['robot'], None)
            if e['event'] == 'stale_release':
                stale.append(e)
    poses = {}
    est = os.path.join(run, 'estimate.csv')
    if os.path.exists(est):
        for r in csv.DictReader(open(est)):
            poses.setdefault(r['robot'], []).append((float(r['t']), float(r['x']), float(r['y'])))
    for s in stale:
        s['robot_distance_to_frontier_m'] = {}
        for robot, track in poses.items():
            near = min(track, key=lambda p: abs(p[0] - s['t']))
            if abs(near[0] - s['t']) < 1.0:
                s['robot_distance_to_frontier_m'][robot] = round(math.dist(near[1:], s['centroid']), 2)
    viol = [p for p in pairs if p['min_dist_m'] < p['rule_m']]
    out = {'claim_radius': radius, 'grants_checked_against_live_claims': len(pairs),
           'min_distance_between_live_claims_m': min((p['min_dist_m'] for p in pairs), default=None),
           'violations': viol, 'stale_releases': stale}
    json.dump(out, open(os.path.join(run, 'claims_check.json'), 'w'), indent=1)
    print(json.dumps({k: v for k, v in out.items() if k != 'stale_releases'}, indent=1))
    for s in stale:
        print(f"stale release t={s['t']} {s['robot']}#{s['id']} gain {s['gain_m2']} m2 held {s['held_s']} s, "
              f"robot distances to the frontier {s.get('robot_distance_to_frontier_m')}")


if __name__ == '__main__':
    main()
