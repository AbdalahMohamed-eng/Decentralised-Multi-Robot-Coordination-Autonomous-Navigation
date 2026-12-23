#!/usr/bin/env python3
"""The collective map of a sector_division run and the "part done" verdict (owner 2026-12-21 evening).

  python3 eval/final_map.py RUN_DIR

Reads what the run already wrote: maps.npz (merged LiDAR map), maps/map.pgm + map.yaml (the merged map from
map_saver), division.json, allocation.jsonl, allocator.json, metrics.json, tf_lag.txt, meta.txt, estimate.csv.
Writes into RUN_DIR:
  collective_map.pgm / collective_map.yaml  the merged map of all robots' LiDAR (copy of maps/map.*): the product
  collective_map.png                        that map with the final regions, each region's result and the paths
  part_done.json                            every check with its value, and the verdict
Prints the checklist and "PART DONE" when every check passes, else "NOT DONE" with the failed checks.
Thresholds are PROVISIONAL and named below. No ROS needed.
"""
import csv
import json
import math
import os
import re
import shutil
import sys

import numpy as np

MIN_COVERAGE_PCT = 98.0       # PROVISIONAL: metrics.json coverage_pct of the merged map (score.py)
MAX_FRONTIER_LEFT_M = 1.0     # PROVISIONAL [m]: a region closed 'no_reachable_inside' with less frontier left counts
#                               as fully scanned (one short frontier the size of a crate-outline gap)
ALLOWED_SWITCH = ('helper', 'leader_helps', 'takes_over')      # switch flags the owner allowed; the leader's own job switch too
COLOURS = [(75, 25, 230), (75, 180, 60), (200, 130, 0), (48, 130, 245), (180, 30, 145), (240, 240, 70),
           (230, 50, 240)]                       # BGR, robot1..7


def given_up_text(done: list) -> str:
    """Specks that were looked at twice from close by and did not go away; they do not keep a region open, but they are named."""
    left = {r['name']: f"{r['given_up_m']} m" + (f" at {r['given_up_at']}" if r.get('given_up_at') else '')
            for r in done if r.get('given_up_m')}
    return f' (given up after two looks: {left})' if left else ''


def near_text(safety: dict) -> str:
    """Near-collisions (gap < 0.10 m) for the collision line: reported, no pass criterion. n7_rel_r10 2026-12-22 passed every
    check with one of 0.052 m and the checklist did not say so."""
    near = {r: v.get('min_gap_m') for r, v in (safety.get('obstacle') or {}).items() if v.get('near_collisions')}
    n = safety.get('near_collisions') or 0
    return f'; NEAR-COLLISIONS: {n} (gap < 0.10 m; smallest obstacle gap {near})' if n else ', 0 near-collisions'


def load(run, name, default=None):
    p = os.path.join(run, name)
    if not os.path.exists(p):
        return default
    with open(p) as fh:
        return json.load(fh)


def final_division(run):
    rows = []
    p = os.path.join(run, 'allocation.jsonl')
    if os.path.exists(p):
        with open(p) as fh:
            rows = [json.loads(line) for line in fh if line.strip()]
    divs = [r for r in rows if r.get('event') == 'division']
    return (divs[-1] if divs else None), rows


def region_full(r: dict, coverage_ok: bool = False) -> bool:
    """A region counts as fully scanned when it was DONE with no frontier left ('fully_scanned'; 'owner_rule' is the
    older unknown-share rule), or closed with less than MAX_FRONTIER_LEFT_M of frontier left. A run that did not
    record the frontier left (before 2026-12-21 evening) is not proven fully scanned."""
    # owner's decision 2026-12-22: frontier given up after two looks (specks at shelves and crates) is allowed when the coverage
    # criterion is met, and is always listed; without the coverage the 1 m limit holds
    if (r.get('given_up_m') or 0.0) >= MAX_FRONTIER_LEFT_M and not coverage_ok:
        return False
    if r.get('done_by') in ('fully_scanned', 'owner_rule'):
        return True
    left = r.get('frontier_left_m')
    return left is not None and left < MAX_FRONTIER_LEFT_M


def lag_ok(tf: str, dead) -> bool:
    """The verdict of tf_lag.py; with a robot that was killed on purpose (injected_failure.json), every OTHER robot's."""
    if dead is None:
        return 'True' in tf.split('pass')[-1] if 'pass' in tf else False
    worst = {m.group(1): abs(float(m.group(2))) for m in re.finditer(r"^(robot\d+) .*'max_s': (-?[\d.]+)", tf, re.M)}
    worst.pop(dead, None)
    return bool(worst) and max(worst.values()) < 0.5


def help_mode(run) -> str:
    """'share' or 'leader', from the run's manifest; 'leader' for a run that does not say (the default until 2026-12-22 night)."""
    found = re.search(r'"div_help_mode": *"(\w+)"', json.dumps(load(run, 'manifest.json', {}) or {}))
    return found.group(1) if found else 'leader'


def checks(run):
    dead = (load(run, 'injected_failure.json', {}) or {}).get('robot')      # its lag and its own map end with it
    m = load(run, 'metrics.json', {}) or {}
    a = load(run, 'allocator.json', {}) or {}
    fin, rows = final_division(run)
    n_regions = len(fin['regions']) if fin else 0
    names = list(fin['regions']) if fin else []

    def region_name(r):
        k = r.get('region')
        return r.get('name') or (names[k] if isinstance(k, int) and k < len(names) else k)
    # regions closed before the final division do not count: a corrected division starts the work again (run n7_wedge_w2
    # 2026-12-22: '11 of 8')
    t_div = (fin or {}).get('t') or 0.0
    done = [dict(r, name=region_name(r)) for r in a.get('regions_done', []) if r.get('t', t_div) >= t_div]
    by_region = {r['name']: r for r in done}
    not_full = [(r.get('name') or r.get('region'), 'given up after two looks' if r.get('given_up_m') else r.get('done_by'),
                 r.get('given_up_m') or r.get('frontier_left_m', 'unknown'))
                for r in done if not region_full(r, (m.get('coverage_pct') or 0) >= MIN_COVERAGE_PCT)]
    switches = [s for s in a.get('sector_switches', []) if s.get('robot')]
    leader = (load(run, 'division.json', {}) or {}).get('leader')
    bad_switch = [(s['robot'], s.get('why')) for s in switches
                  if not any(s.get(f) for f in ALLOWED_SWITCH) and not str(s.get('why', '')).startswith('leader ')]
    left_work = [(s['robot'], s.get('why')) for s in switches
                 if not re.search(r'done|stalled|no region|every open region|leader|lost|unavailable', str(s.get('why', '')))
                 and not any(s.get(f) for f in ALLOWED_SWITCH)]
    meta = open(os.path.join(run, 'meta.txt')).read() if os.path.exists(os.path.join(run, 'meta.txt')) else ''
    tf = open(os.path.join(run, 'tf_lag.txt')).read() if os.path.exists(os.path.join(run, 'tf_lag.txt')) else ''
    failed = set(re.findall(r'map_saver failed for (\S+)', meta)) - {f'/{dead}/map'}
    maps_ok = os.path.exists(os.path.join(run, 'maps', 'map.pgm')) and not failed
    but = '' if dead is None else f' ({dead} was killed on purpose and is left out)'
    if (a.get('cooperative_from') or {}).get('whole_mission'):         # no regions (sensor rgbd): only the map counts
        n_regions, done, not_full = 1, [{'name': 'whole hall, cooperative'}], []
    c = [
        ('mission ended by itself (all regions done)', m.get('stop_condition') == 'COMPLETED',
         f"{m.get('stop_condition')} at {m.get('time_start_to_stop_sim_s')} s"),
        ('every region done', n_regions > 0 and len(done) == n_regions, f'{len(done)} of {n_regions}'),
        ('every region fully scanned', not not_full and n_regions > 0,
         'yes' + given_up_text(done) if not not_full else '; '.join(f'{n}: {fl} m frontier left ({b})' for n, b, fl in not_full)),
        (f'coverage >= {MIN_COVERAGE_PCT} %', (m.get('coverage_pct') or 0) >= MIN_COVERAGE_PCT,
         f"{m.get('coverage_pct')} % (free IoU {m.get('free_iou')})"),
        ('no collision', m.get('run_failed_collision') is False,
         ('0 collisions' if m.get('run_failed_collision') is False else f"collision: {m.get('run_failed_collision')}")
         + near_text(m.get('safety') or {})),
        ('transform lag check passed', lag_ok(tf, dead),
         (tf.strip().splitlines()[-1] if tf.strip() else 'no tf_lag.txt') + but),
        ('collective map and every robot map saved', maps_ok,
         ('maps/map.pgm' if maps_ok else 'missing or failed') + but),
        ('no goal outside its robot\'s region', (a.get('goals_outside_region') or 0) == 0,
         f"{a.get('goals_inside_region')} inside, {a.get('goals_outside_region')} outside"),
        # owner 2026-12-22: with help mode 'share' every finished robot may leave its region; what must not happen is a robot sent away
        # from a region that still has work
        (('no robot sent away from an unfinished region', not left_work, 'none' if not left_work else str(left_work)) if help_mode(run) == 'share' else
         ('no robot sent to another region (only the helper / the leader)', not bad_switch, 'none' if not bad_switch else str(bad_switch))),
    ]
    info = {'time_sim_s': m.get('time_start_to_stop_sim_s'), 'wall_to_sim': m.get('wall_to_sim_time_ratio'),
            'time_to_coverage_s': (m.get('time_to_coverage_sim_s') or {}).get('since_team_start'),
            'regions': {str(k): v for k, v in by_region.items()},
            'helper': next((s['robot'] for s in switches if s.get('helper')), None),
            'leader_helped': [s.get('to_name') for s in switches if s.get('leader_helps')],
            'compliance': {r: v.get('pct_in_own_region') for r, v in (a.get('region_compliance') or {}).items()},
            'leader': leader}
    return c, info, fin


def draw(run, fin, info, out_png):
    import cv2
    z = np.load(os.path.join(run, 'maps.npz'))
    m = z['merged']
    res, ox, oy = (float(v) for v in z['merged_info'])
    h, w = m.shape
    img = np.full((h, w, 3), 205, np.uint8)
    img[(m >= 0) & (m < 25)] = 255
    img[m >= 65] = 30
    img = img[::-1].copy()
    s = 3
    img = cv2.resize(img, (w * s, h * s), interpolation=cv2.INTER_NEAREST)

    def px(x, y):
        return int((x - ox) / res * s), int((h - (y - oy) / res) * s)
    d = load(run, 'division.json', {}) or {}
    fr, box = d.get('frame'), d.get('box')
    if fin and fr and box:
        cth, sth = math.cos(fr['heading_rad']), math.sin(fr['heading_rad'])

        def uvpx(u, v):
            return px(fr['x0'] + u * cth - v * sth, fr['y0'] + u * sth + v * cth)
        edges, vs = fin['edges'], fin['v_split']
        for e in edges:
            if e is not None:
                cv2.line(img, uvpx(e, box['v_right']), uvpx(e, box['v_left']), (200, 120, 0), 2, cv2.LINE_AA)
        cv2.line(img, uvpx(box['u_rear'], vs), uvpx(box['u_front'], vs), (200, 120, 0), 2, cv2.LINE_AA)
        regions = info['regions']
        for name, owner in fin['regions'].items():
            b = int(name.split()[1].strip(','))                  # 'band 3, left' or 'lane 3, rear': the number of the strip
            lo = box['u_rear'] if edges[b - 1] is None else edges[b - 1]
            hi = box['u_front'] if edges[b] is None else edges[b]
            v = 0.5 * (vs + (box['v_left'] if 'left' in name or 'rear' in name else box['v_right']))
            r = regions.get(name, {})
            ok = bool(r) and region_full(r, True)      # colour only; the coverage check is its own line
            col = (60, 160, 0) if r and ok else (0, 0, 210)
            label = f"{name} ({owner})"
            status = ('not done' if not r else 'fully scanned' if ok else
                      f"closed, {r.get('frontier_left_m', '?')} m of frontier left")
            p = uvpx(0.5 * (lo + hi) - 3.0, v + 0.6)
            cv2.putText(img, label, p, cv2.FONT_HERSHEY_SIMPLEX, 0.55, col, 2, cv2.LINE_AA)
            cv2.putText(img, status, (p[0], p[1] + 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, col, 2, cv2.LINE_AA)
    pts = {}
    p = os.path.join(run, 'estimate.csv')
    if os.path.exists(p):
        with open(p) as fh:
            for q in csv.DictReader(fh):
                pts.setdefault(q['robot'], []).append((float(q['x']), float(q['y'])))
    for i, (robot, pp) in enumerate(sorted(pts.items())):
        pp = pp[::10]
        col = COLOURS[i % len(COLOURS)]
        for a, b in zip(pp, pp[1:], strict=False):
            cv2.line(img, px(*a), px(*b), col, 2, cv2.LINE_AA)
        cv2.circle(img, px(*pp[-1]), 6, col, -1, cv2.LINE_AA)
        cv2.putText(img, robot[5:], (px(*pp[-1])[0] + 7, px(*pp[-1])[1] - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.6, col, 2,
                    cv2.LINE_AA)
    title = (f"Collective map, {len(pts)} robots: {os.path.basename(run.rstrip('/'))}   "
             f"time {info['time_sim_s']} s")
    band = np.full((40, img.shape[1], 3), 255, np.uint8)
    cv2.putText(band, title, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (30, 30, 30), 2, cv2.LINE_AA)
    cv2.imwrite(out_png, np.vstack([band, img]))


def main(run):
    c, info, fin = checks(run)
    src = os.path.join(run, 'maps')
    for ext in ('pgm', 'yaml'):
        if os.path.exists(os.path.join(src, f'map.{ext}')):
            shutil.copyfile(os.path.join(src, f'map.{ext}'), os.path.join(run, f'collective_map.{ext}'))
    if os.path.exists(os.path.join(run, 'collective_map.yaml')):
        y = open(os.path.join(run, 'collective_map.yaml')).read().replace('image: map.pgm', 'image: collective_map.pgm')
        open(os.path.join(run, 'collective_map.yaml'), 'w').write(y)
    png = os.path.join(run, 'collective_map.png')
    try:
        draw(run, fin, info, png)
    except Exception as e:                               # the verdict must not depend on the picture
        png = f'not drawn ({e})'
    done = all(ok for _, ok, _ in c)
    print('=' * 72)
    print(f'Checklist: {run}')
    for name, ok, val in c:
        print(f"  [{'x' if ok else ' '}] {name}: {val}")
    print(f"  helper of the leader: {info['helper']}; leader helped: {info['leader_helped'] or 'none'}")
    print(f"  time to 25/50/75/90/95 % coverage [s]: {info['time_to_coverage_s']}")
    print(f"  collective map: {os.path.join(run, 'collective_map.pgm')}  picture: {png}")
    print('PART DONE' if done else 'NOT DONE: ' + '; '.join(n for n, ok, _ in c if not ok))
    print('=' * 72)
    with open(os.path.join(run, 'part_done.json'), 'w') as fh:
        json.dump({'part_done': done, 'checks': [{'check': n, 'ok': bool(ok), 'value': v} for n, ok, v in c],
                   'info': info, 'thresholds': {'min_coverage_pct': MIN_COVERAGE_PCT,
                                                'max_frontier_left_m': MAX_FRONTIER_LEFT_M}}, fh, indent=1)
    return 0 if done else 1


if __name__ == '__main__':
    sys.exit(main(sys.argv[1]))
