"""Tier 1 formation benchmark: PLANNED results of the real generator, feasibility check and multi-robot planner
(no Gazebo, nothing executed). Methodology: docs/formations/FORMATION_BENCHMARKING.md.

    formation_cli benchmark --all --environment all --trials 10 [--out DIR] [--weights W.yaml]

Trial = (condition, formation, spacing scale, orientation, start distribution, seed). Conditions:
  open          factory.sdf, zone A (open assembly area)          site 'open'
  main_aisle    factory.sdf, 3.5 m main aisle between racks      site 'main_aisle'
  narrow_aisle  factory.sdf, 1.8 m aisle between racks           site 'narrow_aisle'
  dense         factory_dense.sdf (seeded obstacles in zone A)   site 'open'
  warehouse     warehouse.sdf (regression / comparison)          the warehouse rendezvous
Start distributions: 'column' = the swarm stands as a 0.8 m column at the site (a TRANSITION; anchors searched
0-6 m ahead, seeded pose noise +-3 cm / +-2 deg); 'scattered' = seeded random poses around the site (an initial
ASSEMBLY at the site). Outputs: trials.csv (raw), trials.jsonl (raw incl. problems), summary.csv, ranking.json,
ranking.md, config.json (software version, file hashes, seeds, weights).
"""
import csv
import hashlib
import json
import math
import os
import random
import resource
import statistics
import subprocess
import time
import zlib
from multiprocessing import Pool

import yaml

from langrobot_formation import formation_catalog as fc
from langrobot_formation import formation_feasibility as ff

ENVIRONMENTS = {                 # name -> (package, world, swarm config)
    'factory': ('langrobot_bringup', 'worlds/factory.sdf', 'config/swarm_factory.yaml'),
    'factory_dense': ('langrobot_bringup', 'worlds/factory_dense.sdf', 'config/swarm_factory_dense.yaml'),
    'warehouse': ('ackermann_simulation', 'worlds/warehouse.sdf', 'config/swarm_warehouse.yaml'),
}
CONDITIONS = {                   # name -> (environment, site name or None = rendezvous)
    'open': ('factory', 'open'), 'main_aisle': ('factory', 'main_aisle'),
    'narrow_aisle': ('factory', 'narrow_aisle'), 'dense': ('factory_dense', 'open'),
    'warehouse': ('warehouse', None)}
AREAS = {                        # condition -> (xmin, ymin, xmax, ymax) every slot must lie in (None = whole map)
    'open': (0.0, 0.0, 12.0, 20.0), 'dense': (0.0, 0.0, 12.0, 20.0),
    'main_aisle': (13.0, 10.4, 22.0, 13.9), 'narrow_aisle': (13.0, 4.8, 22.0, 6.6), 'warehouse': None}
ENV_GROUPS = {'factory': ('open', 'main_aisle', 'narrow_aisle'), 'factory_dense': ('dense',),
              'warehouse': ('warehouse',), 'all': tuple(CONDITIONS)}
SCALES = (1.0, 1.25)
STARTS = ('column', 'scattered')
DEFAULT_WEIGHTS = {             # metric -> (weight, direction); success_rate is a gate AND a score term
    'success_rate': (3.0, 'max'), 'planned_makespan_s': (2.0, 'min'), 'total_path_m': (1.0, 'min'),
    'max_path_m': (1.0, 'min'), 'path_efficiency': (1.0, 'max'), 'min_footprint_gap_m': (1.0, 'max'),
    'planning_cpu_s': (0.5, 'min')}
NUMERIC = ('planning_cpu_s', 'planning_wall_s', 'planned_makespan_s', 'sequential_time_s', 'max_moving_together',
           'total_path_m', 'max_path_m', 'path_efficiency', 'cusps', 'planned_min_disc_distance_m',
           'min_footprint_gap_m', 'min_obstacle_gap_m', 'anchor_ahead_m')
CUSTOM_EXAMPLE = [[0, 0], [-0.8, 0.8], [-0.8, -0.8], [-1.6, 1.6], [-1.6, 0], [-1.6, -1.6], [-2.4, 0]]
_CACHE = {}


def _share(pkg, rel):
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory(pkg), rel)
    except Exception:            # noqa: BLE001  source tree fallback (tests without an install)
        here = os.path.dirname(os.path.abspath(__file__))
        root = os.path.join(here, '..', '..')
        cand = os.path.join(root, pkg, rel)
        if not os.path.exists(cand) and pkg == 'ackermann_simulation':
            cand = os.path.join(root, '..', 'ackermann_robot', pkg, rel)
        return cand


def environment(name):
    """(grid, planner, swarm config, sites) for an environment (cached per process)."""
    if name not in _CACHE:
        from langrobot_formation.assembly_planner import AssemblyPlanner, PlannerParams
        from langrobot_formation.prior_map import load_prior_map
        pkg, world, cfg_rel = ENVIRONMENTS[name]
        with open(_share('langrobot_bringup', cfg_rel)) as fh:
            cfg = yaml.safe_load(fh)
        pm = cfg['prior_map']
        grid = load_prior_map(_share(pkg, world), pm['bounds'], pm.get('resolution', 0.05),
                              [tuple(b) for b in pm.get('extra_obstacles', []) or []])
        a = cfg['assembly']
        planner = AssemblyPlanner(grid, PlannerParams(margin=float(a['plan_clearance']) - PlannerParams.circle_radius))
        sites = {}
        sp = _share('langrobot_bringup', 'worlds/factory_sites.json')
        if name.startswith('factory') and os.path.exists(sp):
            with open(sp) as fh:
                sites = {k: tuple(v) for k, v in json.load(fh)['sites'].items()}
        _CACHE[name] = (grid, planner, cfg, sites)
    return _CACHE[name]


def site_pose(condition):
    env, site = CONDITIONS[condition]
    grid, planner, cfg, sites = environment(env)
    return tuple(float(v) for v in (sites[site] if site else cfg['assembly']['rendezvous']))


def starts_for(kind, condition, seed):
    """{robot id: (x, y, yaw)} for a start distribution (deterministic per seed)."""
    env = CONDITIONS[condition][0]
    grid, planner, cfg, _ = environment(env)
    x, y, yaw = site_pose(condition)
    rng = random.Random(zlib.crc32(f'{kind}|{condition}|{seed}'.encode()))   # stable across processes
    if kind == 'column':
        out = {}
        for k in range(fc.N_ROBOTS):
            d = 0.8 * k
            jitter = (rng.uniform(-0.03, 0.03), rng.uniform(-0.03, 0.03), rng.uniform(-0.035, 0.035)) if k else (0, 0, 0)
            out[k + 1] = (x - d * math.cos(yaw) + jitter[0], y - d * math.sin(yaw) + jitter[1], yaw + jitter[2])
        return out
    from langrobot_formation.prior_map import reachable_mask, sample_spawn_poses
    a = cfg['assembly']
    reach = reachable_mask(grid, (x, y), float(a['plan_clearance']))
    region = (x - 6.0, y - 6.0, x + 6.0, y + 6.0)
    poses = sample_spawn_poses(grid, fc.N_ROBOTS, rng, region, 0.45, 1.0, reach, catalogue_keepout(condition))
    return {k + 1: tuple(p) for k, p in enumerate(poses)}


def catalogue_keepout(condition):
    """Keep-out discs (as degenerate segments) around every slot of every catalogue formation at the site
    (scales and orientations of the matrix): scattered starts never stand on a target slot, the SAME for all
    formations."""
    key = ('keepout', condition)
    if key not in _CACHE:
        pts = set()
        for name in formations():
            for scale in SCALES:
                for orient in (0.0, 90.0):
                    try:
                        sh = shape_for(name, scale, orient)
                    except fc.FormationError:
                        continue
                    for q in ff.place(sh, site_pose(condition)):
                        pts.add((round(q[0], 2), round(q[1], 2)))
        _CACHE[key] = [((px, py), (px, py), 0.7) for px, py in sorted(pts)]
    return _CACHE[key]


def outside_area(slots, condition):
    area = AREAS.get(condition)
    if area is None:
        return []
    return [k for k, (x, y, _) in enumerate(slots) if not (area[0] <= x <= area[2] and area[1] <= y <= area[3])]


def formations():
    out = sorted(n for n in fc.CATALOG if n != 'custom')
    return out + ['custom_example']


def shape_for(name, scale, orientation):
    params = {'scale': scale}
    if orientation:
        params['orientation_deg'] = orientation
    if name == 'custom_example':
        return fc.build('custom', dict(params, positions=CUSTOM_EXAMPLE))
    return fc.build(name, params)


def run_trial(t):
    """One trial dict -> result dict (PLANNED values)."""
    cond, name, scale, orient, start, seed = (t[k] for k in ('condition', 'formation', 'scale', 'orientation',
                                                             'start', 'seed'))
    out = dict(t)
    env = CONDITIONS[cond][0]
    grid, planner, cfg, _ = environment(env)
    try:
        shape = shape_for(name, scale, orient)
    except fc.FormationError as ex:
        out.update(level=fc.GEOMETRY_INVALID, assemblable=False, first_problem=str(ex), n_problems=1)
        return out
    out['drivable'] = shape.drivable
    try:
        starts = starts_for(start, cond, seed)
    except Exception as ex:   # noqa: BLE001
        out.update(level='NO_START', assemblable=False, first_problem=f'start poses: {ex}', n_problems=1)
        return out
    leader = site_pose(cond)
    steps = ff.AHEAD_STEPS if start == 'column' else (0.0,)
    # anchors whose slots leave the condition's area do not measure the condition: skip them
    steps = tuple(d for d in steps if not outside_area(ff.place(shape, (
        leader[0] + d * math.cos(leader[2]), leader[1] + d * math.sin(leader[2]), leader[2])), cond))
    if not steps:
        out.update(level=fc.GEOMETRY_VALID, assemblable=False, n_problems=1, unreachable_slots=0, blocked_slots=0,
                   first_problem=f'does not fit inside the {cond} area at any anchor', anchors_tried=0,
                   result_kind='PLANNED')
        return out
    fp = ff.FeasibilityParams(slot_clearance=float(cfg['assembly']['plan_clearance']))
    t0 = time.process_time()
    rep, tried = ff.find_assembly(shape, leader, grid, planner, starts, 1, None, fp, steps)
    out.update({k: rep.metrics.get(k) for k in NUMERIC})
    out['planning_cpu_s'] = rep.metrics.get('planning_cpu_s', round(time.process_time() - t0, 2))
    out['search_cpu_s'] = round(time.process_time() - t0, 2)
    out['level'] = rep.level
    out['assemblable'] = rep.level == fc.ASSEMBLABLE
    out['n_problems'] = len(rep.problems)
    out['first_problem'] = rep.problems[0][1] if rep.problems else ''
    out['unreachable_slots'] = sum(1 for ix, txt in rep.problems if len(ix) == 1 and
                                   ('not connected' in txt or 'outside' in txt))
    out['blocked_slots'] = sum(1 for ix, txt in rep.problems if len(ix) == 1 and 'slot' in txt and
                               ('clearance' in txt or 'chassis' in txt or 'approach' in txt))
    out['footprint_violation'] = any('footprints' in txt and 't =' in txt for _, txt in rep.problems)
    out['anchors_tried'] = len(tried)
    out['rss_mb'] = round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024.0, 1)
    out['result_kind'] = 'PLANNED'
    return out


def trial_matrix(conditions, names, trials, scales=SCALES):
    out = []
    for cond in conditions:
        for name in names:
            for scale in scales:
                orients = (0.0, 90.0) if cond == 'open' else (0.0,)
                for orient in orients:
                    for start in STARTS:
                        for seed in range(1, trials + 1):
                            out.append({'condition': cond, 'environment': CONDITIONS[cond][0], 'formation': name,
                                        'scale': scale, 'orientation': orient, 'start': start, 'seed': seed})
    return out


def _stats(vals):
    vals = [v for v in vals if isinstance(v, (int, float)) and math.isfinite(v)]
    if not vals:
        return None
    return {'mean': round(statistics.fmean(vals), 3), 'sd': round(statistics.stdev(vals), 3) if len(vals) > 1 else 0.0,
            'min': round(min(vals), 3), 'max': round(max(vals), 3), 'n': len(vals)}


def summarize(rows):
    groups = {}
    for r in rows:
        groups.setdefault((r['condition'], r['formation'], r['scale'], r['orientation'], r['start']), []).append(r)
    out = []
    for key, rs in sorted(groups.items()):
        ok = [r for r in rs if r.get('assemblable')]
        s = {'condition': key[0], 'formation': key[1], 'scale': key[2], 'orientation': key[3], 'start': key[4],
             'trials': len(rs), 'assemblable': len(ok), 'success_rate': round(len(ok) / len(rs), 3),
             'drivable': bool(rs[0].get('drivable')), 'footprint_violations': sum(1 for r in rs if r.get('footprint_violation')),
             'rejected': len(rs) - len(ok), 'unreachable_slots_mean': round(statistics.fmean(
                 [r.get('unreachable_slots', 0) or 0 for r in rs]), 2),
             'typical_problem': max((r.get('first_problem', '') for r in rs if not r.get('assemblable')),
                                    key=lambda p: sum(1 for r in rs if r.get('first_problem') == p), default='')}
        for m in NUMERIC + ('search_cpu_s', 'rss_mb'):
            s[m] = _stats([r.get(m) for r in ok])
        out.append(s)
    return out


def rank(summary, weights=None, min_success=1.0):
    """Per condition and start distribution: formations with success_rate >= min_success (any footprint
    violation = rejected, never a penalty), scored by normalised weighted metrics (scale 1.0, orientation 0)."""
    w = dict(DEFAULT_WEIGHTS, **(weights or {}))
    res = {}
    keys = sorted({(s['condition'], s['start']) for s in summary})
    for cond, start in keys:
        rows = [s for s in summary if s['condition'] == cond and s['start'] == start and s['scale'] == 1.0
                and s['orientation'] == 0.0]
        eligible = [s for s in rows if s['success_rate'] >= min_success and s['footprint_violations'] == 0]
        rejected = [{'formation': s['formation'], 'success_rate': s['success_rate'], 'reason': s['typical_problem']}
                    for s in rows if s not in eligible]
        scores = {}
        for s in eligible:
            scores[s['formation']] = 0.0
        for metric, (weight, direction) in w.items():
            vals = {s['formation']: (s['success_rate'] if metric == 'success_rate' else
                                     (s[metric] or {}).get('mean')) for s in eligible}
            vals = {k: v for k, v in vals.items() if v is not None}
            if len(vals) < 2:
                continue
            lo, hi = min(vals.values()), max(vals.values())
            for k, v in vals.items():
                norm = 0.5 if hi == lo else (v - lo) / (hi - lo)
                scores[k] += weight * (norm if direction == 'max' else 1.0 - norm)
        ordered = sorted(scores, key=lambda k, scores=scores: (-scores[k], k))

        def best(metric, direction, eligible=eligible):
            vals = {s['formation']: (s[metric] or {}).get('mean') for s in eligible if s[metric]}
            if not vals:
                return None
            return (min if direction == 'min' else max)(sorted(vals), key=vals.get)
        res[f'{cond}/{start}'] = {
            'overall': [{'formation': k, 'score': round(scores[k], 3)} for k in ordered],
            'best_fast_assembly': best('planned_makespan_s', 'min'),
            'best_low_distance': best('total_path_m', 'min'),
            'best_max_robot_distance': best('max_path_m', 'min'),
            'best_clearance': best('min_footprint_gap_m', 'max'),
            'rejected': rejected, 'eligible': len(eligible), 'candidates': len(rows)}
    return res


def _hash(path):
    try:
        with open(path, 'rb') as fh:
            return hashlib.sha256(fh.read()).hexdigest()[:16]
    except OSError:
        return None


def provenance():
    here = os.path.dirname(os.path.abspath(__file__))
    src = {f: _hash(os.path.join(here, f)) for f in ('formation_catalog.py', 'formation_feasibility.py',
                                                    'multi_robot_assembly.py', 'assembly_planner.py', 'prior_map.py',
                                                    'formation_benchmark.py')}
    worlds = {e: _hash(_share(p, w)) for e, (p, w, _) in ENVIRONMENTS.items()}
    try:
        head = subprocess.run(['git', '-C', here, 'rev-parse', 'HEAD'], capture_output=True, text=True,
                              timeout=5).stdout.strip()
        dirty = bool(subprocess.run(['git', '-C', here, 'status', '--porcelain'], capture_output=True, text=True,
                                    timeout=10).stdout.strip())
    except Exception:            # noqa: BLE001
        head, dirty = None, None
    return {'git_head': head, 'working_tree_modified': dirty, 'source_sha256_16': src, 'world_sha256_16': worlds}


def run_benchmark(conditions, names, trials, out_dir, weights=None, workers=None, scales=SCALES, log=print):
    os.makedirs(out_dir, exist_ok=True)
    matrix = trial_matrix(conditions, names, trials, scales)
    cfg = {'tier': 1, 'result_kind': 'PLANNED (not executed)', 'conditions': list(conditions),
           'formations': list(names), 'trials_per_configuration': trials, 'scales': list(scales),
           'starts': list(STARTS), 'orientations': {'open': [0.0, 90.0], 'other': [0.0]},
           'weights': {k: list(v) for k, v in dict(DEFAULT_WEIGHTS, **(weights or {})).items()},
           'n_trials': len(matrix), 'started': time.strftime('%Y-%m-%dT%H:%M:%S'), 'provenance': provenance()}
    with open(os.path.join(out_dir, 'config.json'), 'w') as fh:
        json.dump(cfg, fh, indent=1)
    log(f'Tier 1 benchmark: {len(matrix)} trials -> {out_dir}', )
    rows, t0 = [], time.time()
    workers = workers or max(1, (os.cpu_count() or 2) - 2)
    # every finished trial is appended immediately: an interrupted run keeps its results, and a restart with the
    # same --out skips the trials already done (resume)
    partial = os.path.join(out_dir, 'trials_partial.jsonl')
    done = {}
    if os.path.exists(partial):
        with open(partial) as fh:
            for line in fh:
                try:
                    r = json.loads(line)
                except ValueError:
                    continue
                done[_trial_key(r)] = r
    rows = [done[k] for k in done]
    todo = [t for t in matrix if _trial_key(t) not in done]
    log(f'  resuming: {len(rows)} trials already done, {len(todo)} to run' if done else f'  {len(todo)} trials to run')
    with Pool(workers) as pool, open(partial, 'a') as out:
        for k, r in enumerate(pool.imap_unordered(run_trial, todo, chunksize=4)):
            rows.append(r)
            out.write(json.dumps(r) + '\n')
            out.flush()
            if (k + 1) % 50 == 0 or k + 1 == len(todo):
                log(f'  {len(rows)}/{len(matrix)} trials, {time.time() - t0:.0f} s')
    rows.sort(key=lambda r: (r['condition'], r['formation'], r['scale'], r['orientation'], r['start'], r['seed']))
    fields = sorted({k for r in rows for k in r})
    with open(os.path.join(out_dir, 'trials.csv'), 'w', newline='') as fh:
        wr = csv.DictWriter(fh, fieldnames=fields)
        wr.writeheader()
        wr.writerows(rows)
    with open(os.path.join(out_dir, 'trials.jsonl'), 'w') as fh:
        for r in rows:
            fh.write(json.dumps(r) + '\n')
    summary = summarize(rows)
    with open(os.path.join(out_dir, 'summary.json'), 'w') as fh:
        json.dump(summary, fh, indent=1)
    flat = []
    for s in summary:
        f = {k: v for k, v in s.items() if not isinstance(v, dict) and v is not None or k in ('formation',)}
        for m in NUMERIC:
            st = s.get(m) or {}
            for q in ('mean', 'sd', 'min', 'max'):
                f[f'{m}_{q}'] = st.get(q)
        flat.append(f)
    with open(os.path.join(out_dir, 'summary.csv'), 'w', newline='') as fh:
        wr = csv.DictWriter(fh, fieldnames=sorted({k for f in flat for k in f}))
        wr.writeheader()
        wr.writerows(flat)
    ranking = rank(summary, weights)
    with open(os.path.join(out_dir, 'ranking.json'), 'w') as fh:
        json.dump(ranking, fh, indent=1)
    with open(os.path.join(out_dir, 'ranking.md'), 'w') as fh:
        fh.write(ranking_markdown(ranking, cfg))
    cfg['finished'], cfg['wall_s'] = time.strftime('%Y-%m-%dT%H:%M:%S'), round(time.time() - t0, 1)
    with open(os.path.join(out_dir, 'config.json'), 'w') as fh:
        json.dump(cfg, fh, indent=1)
    log(f'done in {time.time() - t0:.0f} s')
    return rows, summary, ranking


def _trial_key(t):
    return (t['condition'], t['formation'], float(t['scale']), float(t['orientation']), t['start'], int(t['seed']))


def ranking_markdown(ranking, cfg):
    lines = ['# Tier 1 ranking (PLANNED, not executed)', '',
             f'{cfg["n_trials"]} trials, {cfg["trials_per_configuration"]} seeds per configuration; '
             'eligible = assemblable in every trial (scale 1.0, orientation 0). Any footprint violation rejects.', '']
    for key, r in ranking.items():
        lines.append(f'## {key}: {r["eligible"]} of {r["candidates"]} formations eligible')
        lines.append('')
        lines.append('| rank | formation | score |')
        lines.append('|---|---|---|')
        for i, o in enumerate(r['overall'], 1):
            lines.append(f'| {i} | {o["formation"]} | {o["score"]} |')
        lines.append('')
        lines.append(f'fastest (planned makespan): {r["best_fast_assembly"]} · least total distance: '
                     f'{r["best_low_distance"]} · largest clearance: {r["best_clearance"]}')
        if r['rejected']:
            lines.append('')
            lines.append('rejected: ' + '; '.join(f'{x["formation"]} ({x["success_rate"]:.0%}: {x["reason"][:80]})'
                                                   for x in r['rejected']))
        lines.append('')
    return '\n'.join(lines)


def cli_main(a):
    if getattr(a, 'design', 'full') == 'reduced':
        out = a.out or os.path.join(os.environ.get('LANGROBOT_RUNS', os.path.expanduser('~/langrobot_runs')), 'benchmark',
                                    time.strftime('tier1_reduced_%Y%m%d_%H%M%S'))
        run_reduced(out)
        print(f'results: {out} (PLANNED results; Gazebo execution is Tier 2)')
        return 0
    names = formations() if a.all or not a.formation else [fc.resolve(n).name for n in a.formation]
    if a.environment not in ENV_GROUPS:
        print(f'--environment must be one of {sorted(ENV_GROUPS)}')
        return 2
    if a.trials < 1:
        print('--trials must be >= 1')
        return 2
    weights = None
    if a.weights:
        with open(a.weights) as fh:
            weights = {k: tuple(v) for k, v in (yaml.safe_load(fh) or {}).items()}
    out = a.out or os.path.join(os.environ.get('LANGROBOT_RUNS', os.path.expanduser('~/langrobot_runs')), 'benchmark',
                                time.strftime('tier1_%Y%m%d_%H%M%S'))
    run_benchmark(ENV_GROUPS[a.environment], names, a.trials, out, weights)
    print(f'results: {out}/ranking.md (PLANNED results; Gazebo execution is Tier 2)')
    return 0


# ================================================================== reduced staged design
# docs/formations/TIER1_REDUCED_EXPERIMENT_DESIGN.md (approved by the owner 2026-12-04)
CONTROLS = ('column', 'two_teams')
FAMILIES = {
    'lanes': ('double_column', 'triple_column', 'staggered', 'echelon_left', 'echelon_right'),
    'v': ('v', 'inverted_v', 'arrow', 'wedge'),
    'blocks': ('grid', 'square', 'rectangle', 'diamond'),
    'rings': ('circle', 'semicircle'),
    'teams': ('two_teams_side', 'three_teams'),
    'others': ('row', 'cross', 'custom_example')}
FAMILY_OF = {f: fam for fam, fs in FAMILIES.items() for f in fs}
B_SPACING_CONDITIONS = ('open', 'main_aisle', 'dense')
C_SEEDS = (2, 3, 4)


def _t(cond, name, scale, orient, start, seed, stage):
    return {'condition': cond, 'environment': CONDITIONS[cond][0], 'formation': name, 'scale': scale,
            'orientation': orient, 'start': start, 'seed': seed, 'stage': stage}


def stage_a_geometry(names):
    out = []
    for n in names:
        for scale in SCALES:
            for orient in (0.0, 90.0):
                try:
                    s = shape_for(n, scale, orient)
                    out.append({'formation': n, 'scale': scale, 'orientation': orient, 'level': s.level,
                                'width_m': round(s.width, 3), 'depth_m': round(s.depth, 3),
                                'min_centre_distance_m': round(s.min_centre_distance, 3), 'drivable': s.drivable,
                                'problems': [t for _, t in s.problems]})
                except fc.FormationError as ex:
                    out.append({'formation': n, 'scale': scale, 'orientation': orient, 'level': 'GEOMETRY_INVALID',
                                'problems': [str(ex)]})
    return out


def stage_a_matrix(names):
    return [_t('open', n, 1.0, 0.0, st, 1, 'A') for n in names for st in STARTS]


def stage_a_decision(names, geometry, rows):
    """{formation: (passes, reason)}; controls always continue."""
    out = {}
    for n in names:
        geo_ok = all(g['level'] != 'GEOMETRY_INVALID' for g in geometry if g['formation'] == n and g['orientation'] == 0.0)
        rs = [r for r in rows if r['formation'] == n and r['condition'] == 'open' and r['scale'] == 1.0
              and r['orientation'] == 0.0 and r['seed'] == 1]
        feas = any(r.get('assemblable') for r in rs)
        if geo_ok and feas:
            out[n] = (True, 'geometry valid at both scales; assemblable in open from ' +
                      ', '.join(r['start'] for r in rs if r.get('assemblable')))
        else:
            why = ('geometry invalid at orientation 0' if not geo_ok else
                   'not assemblable in open from either start: ' + '; '.join(
                       f'{r["start"]}: {(r.get("first_problem") or "")[:90]}' for r in rs))
            out[n] = (n in CONTROLS, ('CONTROL, continues although: ' if n in CONTROLS else 'EXCLUDED: ') + why)
    return out


def stage_b_matrix(passed):
    out = []
    for n in passed:
        out += [_t(c, n, 1.0, 0.0, st, 1, 'B') for c in CONDITIONS for st in STARTS]
        out += [_t(c, n, 1.25, 0.0, 'column', 1, 'B') for c in B_SPACING_CONDITIONS]
        out.append(_t('open', n, 1.0, 90.0, 'column', 1, 'B'))
    return out


def _mean(vals):
    v = [x for x in vals if isinstance(x, (int, float)) and math.isfinite(x)]
    return statistics.fmean(v) if v else None


def stage_c_selection(passed, rows):
    """Controls + up to 4 static formations (eligibility, Pareto filter, one per family). Returns a dict with the
    inputs, the Pareto set and the decision (written to selection.json)."""
    base = [r for r in rows if r['scale'] == 1.0 and r['orientation'] == 0.0 and r['seed'] == 1
            and r['stage'] in ('A', 'B')]
    feats = {}
    for n in passed:
        rs = [r for r in base if r['formation'] == n]
        ok = [r for r in rs if r.get('assemblable')]
        conds = sorted({r['condition'] for r in ok})
        feats[n] = {'conditions_feasible': len(conds), 'conditions': conds,
                    'violation': any(r.get('footprint_violation') for r in rs),
                    'makespan': _mean(r.get('planned_makespan_s') for r in ok),
                    'total_path': _mean(r.get('total_path_m') for r in ok),
                    'footprint_gap': _mean(r.get('min_footprint_gap_m') for r in ok),
                    'obstacle_gap': _mean(r.get('min_obstacle_gap_m') for r in ok),
                    'cpu': _mean(r.get('planning_cpu_s') for r in ok), 'family': FAMILY_OF.get(n, 'controls')}
    eligible = [n for n in passed if n not in CONTROLS and feats[n]['conditions_feasible'] >= 3 and not feats[n]['violation']
                and feats[n]['makespan'] is not None]
    sense = (('conditions_feasible', 1), ('makespan', -1), ('total_path', -1), ('footprint_gap', 1),
             ('obstacle_gap', 1), ('cpu', -1))

    def dominates(a, b):
        ge = all(feats[a][k] * s >= feats[b][k] * s for k, s in sense)
        gt = any(feats[a][k] * s > feats[b][k] * s for k, s in sense)
        return ge and gt
    pareto = sorted(n for n in eligible if not any(dominates(o, n) for o in eligible if o != n))
    order = sorted(eligible, key=lambda n: (n not in pareto, -feats[n]['conditions_feasible'], feats[n]['makespan'], n))
    chosen, fams = [], set()
    for n in order:
        if len(chosen) == 4:
            break
        if feats[n]['family'] in fams:
            continue
        chosen.append(n)
        fams.add(feats[n]['family'])
    return {'rule': 'TIER1_REDUCED_EXPERIMENT_DESIGN.md Stage C', 'features': feats, 'eligible': eligible,
            'pareto': pareto, 'static_selected': chosen, 'candidates': list(CONTROLS) + chosen,
            'note': '' if len(chosen) == 4 else f'only {len(chosen)} static formations met the rule'}


def stage_c_matrix(candidates):
    return [_t(c, n, 1.0, 0.0, st, seed, 'C') for n in candidates for c in CONDITIONS for st in STARTS for seed in C_SEEDS]


def _run_stage(matrix, partial, done, workers, log, label):
    todo = [t for t in matrix if _trial_key(t) not in done]
    reused = len(matrix) - len(todo)
    log(f'stage {label}: {len(matrix)} trials, {reused} reused by key, {len(todo)} to run')
    t0 = time.time()
    if todo:
        with Pool(workers) as pool, open(partial, 'a') as out:
            for k, r in enumerate(pool.imap_unordered(run_trial, todo, chunksize=2)):
                done[_trial_key(r)] = r
                out.write(json.dumps(r) + '\n')
                out.flush()
                if (k + 1) % 25 == 0 or k + 1 == len(todo):
                    log(f'  stage {label}: {k + 1}/{len(todo)}, {time.time() - t0:.0f} s')
    return {'trials': len(matrix), 'reused': reused, 'run': len(todo), 'wall_s': round(time.time() - t0, 1)}


def run_reduced(out_dir, workers=None, log=print, names=None):
    os.makedirs(out_dir, exist_ok=True)
    names = names or formations()
    workers = workers or max(1, (os.cpu_count() or 2) - 2)
    partial = os.path.join(out_dir, 'trials_partial.jsonl')
    done = {}
    if os.path.exists(partial):
        for line in open(partial):
            try:
                r = json.loads(line)
                done[_trial_key(r)] = r
            except ValueError:
                continue
    cfg = {'tier': 1, 'design': 'reduced (TIER1_REDUCED_EXPERIMENT_DESIGN.md)', 'result_kind': 'PLANNED (not executed)',
           'formations': names, 'conditions': list(CONDITIONS), 'starts': list(STARTS), 'workers': workers,
           'started': time.strftime('%Y-%m-%dT%H:%M:%S'), 'provenance': provenance(), 'stages': {}}
    geometry = stage_a_geometry(names)
    json.dump(geometry, open(os.path.join(out_dir, 'stageA_geometry.json'), 'w'), indent=1)
    cfg['stages']['A'] = _run_stage(stage_a_matrix(names), partial, done, workers, log, 'A')
    decision = stage_a_decision(names, geometry, list(done.values()))
    json.dump({n: {'continues': p, 'reason': w} for n, (p, w) in decision.items()},
              open(os.path.join(out_dir, 'stageA_decision.json'), 'w'), indent=1)
    passed = [n for n in names if decision[n][0]]
    cfg['stages']['A']['passed'] = passed
    cfg['stages']['A']['excluded'] = [n for n in names if not decision[n][0]]
    cfg['stages']['B'] = _run_stage(stage_b_matrix(passed), partial, done, workers, log, 'B')
    selection = stage_c_selection(passed, list(done.values()))
    json.dump(selection, open(os.path.join(out_dir, 'selection.json'), 'w'), indent=1, default=str)
    cfg['stages']['C'] = _run_stage(stage_c_matrix(selection['candidates']), partial, done, workers, log, 'C')
    cfg['stages']['C']['candidates'] = selection['candidates']
    rows = sorted(done.values(), key=lambda r: (r['condition'], r['formation'], r['scale'], r['orientation'],
                                                r['start'], r['seed']))
    with open(os.path.join(out_dir, 'trials.jsonl'), 'w') as fh:
        for r in rows:
            fh.write(json.dumps(r) + '\n')
    fields = sorted({k for r in rows for k in r})
    with open(os.path.join(out_dir, 'trials.csv'), 'w', newline='') as fh:
        wr = csv.DictWriter(fh, fieldnames=fields)
        wr.writeheader()
        wr.writerows(rows)
    json.dump(summarize(rows), open(os.path.join(out_dir, 'summary.json'), 'w'), indent=1)
    cfg['finished'] = time.strftime('%Y-%m-%dT%H:%M:%S')
    cfg['n_records'] = len(rows)
    json.dump(cfg, open(os.path.join(out_dir, 'config.json'), 'w'), indent=1)
    log(f'reduced design done: {len(rows)} records')
    return rows, selection
