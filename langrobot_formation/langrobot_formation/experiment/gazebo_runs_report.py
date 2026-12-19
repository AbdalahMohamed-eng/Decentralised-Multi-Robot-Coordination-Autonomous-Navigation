"""Table of assemble-CLI Gazebo runs (GAZEBO-EXECUTED, not verified).

Every number is read from the run folders.

  python3 -m langrobot_formation.experiment.gazebo_runs_report RUN_DIR [RUN_DIR ...] \
      --spread results/formation/offline_spread_after.json --csv results/formation/gazebo_runs.csv \
      --md docs/formation/GAZEBO_RUNS.md

A run folder is what ``assemble`` writes: request.json (+ session/result.json, session/manifest.json)."""
import argparse
import csv
import json
import os
from typing import Optional

from langrobot_formation.assembly_experiment import seed_from_launch_log
from langrobot_formation.assembly_params import end_state

LABEL = 'GAZEBO-EXECUTED (not verified: the owner checks the screenshots)'
COLUMNS = ('formation', 'layout', 'robots', 'spacing_m', 'commit', 'dirty_files', 'noise_seed',
           'noise_seed_source', 'end_state', 'priority_rule', 'assignment', 'offline_exact_makespan_s',
           'online_plan_makespan_s',
           'online_candidates_makespan_s', 'planning_delay_s', 'moving_time_s', 'assembled_from_request_s',
           'min_footprint_gap_m', 'min_obstacle_gap_m', 'collisions', 'contacts', 'realtime_factor',
           'session_wall_min', 'offline_spread_min_s', 'offline_spread_max_s', 'online_plan_in_offline_range',
           'reason', 'poses_used', 'run_dir', 'screens')


def _load(path: str) -> Optional[dict]:
    if not os.path.exists(path):
        return None
    with open(path) as fh:
        return json.load(fh)


def _get(d: Optional[dict], *keys, default=None):
    for k in keys:
        if not isinstance(d, dict) or k not in d:
            return default
        d = d[k]
    return d


def spread_rows(path: Optional[str]) -> dict:
    """{(formation, layout): row} of an offline spread file ({} when none is given)."""
    doc = _load(path) if path else None
    return {(r['formation'], r['layout']): r for r in (doc or {}).get('rows', [])}


def in_range(value: Optional[float], row: Optional[dict]) -> str:
    if value is None or not row or row.get('min_s') is None:
        return 'n/a'
    if value < row['min_s']:
        return 'below'
    return 'above' if value > row['max_s'] else 'inside'


def noise_seed(run_dir: str, manifest: dict) -> 'tuple[Optional[int], str]':
    """(seed, source): the manifest's value, else sim_positioning's start-up line in launch.log."""
    if manifest.get('noise_seed') is not None:
        return manifest['noise_seed'], 'manifest'
    path = os.path.join(run_dir, 'session', 'launch.log')
    if os.path.exists(path):
        with open(path, errors='replace') as fh:
            seed = seed_from_launch_log(fh)
        if seed is not None:
            return seed, 'launch.log'
    return None, 'not recorded'


def run_row(run_dir: str, spread: dict) -> dict:
    req = _load(os.path.join(run_dir, 'request.json')) or {}
    res = _load(os.path.join(run_dir, 'session', 'result.json'))
    man = _load(os.path.join(run_dir, 'session', 'manifest.json')) or {}
    plan = req.get('plan', {})
    a = (res or {}).get('assembly', {})
    m = _get(a, 'plan', 'metrics', default={}) or {}
    if plan and not plan.get('assemblable'):
        state = 'INFEASIBLE'
    elif not os.path.exists(os.path.join(run_dir, 'session', 'launch.log')):
        # e.g. the simulation lock was held by another session: nothing was launched
        state = 'NOT_STARTED'
    else:
        state = end_state(res)
    seed, seed_src = noise_seed(run_dir, man)
    online = m.get('planned_makespan_s')
    sp = spread.get((req.get('formation'), req.get('layout')))
    cand = _get(m, 'candidates', 'makespan_s')
    chosen = _get(m, 'candidates', 'chosen', default=0)
    poses = _get(m, 'planner_input', 'poses_world', default=[])
    code = req.get('code_at_request', {})
    shots = os.path.join(run_dir, 'session', 'screens')
    return {
        'formation': req.get('formation'), 'layout': req.get('layout'), 'robots': req.get('robots'),
        'spacing_m': req.get('spacing'), 'commit': (code.get('commit') or man.get('git_commit') or '')[:10],
        'dirty_files': len(code.get('dirty_files', [])), 'noise_seed': seed, 'noise_seed_source': seed_src,
        'end_state': state, 'priority_rule': m.get('priority'),
        'assignment': json.dumps(_get(a, 'plan', 'assignment'), sort_keys=True) if a else '',
        'offline_exact_makespan_s': plan.get('planned_makespan_s'), 'online_plan_makespan_s': online,
        'online_candidates_makespan_s': json.dumps(cand) if cand is not None else '',
        'planning_delay_s': a.get('planning_latency_s'), 'moving_time_s': a.get('executing_to_assembled_s'),
        'assembled_from_request_s': a.get('assembled_at_s'),
        'min_footprint_gap_m': a.get('min_footprint_gap_m'),
        'min_obstacle_gap_m': a.get('min_obstacle_gap_m'),
        'collisions': len(a.get('collisions', [])) if a else '',
        'contacts': len(a.get('contacts', [])) if a else '',
        'realtime_factor': _get(res, 'realtime_factor', 'rtf_overall'),
        'session_wall_min': round(res['wall_total_s'] / 60, 1) if res and res.get('wall_total_s') else '',
        'offline_spread_min_s': (sp or {}).get('min_s'), 'offline_spread_max_s': (sp or {}).get('max_s'),
        'online_plan_in_offline_range': in_range(online, sp),
        'reason': (plan.get('reason') if state == 'INFEASIBLE' else a.get('reason')) or '',
        'poses_used': json.dumps(poses[chosen] if len(poses) > chosen else poses),
        'run_dir': run_dir, 'screens': shots if os.path.isdir(shots) else '',
    }


def markdown(rows: list, spread_path: Optional[str]) -> str:
    def f(v):
        return '-' if v in (None, '') else str(v)
    out = ['# Gazebo runs: one assembly per formation', '', f'**Label: {LABEL}.**', '',
           'One run per formation is one random draw of the positioning noise: '
           'no ranking is claimed from these runs; '
           'the ranking uses the offline medians with their spread (OFFLINE_SPREAD.md). '
           'Simulated, not real-world.', '',
           f"Offline range compared against: `{spread_path or 'none'}`.", '',
           '| formation | end state | offline exact [s] | online plan [s] | offline range [s] | in range '
           '| planning delay [s] | moving [s] | assembled from request [s] | min footprint gap [m] '
           '| min obstacle gap [m] | collisions | RTF | wall [min] |', '|' + '---|' * 14]
    for r in rows:
        lo, hi = r['offline_spread_min_s'], r['offline_spread_max_s']
        rng = '-' if lo is None else f'{lo}-{hi}'
        out.append(f"| {r['formation']} | {r['end_state']} | {f(r['offline_exact_makespan_s'])} "
                   f"| {f(r['online_plan_makespan_s'])} | {rng} | {r['online_plan_in_offline_range']} "
                   f"| {f(r['planning_delay_s'])} | {f(r['moving_time_s'])} "
                   f"| {f(r['assembled_from_request_s'])} "
                   f"| {f(r['min_footprint_gap_m'])} | {f(r['min_obstacle_gap_m'])} | {f(r['collisions'])} "
                   f"| {f(r['realtime_factor'])} | {f(r['session_wall_min'])} |")
    out += ['', '## Per run', '']
    for r in rows:
        out.append(f"- **{r['formation']}** ({r['end_state']}): commit {r['commit']} (dirty files "
                   f"{r['dirty_files']}), noise seed {r['noise_seed']} ({r['noise_seed_source']}), "
                   f"priority rule {f(r['priority_rule'])}, "
                   f"assignment {f(r['assignment'])}, candidates {f(r['online_candidates_makespan_s'])}. "
                   f"Run folder `{r['run_dir']}`"
                   + (f"; screenshots `{r['screens']}`" if r['screens'] else '')
                   + (f". Reason: {r['reason']}" if r['reason'] else '') + '.')
    return '\n'.join(out) + '\n'


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('runs', nargs='+')
    ap.add_argument('--spread', default=None,
                    help='offline_spread_<tag>.json to compare the online plan with')
    ap.add_argument('--csv', required=True)
    ap.add_argument('--md', required=True)
    a = ap.parse_args(argv)
    sp = spread_rows(a.spread)
    runs = list(dict.fromkeys(os.path.abspath(d).rstrip('/') for d in a.runs))     # each folder once
    rows = [run_row(d, sp) for d in runs]
    with open(a.csv, 'w', newline='') as fh:
        w = csv.DictWriter(fh, COLUMNS)
        w.writeheader()
        w.writerows(rows)
    with open(a.md, 'w') as fh:
        fh.write(markdown(rows, a.spread))
    print(f'{len(rows)} runs -> {a.csv}, {a.md}')


if __name__ == '__main__':
    main()
