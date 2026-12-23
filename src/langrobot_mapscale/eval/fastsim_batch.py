#!/usr/bin/env python3
"""Many fastsim.py missions in parallel; one row per mission. PLANNED (offline) results, not Gazebo evidence.

  fastsim_batch.py <suite> <out_dir> [--jobs 4]      suites: SUITES below (worlds, formations, sensors, failures, seeds)
Writes <out_dir>/results.jsonl and results.md. Exit 1 if a mission crashed, did not complete, had a contact, or missed
the coverage it is expected to reach (`expect`, percent; a failed robot is not a reason to lower it)."""
import argparse
import json
import os
import shutil
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
HALL = 'hall:24x14:clutter=6:seed=1'


def m(name, *args, expect=95.0):
    return {'name': name, 'args': [str(a) for a in args], 'expect': expect}


SUITES = {
    'smoke': [m('hall3', '--world', 'hall:14x10', '--formation', 'column', '-n', 3, '--at', 5, 5, 0, '--limit', 200)],
    'worlds': [
        m('depot', '--world', 'depot', '--limit', 400),
        m('warehouse', '--world', 'warehouse', '--layout', 'formation', '--limit', 900),
        m('factory', '--world', 'factory', '--layout', 'row_default', '--limit', 600),
        m('hall_empty', '--world', 'hall:24x14', '--formation', 'column', '--at', 5.6, 7, 0, '--limit', 400),
        m('hall_clutter', '--world', HALL, '--formation', 'column', '--at', 5.6, 7, 0, '--limit', 400),
        m('hall_rooms', '--world', 'hall:30x14:rooms=3', '--formation', 'column', '--at', 5.6, 7, 0, '--limit', 600),
        m('corridor', '--world', 'hall:30x4', '--formation', 'column', '--at', 5.6, 2, 0, '--limit', 400),
        m('small', '--world', 'hall:9x8', '--formation', 'column', '--at', 5.6, 4, 0, '--limit', 300),
        m('large', '--world', 'hall:45x28:clutter=16:seed=4', '--formation', 'column', '--at', 5.6, 14, 0,
          '--limit', 1200)],
    'formations': [m(f, '--world', HALL, '--formation', f'{f}:{sp}', '--at', 5.6, 7, 0, '--limit', 400)
                   for f, sp in (('column', 0.8), ('row', 1.0), ('wedge', 0.9), ('two_columns', 0.9), ('circle', 1.0),
                                 ('scatter', 1.0), ('scatter', 2.0))]
    + [m(f'n{n}', '--world', HALL, '--formation', 'column', '-n', n, '--at', 5.6, 7, 0, '--limit', 700)
       for n in (1, 2, 3, 5)]
    + [m('depot_wedge_object_ahead', '--world', 'depot', '--formation', 'wedge:0.9', '--at', -1, 1, 0, '--limit', 500)]
    + [m('facing_wall', '--world', HALL, '--formation', 'column', '--at', 2.0, 7, 3.1416, '--limit', 500)],
    'sensors': [m('rgbd_hall', '--world', HALL, '--formation', 'column', '--at', 5.6, 7, 0, '--sensor', 'rgbd',
                  '--limit', 900),
                m('rgbd_n2_depot', '--world', 'depot', '--formation', 'column:1.0', '-n', 2, '--at', 0, 0, 0, '--sensor',
                  'rgbd', '--limit', 900),
                m('rgbd_depot', '--world', 'depot', '--sensor', 'rgbd', '--limit', 900),
                m('rgbd_n1', '--world', 'hall:14x10', '--formation', 'column', '-n', 1, '--at', 5, 5, 0, '--sensor', 'rgbd',
                  '--limit', 700)],
    'failures': [m(f.replace(':', '_').replace('@', '_t'), '--world', HALL, '--formation', 'column', '--at', 5.6, 7, 0,
                   '--limit', 600, '--fail', f)
                 for f in ('dead:robot4@60', 'dead:robot1@20', 'dead:robot1@100', 'dead:robot7@2', 'mute:robot3@50+40',
                           'mute:robot1@30+30', 'scan:robot5@40+30', 'scan:robot2@70', 'slow:robot3@10',
                           'block:robot6@5', 'block:robot2@30', 'spin:robot1@60', 'spin:robot7@50')]
    + [m('refuse30', '--world', HALL, '--formation', 'column', '--at', 5.6, 7, 0, '--limit', 600, '--refuse', 0.3),
       m('pose_error_15cm', '--world', HALL, '--formation', 'column', '--at', 5.6, 7, 0, '--limit', 600,
         '--pose-error', 0.15)],
    'seeds': [m(f's{s}', '--world', f'hall:26x15:clutter=9:seed={s}', '--formation', 'column', '--at', 5.6, 7.5, 0,
                '--limit', 500) for s in range(1, 9)]}


def snapshot(out):
    """Copy of the code the missions run (<out>/code), so that edits during a batch change nothing and the results keep
    the code they came from."""
    repo = os.path.dirname(os.path.dirname(HERE))
    skip = shutil.ignore_patterns('__pycache__', '.pytest_cache', 'docs', '*.png', '*.pgm', 'test', 'data', 'meshes')
    for pkg in ('langrobot_mapscale', 'langrobot_formation', 'langrobot_stage1', 'langrobot_bringup'):
        shutil.copytree(os.path.join(repo, pkg), os.path.join(out, 'code', pkg), ignore=skip)
    return os.path.join(out, 'code', 'langrobot_mapscale', 'eval', 'fastsim.py')


def run(job, out, script):
    d = os.path.join(out, job['name'] + (f"_{job['k']}" if job['k'] else ''))
    p = subprocess.run([sys.executable, script, *job['args'], '--out', d, '--png', d + '.png'],
                       capture_output=True, text=True, check=False)
    try:
        r = json.loads(p.stdout.strip().splitlines()[-1])
    except (IndexError, ValueError):
        r = {'result': 'CRASHED', 'error': (p.stderr or p.stdout).strip().splitlines()[-3:]}
    r.update(name=job['name'], expect=job['expect'], args=' '.join(job['args']))
    r['ok'] = (r['result'] == 'COMPLETED' and r['contacts'] == 0 and r['coverage_pct'] >= job['expect'])
    print(('ok  ' if r['ok'] else 'FAIL'), r['name'], r['result'], r.get('time_s'), 's', r.get('coverage_pct'), '%',
          r.get('regions_done'), 'contacts', r.get('contacts'), r.get('error', ''), flush=True)
    return r


def main():
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('suite', choices=[*SUITES, 'all'])
    p.add_argument('--only', default='', help='comma-separated mission names')
    p.add_argument('out')
    p.add_argument('--jobs', type=int, default=4)
    a = p.parse_args()
    os.makedirs(a.out)                                   # never overwrite an earlier batch
    script = snapshot(a.out)
    jobs = [j for s in (SUITES if a.suite == 'all' else [a.suite]) for j in SUITES[s]]
    jobs = [j for j in jobs if not a.only or j['name'] in a.only.split(',')]
    seen = {}
    for j in jobs:
        j['k'] = seen.get(j['name'], 0)
        seen[j['name']] = j['k'] + 1
    with ThreadPoolExecutor(a.jobs) as ex:
        rows = list(ex.map(lambda j: run(j, a.out, script), jobs))
    with open(os.path.join(a.out, 'results.jsonl'), 'w') as fh:
        fh.writelines(json.dumps(r) + '\n' for r in rows)
    with open(os.path.join(a.out, 'results.md'), 'w') as fh:
        fh.write('PLANNED (offline fastsim), not Gazebo.\n\n| mission | ok | result | time s | coverage % | regions | '
                 'contacts | arguments |\n|---|---|---|---|---|---|---|---|\n')
        for r in rows:
            fh.write(f"| {r['name']} | {'yes' if r['ok'] else 'NO'} | {r['result']} | {r.get('time_s')} | "
                     f"{r.get('coverage_pct')} | {r.get('regions_done')} | {r.get('contacts')} | `{r['args']}` |\n")
    print(sum(r['ok'] for r in rows), 'of', len(rows), 'ok')
    sys.exit(0 if all(r['ok'] for r in rows) else 1)


if __name__ == '__main__':
    main()
