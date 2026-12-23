#!/usr/bin/env python3
"""Collect Tier 2 session results into the Tier 2 output directory (read-only on the raw evidence).

    python3 tier2_aggregate.py <tier2 out dir> <validation log dir> [<log dir> ...]

Reads every <log dir>/*uf_session*/result.json, writes trials.jsonl (one record per trial ID; re-runs `_r1` kept
next to the first run), failures.json and summary.json; reports trials not yet executed as NOT RUN."""
import glob
import json
import os
import sys

import tier2_matrix as tm


def main():
    out, logs = sys.argv[1], sys.argv[2:]
    planned = {t['id']: t for t in tm.trials()}
    records = []
    for d in logs:
        for f in sorted(glob.glob(os.path.join(d, '*uf_session*', 'result.json'))):
            r = json.load(open(f))
            run = os.path.basename(os.path.dirname(f))
            for t in r.get('trials', []):
                records.append(dict(t, run=run, evidence=os.path.dirname(f)))
    by = {}
    for t in records:
        by.setdefault(t['id'], []).append(t)
    with open(os.path.join(out, 'trials.jsonl'), 'w') as fh:
        for t in records:
            fh.write(json.dumps(t, default=str) + '\n')
    final = {i: (by[i][-1]['outcome'] if i in by else 'NOT RUN') for i in planned}
    fails = {i: [{'run': t['run'], 'outcome': t['outcome'], 'note': t['note']} for t in by[i]]
             for i in by if any(t['outcome'] not in ('PASS', 'ESF-PASS') for t in by[i])}
    groups = {}
    for i, o in final.items():
        g = planned[i]['group']
        groups.setdefault(g, {}).setdefault(o, 0)
        groups[g][o] += 1
    json.dump(fails, open(os.path.join(out, 'failures.json'), 'w'), indent=1)
    json.dump({'final_outcome': final, 'by_group': groups, 'records': len(records),
               'serious': [i for i, o in final.items() if o == 'SERIOUS']},
              open(os.path.join(out, 'summary.json'), 'w'), indent=1)
    print(json.dumps(groups, indent=1))


if __name__ == '__main__':
    main()
