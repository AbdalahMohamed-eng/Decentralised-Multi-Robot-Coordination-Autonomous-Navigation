"""Markdown report of offline spread runs (PLANNED, offline). Every number is read from the given JSON files.

  python3 -m langrobot_formation.experiment.spread_report results/formation/offline_spread_before.json \
      results/formation/offline_spread_after.json --out docs/formation/OFFLINE_SPREAD.md

The first file is the reference (BEFORE); each later file is compared with it pair by pair."""
import argparse
import json
import os
from itertools import pairwise
from typing import Optional

Row = dict


def _key(r: Row) -> tuple:
    return r['layout'], r['formation']


def _fmt(v: Optional[float], nd: int = 1) -> str:
    return '-' if v is None else f'{v:.{nd}f}'


def variant_name(doc: dict, rows_key: str = 'rows') -> str:
    k = doc['candidates'] if rows_key == 'rows' else 1
    m = doc.get('planning_margin_m', 0.0) or 0.0
    return (f"{doc['tag']}: {doc['samples']} reading(s) averaged, best of {k}, margin {m:g} m, "
            f"{doc['draws']} draws")


def limit_draws(doc: dict, n: int) -> dict:
    """The same run summarised over its first ``n`` draws only.

    Draw d has the same noise in every run with the same base seed, so two runs cut to the same n are
    compared on identical inputs."""
    from langrobot_formation.experiment.assembly_plan_spread import best_of, summarise_pair
    if n >= doc['draws']:
        return doc
    by: dict[tuple, list] = {}
    for p in doc['plans']:
        by.setdefault((p['formation'], p['layout']), []).append(p)

    def table(k):
        out = []
        for (f, lay), plans in sorted(by.items(), key=lambda kv: (kv[0][1], kv[0][0])):
            exact = next(p for p in plans if p['draw'] == -1)
            draws = [best_of([p for p in plans if p['draw'] == d and p.get('candidate', 0) < k])
                     for d in range(n)]
            out.append(summarise_pair(f, lay, exact, draws))
        return out
    return dict(doc, draws=n, rows=table(doc['candidates']), rows_first=table(1))


def overlaps(a: Row, b: Row) -> bool:
    """True when the min..max ranges of two ASSEMBLABLE rows overlap (no real winner between them)."""
    return a['min_s'] <= b['max_s'] and b['min_s'] <= a['max_s']


def ranking(rows: list, layout: int) -> list:
    """ASSEMBLABLE rows of one layout sorted by median makespan."""
    ok = [r for r in rows if r['layout'] == layout and r['status'] == 'ASSEMBLABLE']
    return sorted(ok, key=lambda r: r['median_s'])


def pair_table(rows: list) -> list:
    out = ['| layout | formation | status | exact [s] | min | p25 | median | p75 | max | std '
           '| spread (max-min) | infeasible draws | reason |', '|' + '---|' * 13]
    for r in sorted(rows, key=_key):
        out.append(f"| {r['layout']} | {r['formation']} | {r['status']} | {_fmt(r['exact_s'])} "
                   f"| {_fmt(r['min_s'])} | {_fmt(r['p25_s'])} | {_fmt(r['median_s'])} "
                   f"| {_fmt(r['p75_s'])} | {_fmt(r['max_s'])} "
                   f"| {_fmt(r['std_s'])} | {_fmt(r['spread_s'])} | {r['n_infeasible_draws']}/{r['n_draws']} "
                   f"| {r['reason'] or ''} |")
    return out


def compare_table(ref: list, other: list) -> list:
    """Per pair: spread and median of the reference and the other variant, and the change."""
    by = {_key(r): r for r in other}
    out = ['| layout | formation | spread BEFORE [s] | spread AFTER [s] | change [s] | median BEFORE '
           '| median AFTER | infeasible draws BEFORE -> AFTER |', '|' + '---|' * 8]
    for r in sorted(ref, key=_key):
        o = by.get(_key(r))
        if o is None:
            continue
        d = None if r['spread_s'] is None or o['spread_s'] is None else o['spread_s'] - r['spread_s']
        out.append(f"| {r['layout']} | {r['formation']} | {_fmt(r['spread_s'])} | {_fmt(o['spread_s'])} "
                   f"| {'-' if d is None else f'{d:+.1f}'} | {_fmt(r['median_s'])} | {_fmt(o['median_s'])} "
                   f"| {r['n_infeasible_draws']} -> {o['n_infeasible_draws']} |")
    return out


def summary(ref: list, other: list) -> dict:
    """Counts over pairs present and ASSEMBLABLE in both.

    Spread smaller / larger / equal, and the pairs that became infeasible."""
    by = {_key(r): r for r in other}
    counts = {'pairs': 0, 'smaller': 0, 'larger': 0, 'equal': 0}
    newly_infeasible: list[str] = []
    changes = []
    for r in ref:
        o = by.get(_key(r))
        if o is None:
            continue
        if r['status'] == 'ASSEMBLABLE' and o['status'] != 'ASSEMBLABLE':
            newly_infeasible.append(f"{r['formation']}@L{r['layout']}")
        if r['spread_s'] is None or o['spread_s'] is None:
            continue
        counts['pairs'] += 1
        d = round(o['spread_s'] - r['spread_s'], 2)
        changes.append(d)
        counts['smaller' if d < 0 else 'larger' if d > 0 else 'equal'] += 1
    median = None
    if changes:
        c, h = sorted(changes), len(changes) // 2
        median = c[h] if len(c) % 2 else (c[h - 1] + c[h]) / 2
    return dict(counts, newly_infeasible=newly_infeasible, median_change_of_spread_s=median)


def ranking_lines(rows: list, layouts: list) -> list:
    out = []
    for lay in layouts:
        rk = ranking(rows, lay)
        bad = sorted(r['formation'] for r in rows if r['layout'] == lay and r['status'] != 'ASSEMBLABLE')
        txt = ', '.join(f"{i + 1}. {r['formation']} {r['median_s']:.1f} s [{r['min_s']:.1f}-{r['max_s']:.1f}]"
                        for i, r in enumerate(rk))
        tied = [f"{a['formation']}/{b['formation']}" for a, b in pairwise(rk) if overlaps(a, b)]
        infeasible = f'; INFEASIBLE: {", ".join(bad)}' if bad else ''
        out.append(f'- Layout {lay}: {txt or "none assemblable"}' + infeasible)
        if rk and len(rk) > 1 and overlaps(rk[0], rk[1]):
            out.append(f"  - No clear winner: {rk[0]['formation']} and {rk[1]['formation']} overlap "
                       f"within their min-max range. Overlapping neighbours: {', '.join(tied)}.")
        elif tied:
            out.append(f"  - {rk[0]['formation']} is ahead of every other formation's range; overlapping "
                       f"neighbours further down: {', '.join(tied)}.")
    return out


def render(docs: list, paths: list) -> str:
    ref = docs[0]
    lines = ['# Offline spread of the planned assembly time', '',
             f"**Label: {ref['label']}.** Nothing here ran in Gazebo. Generated by "
             '`python3 -m langrobot_formation.experiment.spread_report` from the files listed below.', '',
             '## Method', '',
             "- Planner: `assembly_experiment.OfflinePlanner.plan` (the mission's `find_assembly`), "
             "warehouse, 7 robots, spacing 0.8 m (circle: neighbour distance 0.8 m), "
             "rendezvous from swarm_warehouse.yaml.",
             f"- Noise: every reading = spawn pose + N(0, {ref['sigma_xy_m']} m) in x and y, N(0, "
             f"{ref['sigma_yaw_rad']} rad) in yaw (sim_positioning defaults). {ref['draws']} draws per pair, "
             f"base seed {ref['base_seed']}; the same draw is used for every formation of a layout.",
             '- The raw 2 cm is pessimistic: the mission reads a low-pass filtered fix '
             '(alpha 0.2, stationary std about 0.7 cm; CODE_REVIEW.md finding h).',
             "- 'exact' = plan from the exact spawn poses (the old single 'planned' number).", '']
    lines += ['## Result files', '']
    for d, p in zip(docs, paths, strict=True):
        lines.append(f"- `{p}`: {variant_name(d)}; commit {d['planner_commit'][:10]}, dirty files "
                     f"{len(d.get('git_dirty_files', [])) if 'git_dirty_files' in d else 'not recorded'}, "
                     f"multi_robot_assembly sha256 {d['multi_robot_assembly_sha256'][:12]}, "
                     f"wall {d['wall_s']:.0f} s")
    variants = []
    for d in docs:
        variants.append((variant_name(d), d['rows'], d))
        if d['candidates'] > 1:
            variants.append((variant_name(d, 'rows_first'), d['rows_first'], d))
    lines += ['', '## Spread change against the reference', '',
              f'Reference: {variants[0][0]}. A negative change means a smaller spread. Pairs that are '
              'INFEASIBLE in both have no spread.', '']
    for name, rows, _ in variants[1:]:
        s = summary(variants[0][1], rows)
        lines += [f'### {name}', '',
                  f"Pairs compared: {s['pairs']}; spread smaller in {s['smaller']}, larger in {s['larger']}, "
                  f"equal in {s['equal']}; "
                  f"median change of the spread {_fmt(s['median_change_of_spread_s'])} s; "
                  f"newly infeasible: {', '.join(s['newly_infeasible']) or 'none'}.", '']
        lines += compare_table(variants[0][1], rows) + ['']
    lines += ['## Ranking per layout by median (PLANNED)', '']
    for name, rows, _ in variants:
        lines += [f'### {name}', ''] + ranking_lines(rows, sorted({r['layout'] for r in rows})) + ['']
    lines += ['## Full tables', '']
    for name, rows, _ in variants:
        lines += [f'### {name}', ''] + pair_table(rows) + ['']
    return '\n'.join(lines)


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('files', nargs='+', help='offline_spread_<tag>.json files; the first is the reference')
    ap.add_argument('--out', required=True)
    ap.add_argument('--draws', type=int, default=None, help='use only the first N draws of every file')
    a = ap.parse_args(argv)
    docs = []
    for p in a.files:
        with open(p) as fh:
            d = json.load(fh)
        docs.append(limit_draws(d, a.draws) if a.draws else d)
    with open(a.out, 'w') as fh:
        fh.write(render(docs, [os.path.relpath(p) for p in a.files]) + '\n')
    print(f'wrote {a.out}')


if __name__ == '__main__':
    main()
