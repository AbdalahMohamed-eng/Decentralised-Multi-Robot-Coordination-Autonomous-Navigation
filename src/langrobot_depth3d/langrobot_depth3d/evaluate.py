"""How good is the network on the test pictures of a run, taken from places where no training picture was taken?

    evaluate <run folder> [--weights new_weights.pt] [--list test] --out result.json

Judges single pictures. For the hall that is joined from them see convert, which compares it with the true one."""
import argparse
import json
import os
import sys

import numpy as np

from langrobot_depth3d import convert, dataset, network


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog='evaluate', description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run')
    ap.add_argument('--weights', default='', help='default: those in the config; "none": the network as it was published')
    ap.add_argument('--list', choices=(*dataset.LISTS, 'all'), default='test', help='all: every picture, for a hall the network has never seen')
    ap.add_argument('--every', type=int, default=1, metavar='N')
    ap.add_argument('--far', type=float, default=10.0, help='[m] farther pixels do not count')
    ap.add_argument('--threads', type=int, default=0)
    ap.add_argument('--out', required=True)
    ap.add_argument('--config', default=convert.CONFIG)
    a = ap.parse_args(argv)
    if os.path.exists(a.out):
        ap.error(f'{a.out} exists already: nothing is overwritten')
    net, *_ = convert.settings(a.config)
    weights = None if a.weights == 'none' else a.weights or net['weights']
    lists = dataset.read(os.path.join(os.path.expanduser(a.run), 'pictures'))
    examples = ([e for v in lists.values() for e in v] if a.list == 'all' else lists[a.list])[::a.every]
    if not examples:
        print(f'error: the list {a.list} of this run is empty', file=sys.stderr)
        return 2
    guess, rows, near = network.DepthNetwork(net['model'], weights, net['size'], a.threads), [], []
    for e in examples:
        p, d = guess(e.rgb()), e.depth(a.far)
        rows.append(dataset.errors(p, d))
        k = d > 0.05
        near.append(np.abs(p - d)[k & (d < 3.0)][::50])
    out = dict(dataset.mean(rows), pictures=len(examples), list=a.list, run=a.run, weights_sha256=network.sha256(weights) if weights else None,
               median_error_nearer_than_3_m_m=round(float(np.median(np.concatenate(near))), 3), commit=convert.commit())
    with open(a.out, 'w') as fh:
        json.dump(out, fh, indent=1)
    print(json.dumps(out, indent=1))
    return 0


if __name__ == '__main__':
    sys.exit(main())
