"""Trains the network further on pictures with a known depth, on the processor.

    train <run folder> [<run folder> ...] --hours 2.5 --out new_weights.pt

A run of the simulation needs its data set (made at the end of explore --pictures). Pictures of a real robot need the depth that its camera measured
(picture_depth:=true). After every round the network is judged on pictures it does not learn from, and the best state is kept. That number is too good
to be quoted: those pictures come from the same place as the others. The honest one comes from evaluate."""
import argparse
import json
import math
import os
import random
import sys
import time

import cv2
import numpy as np
import yaml

from langrobot_depth3d import convert, dataset, network


def plan(hours_done: float, hours: float, step: int) -> float:
    """Factor of the learning rate: rises during the first 100 steps, then falls along a cosine to 5 %."""
    share = min(1.0, hours_done / hours)
    return min(1.0, (step + 1) / 100) * (0.05 + 0.95 * 0.5 * (1 + math.cos(math.pi * share)))


def sample(e: dataset.Example, size, far_m: float, rng: 'random.Random | None'):
    """Network input and depth of one picture; with rng it is changed at random and mirrored half of the time."""
    rgb = cv2.resize(np.ascontiguousarray(e.rgb()), size, interpolation=cv2.INTER_AREA)
    d = cv2.resize(e.depth(far_m), size, interpolation=cv2.INTER_NEAREST)
    if rng is not None:
        rgb = dataset.vary(rgb, rng)
        if rng.random() < 0.5:
            rgb, d = rgb[:, ::-1], d[:, ::-1]
    return network.prepare(rgb, size), d.copy()


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog='train', description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('runs', nargs='+')
    ap.add_argument('--hours', type=float, required=True)
    ap.add_argument('--out', required=True, help='file for the weights; must not exist')
    ap.add_argument('--start', default='', help='weights to begin with (default: those in the config; "none": the network as it was published)')
    ap.add_argument('--threads', type=int, default=max(1, (os.cpu_count() or 2) // 2))
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--config', default=convert.CONFIG)
    a = ap.parse_args(argv)
    if a.hours <= 0:
        ap.error('--hours: more than 0')
    if os.path.exists(a.out):
        ap.error(f'{a.out} exists already: nothing is overwritten')
    import torch
    net, *_ = convert.settings(a.config)
    with open(a.config) as fh:
        cfg = yaml.safe_load(fh)['training']
    size, start = tuple(net['size']), None if a.start == 'none' else a.start or net['weights']
    rng = random.Random(a.seed)
    torch.manual_seed(a.seed)
    torch.set_num_threads(a.threads)
    sets = [dataset.read(os.path.join(os.path.expanduser(r), 'pictures')) for r in a.runs]
    learn, check = ([e for s in sets for e in s[k]] for k in ('train', 'val'))
    check = check[::max(1, len(check) // cfg['check_pictures'])]
    m = network.load(net['model'], start)
    head = [p for n, p in m.named_parameters() if not n.startswith('backbone')]
    layers = m.backbone.encoder.layer if hasattr(m.backbone, 'encoder') else m.backbone.layer
    last = [p for b in layers[len(layers) - cfg['learn_blocks']:] for p in b.parameters()] + list(m.backbone.layernorm.parameters())
    for p in m.parameters():
        p.requires_grad = False
    for p in head + last:
        p.requires_grad = True
    rates = (cfg['rate_head'], cfg['rate_blocks'])
    opt = torch.optim.AdamW([{'params': q, 'lr': r} for q, r in zip((head, last), rates, strict=True)], weight_decay=cfg['weight_decay'])

    def judge() -> dict:
        m.eval()
        rows = []
        with torch.inference_mode():
            for e in check:
                x, d = sample(e, size, cfg['far_m'], None)
                rows.append(dataset.errors(m(torch.from_numpy(x)[None]).predicted_depth[0].numpy(), d))
        return dataset.mean(rows)

    def loss_of(guess, depth):
        """SILog: the error of the logarithm, half forgiving one that is the same everywhere in the picture."""
        ok = depth > 0.05
        g = torch.log(guess[ok].clamp(min=1e-3)) - torch.log(depth[ok])
        return torch.sqrt((g ** 2).mean() - 0.5 * g.mean() ** 2 + 1e-6)
    t0 = time.monotonic()
    hours = lambda: (time.monotonic() - t0) / 3600      # noqa: E731
    best = judge()
    log = {'runs': a.runs, 'pictures': len(learn), 'check_pictures': len(check), 'seed': a.seed, 'hours': a.hours, 'size': size, 'settings': cfg,
           'start_sha256': network.sha256(start) if start else None, 'commit': convert.commit(), 'torch': torch.__version__, 'rounds': [dict(best, round=0)]}
    print(f'{len(learn)} pictures; before: {best}', flush=True)
    step = number = 0
    while hours() < a.hours:
        number += 1
        rng.shuffle(learn)
        m.train()
        losses = []
        for i in range(0, len(learn) - cfg['batch'] + 1, cfg['batch']):
            for g, r in zip(opt.param_groups, rates, strict=True):
                g['lr'] = r * plan(hours(), a.hours, step)
            x, d = (torch.from_numpy(np.stack(v)) for v in zip(*[sample(e, size, cfg['far_m'], rng) for e in learn[i:i + cfg['batch']]], strict=True))
            if not (d > 0.05).any():
                continue
            loss = loss_of(m(x).predicted_depth, d)
            opt.zero_grad()
            loss.backward()
            torch.nn.utils.clip_grad_norm_(head + last, 1.0)
            opt.step()
            step += 1
            losses.append(loss.item())
            if hours() > a.hours:
                break
        now = judge()
        log['rounds'].append(dict(now, round=number, loss=round(float(np.mean(losses)), 4) if losses else None, minutes=round(60 * hours(), 1)))
        print(log['rounds'][-1], flush=True)
        if now['abs_rel'] < best['abs_rel']:
            best = now
            torch.save(m.state_dict(), a.out + '.part')
            os.replace(a.out + '.part', a.out)           # never half a file, whatever happens
        with open(a.out + '.json', 'w') as fh:
            json.dump(log, fh, indent=1)
    print(f'best: {best}' if os.path.exists(a.out) else 'no round was better than the start: nothing saved')
    return 0


if __name__ == '__main__':
    sys.exit(main())
