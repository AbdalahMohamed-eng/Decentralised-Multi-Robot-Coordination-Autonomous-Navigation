"""Turns the pictures of a run into one coloured 3D cloud of the hall.

    convert <run folder>                    the network looks at the colour pictures (2D -> 3D)
    convert <run folder> --source sensor    the depth that the camera measured (simulation: the exact one), without the network

The cameras stand where the robots believed to be. Writes a new folder <run folder>/hall_3d/<source>_<time>: hall.ply (MeshLab, CloudCompare, Blender),
hall.png, photos.txt (the photos that were used), report.json. When the run comes from the simulation and has a data set, the report also says how far
the cloud is from the true hall.

When the robots kept every photo they took in passing, the smallest set that shows everything is chosen first (choose.py, --photos)."""
import argparse
import dataclasses
import functools
import json
import os
import subprocess
import sys
import time

import cv2
import numpy as np
import yaml
from langrobot_mapscale import camera_noise

from langrobot_depth3d import choose, cloud, dataset, draw, places, recording, upright

PLACES = {'believed': 'as the robots believed', 'true': 'true',
          'sensor': 'corrected with the measured depth', 'model': "corrected with the network's depth"}
CONFIG = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'depth3d.yaml')


def settings(path: str = CONFIG):
    """(network settings with full paths, cloud.Settings, places.Settings by the kind of depth that decides about the places)"""
    with open(path) as fh:
        cfg = yaml.safe_load(fh)
    net = {k: os.path.expanduser(v) if isinstance(v, str) else v for k, v in cfg['network'].items()}
    return net, cloud.Settings(**cfg['cloud']), {
        'sensor': places.Settings(**cfg['places']), 'model': places.Settings(**{**cfg['places'], **cfg['places_model']})}


def predict(shots, network, folder: str, say=print) -> list:
    """The network's distances as files in folder; one that is there already is not computed again. Returns their paths."""
    out, t0, new = [], time.monotonic(), 0
    for i, s in enumerate(shots):
        path = os.path.join(folder, s.name + '.png')
        if not os.path.exists(path):
            recording.write_depth(path, network(s.rgb()))
            new += 1
            if new % 100 == 0:
                left = (len(shots) - i - 1) * (time.monotonic() - t0) / new
                say(f'  {i + 1} of {len(shots)} pictures, about {left / 60:.0f} minutes left')
        out.append(path)
    return out


def true_hall(shots, poses: dict, cam: dict, s: cloud.Settings):
    """The hall as the pictures could show it at best: exact depth, true places. None without them."""
    views = [recording.view(q, None, poses[q.name]) for q in shots if q.name in poses]
    if not views or not all(q.has_depth() for q in shots):
        return None
    return cloud.fuse(cloud.without_far_floor(views, cam, s), np.ones(len(views)), cam, dataclasses.replace(s, min_points=1))


def on_the_map(view: cloud.View, cam: dict, hall: upright.Map) -> np.ndarray:
    return upright.correct(view.depth(), cam, view.pose, hall)


def commit() -> str:
    here = os.path.dirname(os.path.abspath(__file__))
    try:
        out = [subprocess.run(['git', '-C', here, *a], capture_output=True, text=True, check=True).stdout.strip()
               for a in (('rev-parse', 'HEAD'), ('status', '--porcelain'))]
        return out[0] + (' (with uncommitted changes)' if out[1] else '')
    except (OSError, subprocess.CalledProcessError):
        return 'unknown'


def for_few(s: cloud.Settings, pictures: int, path: str = CONFIG) -> cloud.Settings:
    """The settings for measured depth: with few pictures (cloud_few in the config) more points of each one."""
    with open(path) as fh:
        few = dict(yaml.safe_load(fh).get('cloud_few') or {})
    below = few.pop('below_pictures', 0)
    return dataclasses.replace(s, **few) if pictures < below else s


def enough(shots: list, cam: dict, s: cloud.Settings, path: str = CONFIG):
    """(the photos that are enough, the settings of the choice)"""
    with open(path) as fh:
        c = choose.Settings(**(yaml.safe_load(fh).get('choose') or {}))
    return [shots[i] for i in choose.photos([recording.view(q, None) for q in shots], cam, c, s)], c


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog='convert', description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run', help='run folder that holds a folder pictures')
    ap.add_argument('--source', choices=('model', 'sensor'), default='model')
    ap.add_argument('--photos', choices=('auto', 'chosen', 'all'), default='auto',
                    help='chosen: only the smallest set that still shows everything (choose.py; needs the measured depth); auto: chosen with --source sensor '
                         'when the robots kept every photo (picture_rule:=all), else all')
    ap.add_argument('--every', type=int, default=1, metavar='N', help='only every Nth picture (faster, less complete)')
    ap.add_argument('--list', choices=(*dataset.LISTS, 'all'), default='all', help='only the pictures of this list of the data set; test: places from '
                                                                                   'which the network has never seen a picture')
    ap.add_argument('--camera-errors', action='store_true', help='spoil the exact depth of the simulation as a real camera would (camera_noise.py)')
    ap.add_argument('--threads', type=int, default=0, help='processor cores for the network (default: as many as useful)')
    ap.add_argument('--places', choices=('auto', 'sensor', 'model', 'believed', 'true'), default='auto',
                    help='where the cameras stood. believed: as the robots thought; sensor, model: corrected by laying on top of each other what several '
                         'robots saw, with the measured depth or that of the network; auto: sensor when the depth was saved, else model; true: simulation')
    ap.add_argument('--map', default='auto', help="with the network: the 2D map (yaml) that says where things stand (upright.py); auto: collective_map.yaml "
                                                 'of the run when it is there, off: without')
    ap.add_argument('--config', default=CONFIG)
    a = ap.parse_args(argv)
    if a.every < 1:
        ap.error('--every: 1 or more')
    folder = os.path.join(os.path.expanduser(a.run), 'pictures')
    try:
        net, s, moving = settings(a.config)
        cam, shots = recording.read(folder)
        if a.list != 'all':
            wanted = {e.name for e in dataset.read(folder)[a.list]}
            shots = [q for q in shots if q.name in wanted]
        shots, truth = shots[::a.every], recording.true_poses(folder)
        by, hall = a.places, None
        if a.source == 'model' and a.map != 'off':
            file = os.path.join(os.path.expanduser(a.run), 'collective_map.yaml') if a.map == 'auto' else os.path.expanduser(a.map)
            hall = upright.read(file) if a.map != 'auto' or os.path.exists(file) else None
        if by == 'auto' and hall:
            by = 'believed'                          # the map was drawn from the places the robots believed in: they fit together
        if by == 'auto':
            by = 'sensor' if a.source == 'sensor' or any(q.has_depth() for q in shots) else 'model'
        if by == 'model' and a.source == 'sensor':
            raise ValueError('--places model needs --source model')
        if by == 'true':
            shots = [dataclasses.replace(q, pose=truth[q.name]) for q in shots if q.name in truth]
        if not shots:
            raise FileNotFoundError(f'{folder}: no picture' + (' with a true place' if by == 'true' else ''))
        whole = len(shots)
        if 'sensor' in (a.source, by):
            shots = [q for q in shots if q.has_depth()]
            if not shots:
                raise FileNotFoundError(f'{folder}: the depth of the pictures was not saved (picture_depth:=true)')
        exact, noise = shots, camera_noise.Noise() if a.camera_errors else None
        if noise:
            shots = recording.with_camera_errors(shots, cam, noise)
        choice = None
        if a.photos == 'chosen' or a.photos == 'auto' and a.source == 'sensor' and recording.kept_all(folder):
            print(f'choosing from {len(shots)} photos', flush=True)
            if not all(q.has_depth() for q in shots):
                raise FileNotFoundError(f'{folder}: --photos chosen needs the measured depth of every photo')
            shots, choice = enough(shots, cam, for_few(s, 0, a.config), a.config)
            if not shots:
                raise ValueError(f'{folder}: no photo adds {choice.min_gain} pieces of surface that {choice.min_photos} photos show: use --photos all')
        kind = a.source + ('' if a.places == 'auto' else f'_{by}_places') + ('' if a.list == 'all' else f'_{a.list}') + ('_camera_errors' if noise else '')
        out = os.path.join(os.path.expanduser(a.run), 'hall_3d', kind + time.strftime('_%Y%m%d_%H%M%S'))
        os.makedirs(out)
        print(f'{len(shots)} pictures of {len({q.name.split("/")[0] for q in shots})} robots -> {out}', flush=True)
        moving = moving.get(by)
        with open(os.path.join(out, 'photos.txt'), 'w') as fh:
            fh.writelines(q.name + '\n' for q in shots)
        report = {'pictures': len(shots), 'pictures_taken': whole, 'choice': dataclasses.asdict(choice) if choice else None, 'map': a.map if hall else None,
                  'left_out_without_depth': whole - len(exact), 'source': a.source, 'places': PLACES[by], 'list': a.list,
                  'camera_errors': dataclasses.asdict(noise) if noise else None,
                  'settings': dataclasses.asdict(s),
                  'settings_places': dataclasses.asdict(moving) if moving else None, 'commit': commit(),
                  'time': time.strftime('%Y-%m-%dT%H:%M:%S')}
        files = [None] * len(shots)
        if a.source == 'model':
            from langrobot_depth3d import network
            report['weights_sha256'] = network.sha256(net['weights'])
            files = predict(shots, network.DepthNetwork(net['model'], net['weights'], net['size'], a.threads),
                            os.path.join(os.path.dirname(out), 'depth_' + report['weights_sha256'][:12]), lambda t: print(t, flush=True))
            if hall:
                s = dataclasses.replace(for_few(dataclasses.replace(s, align_rounds=0), len(shots), a.config), far_m=s.far_m, low_far_m=0.0)
                report['settings'] = dataclasses.asdict(s)
        else:
            s = for_few(dataclasses.replace(s, align_rounds=0), len(shots), a.config)       # a measured distance needs no correction
            report['settings'] = dataclasses.asdict(s)
        measured = [recording.view(q, None) for q in shots] if by == 'sensor' else None
        seen = [recording.view(q, f) for q, f in zip(shots, files, strict=True)]
        if hall:
            seen = [dataclasses.replace(v, depth=functools.partial(on_the_map, v, cam, hall)) for v in seen]
        p, c, k, at = cloud.hall(seen, cam, s, moving, measured,
                                 lambda t: print(time.strftime('%H:%M:%S ') + t, flush=True))
        cloud.write_ply(os.path.join(out, 'hall.ply'), p, c)
        cv2.imwrite(os.path.join(out, 'hall.png'), draw.from_above(p, c)[:, :, ::-1])
        report.update(points=len(p), factor_of_the_pictures={'16_pct': round(float(np.percentile(k, 16)), 3), '84_pct': round(float(np.percentile(k, 84)), 3)})
        ref = true_hall(exact, truth, cam, for_few(s if a.source == 'model' else settings(a.config)[1], len(exact), a.config))
        if ref:
            report['compared_with_the_true_hall'] = cloud.compare(p, ref[0])
            n = [i for i, q in enumerate(shots) if q.name in truth]
            real, used = [truth[shots[i].name] for i in n], [at[i] for i in n]
            fix, centre = places.common(used, real)
            report['shape_only'] = cloud.compare(places.move(fix, centre, p), ref[0])        # without a shift or turn of the whole hall
            report['camera_places'] = {'believed': places.error([shots[i].pose for i in n], real), 'used': places.error(used, real),
                                       'used_shape_only': places.error([places.move_pose(fix, centre, q) for q in used], real)}
        with open(os.path.join(out, 'report.json'), 'w') as fh:
            json.dump(report, fh, indent=1)
    except (FileNotFoundError, ValueError, ImportError) as e:
        print(f'error: {e}', file=sys.stderr)
        return 2
    told = ('points', 'factor_of_the_pictures', 'compared_with_the_true_hall', 'shape_only', 'camera_places')
    print(json.dumps({q: report[q] for q in told if q in report}, indent=1))
    return 0


if __name__ == '__main__':
    sys.exit(main())
