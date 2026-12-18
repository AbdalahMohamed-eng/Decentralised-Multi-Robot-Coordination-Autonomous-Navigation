#!/usr/bin/env python3
"""Generate the rack-factory worlds of the collaborative-mapping study (tasks 2.2-2.4).

    make_rack_worlds.py        writes rack_{main,tune,var_a,var_b}.sdf, rack_sites.json, rack_overview.png

Spec (approved 2026-12-16): src/ackermann_robot/docs/research/RACK_FACTORY_SPEC.md.
Every layout is checked before it is written; a violated rule stops the script.
"""
import json
import math
import os
import random
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'measure'))
import worldmap as w  # noqa: E402

FACTORY = os.path.expanduser('~/ackermann_ws/src/ackermann_robot/langrobot_bringup/worlds/factory.sdf')
HALL_X, HALL_Y, WALL, HEIGHT, PILLAR_R = 40.0, 28.0, 0.2, 2.5, 0.25
DEPOT = (10.0, 6.0)                       # open area, south-west corner
LEADER_X, COLUMN_Y, SPACING = 8.0, 3.0, 0.8
MIN_GAP = 1.85                            # anything tighter than this must be the narrow aisle

# rectangles are (x0, y0, x1, y1); 'narrow' names the two racks that bound the 1.2 m aisle
LAYOUTS = {
    'rack_main': {
        'racks': [(2.6, 17.5, 14.6, 18.5), (2.4, 20.9, 15.6, 21.9), (4.0, 24.3, 14.0, 25.3),       # NW rows
                  (24.4, 19.0, 25.4, 28), (27.8, 19.5, 28.8, 28),                                  # NE bays
                  (31.2, 18.6, 32.2, 28), (34.6, 19.2, 35.6, 28),
                  (24.5, 2.4, 25.5, 10.4), (27.9, 1.9, 28.9, 10.4),                                # SE rows
                  (31.3, 2.6, 32.3, 10.1), (34.7, 2.4, 35.7, 10.4),
                  (14.4, 2.4, 15.4, 10.6)],                                                        # SW
        'narrow': [(2.4, 8.0, 11.6, 9.0), (2.4, 10.2, 11.6, 11.2)],
        'pillars': [(8.0, 15.0), (18.5, 23.0), (20.0, 7.0), (37.8, 22.0), (31.0, 13.2), (37.85, 5.0)],
    },
    'rack_tune': {                                                    # for tuning only, never scored
        'racks': [(3.0, 19.0, 4.0, 28), (6.4, 19.5, 7.4, 28), (9.8, 18.6, 10.8, 28), (13.2, 19.2, 14.2, 28),
                  (24.6, 17.5, 36.6, 18.5), (24.4, 20.9, 37.6, 21.9), (26.0, 24.3, 36.0, 25.3),
                  (25.0, 9.6, 35.0, 10.6),
                  (12.4, 1.9, 13.4, 10.0), (15.8, 2.4, 16.8, 10.6), (2.4, 8.4, 9.4, 9.4)],
        'narrow': [(25.0, 4.0, 35.0, 5.0), (25.0, 6.2, 35.0, 7.2)],
        'pillars': [(20.0, 22.0), (7.0, 14.0), (31.0, 14.0), (37.85, 7.0)],
    },
    'rack_var_a': {                                                   # re-spaced: 2.8 m working aisles
        'racks': [(3.0, 17.0, 15.2, 18.0), (2.8, 20.8, 13.0, 21.8), (2.8, 24.6, 15.4, 25.6),
                  (25.2, 19.4, 26.2, 28), (28.6, 18.6, 29.6, 28), (32.0, 19.8, 33.0, 28), (35.4, 19.0, 36.4, 28),
                  (24.6, 2.4, 25.6, 10.4), (28.4, 2.0, 29.4, 9.6), (32.2, 2.6, 33.2, 10.4), (36.0, 2.4, 37.0, 10.0),
                  (15.0, 1.9, 16.0, 9.8)],
        'narrow': [(3.0, 8.0, 12.4, 9.0), (3.0, 10.2, 12.4, 11.2)],
        'pillars': [(10.0, 14.0), (20.0, 23.0), (20.0, 5.0), (30.0, 13.5)],
    },
    'rack_var_b': {                                                   # rows rotated 90 degrees
        'racks': [(3.0, 18.0, 4.0, 25.6), (6.4, 18.4, 7.4, 25.6), (9.8, 17.8, 10.8, 25.6), (13.2, 18.2, 14.2, 25.6),
                  (31.0, 16.8, 40, 17.8), (31.5, 20.2, 40, 21.2), (30.5, 23.6, 40, 24.6), (31.0, 27.0, 40, 28),
                  (24.5, 2.4, 33.5, 3.4), (25.0, 5.8, 35.5, 6.8), (24.4, 9.2, 33.0, 10.2),
                  (2.4, 8.4, 9.6, 9.4)],
        'narrow': [(12.4, 1.9, 13.4, 10.0), (14.6, 1.9, 15.6, 10.0)],
        'pillars': [(8.0, 14.0), (20.0, 20.0), (27.0, 13.5), (37.85, 6.0)],
    },
}

OUTER = [(-WALL, -WALL, HALL_X + WALL, 0), (-WALL, HALL_Y, HALL_X + WALL, HALL_Y + WALL),
         (-WALL, 0, 0, HALL_Y), (HALL_X, 0, HALL_X + WALL, HALL_Y)]


def gap(a, b):
    return math.hypot(max(a[0] - b[2], b[0] - a[2], 0), max(a[1] - b[3], b[1] - a[3], 0))


def check(name, lay):
    solids = (lay['racks'] + lay['narrow'] + OUTER
              + [(x - PILLAR_R, y - PILLAR_R, x + PILLAR_R, y + PILLAR_R) for x, y in lay['pillars']])
    for i, a in enumerate(solids):
        for b in solids[i + 1:]:
            g = gap(a, b)
            if 0 < g < MIN_GAP - 1e-6 and not (a in lay['narrow'] and b in lay['narrow']):
                raise SystemExit(f'{name}: unintended {g:.2f} m gap between {a} and {b}')
        if a not in OUTER and gap(a, (0, 0, *DEPOT)) == 0:
            raise SystemExit(f'{name}: {a} is inside the depot')
    n = lay['narrow']
    if abs(gap(*n) - 1.2) > 1e-6:
        raise SystemExit(f'{name}: narrow aisle is {gap(*n):.2f} m, not 1.2 m')


def model(name, x, y, geometry, colour):
    return (f"    <model name='{name}'><static>1</static><pose>{x:.3f} {y:.3f} {HEIGHT / 2:.3f} 0 0 0</pose>"
            f"<link name='l'><collision name='c'><geometry>{geometry}</geometry></collision>"
            f"<visual name='v'><geometry>{geometry}</geometry>"
            f"<material><ambient>{colour}</ambient><diffuse>{colour}</diffuse></material></visual></link></model>\n")


def sdf(name, lay, header):
    out = [header.replace("world name='langrobot_factory'", f"world name='{name}'")]
    boxes = ([(f'wall_{i}', r, '0.8 0.8 0.78 1') for i, r in enumerate(OUTER)]
             + [(f'rack_{i}', r, '0.2 0.35 0.7 1') for i, r in enumerate(lay['racks'] + lay['narrow'])])
    for nm, (x0, y0, x1, y1), colour in boxes:
        geo = f'<box><size>{x1 - x0:.3f} {y1 - y0:.3f} {HEIGHT:.3f}</size></box>'
        out.append(model(nm, (x0 + x1) / 2, (y0 + y1) / 2, geo, colour))
    for i, (x, y) in enumerate(lay['pillars']):
        geo = f'<cylinder><radius>{PILLAR_R}</radius><length>{HEIGHT}</length></cylinder>'
        out.append(model(f'pillar_{i}', x, y, geo, '0.9 0.6 0.1 1'))
    out.append('  </world>\n</sdf>\n')
    return ''.join(out)


def start_poses(n, seed):
    """Column in the depot, leader first; small seeded jitter. The poses are known to the robots."""
    rng = random.Random(f'{n}-{seed}')
    return [[round(LEADER_X - SPACING * i + rng.uniform(-0.05, 0.05), 3),
             round(COLUMN_Y + rng.uniform(-0.05, 0.05), 3),
             round(rng.uniform(-0.05, 0.05), 3)] for i in range(n)]


def inside(g):
    xs, ys = g.centres()
    return (xs > 0) & (xs < HALL_X) & (ys > 0) & (ys < HALL_Y)


def main():
    with open(FACTORY) as fh:
        text = fh.read()
    header = text[:text.index("<model name='wall_south'")].rstrip() + '\n'
    header = header[header.index('<sdf'):]
    header = ("<?xml version='1.0' encoding='ASCII'?>\n"
              '<!-- GENERATED by mapping_dev/worlds/make_rack_worlds.py. Do not edit by hand. -->\n' + header)
    sites = {'hall_m': [HALL_X, HALL_Y], 'depot_m': list(DEPOT), 'column_spacing_m': SPACING,
             'start_poses_x_y_yaw': {str(n): {str(s): start_poses(n, s) for s in range(1, 6)} for n in (1, 2, 4, 7)},
             'layouts': {}}
    tiles = []
    for name, lay in LAYOUTS.items():
        check(name, lay)
        path = os.path.join(HERE, name + '.sdf')
        with open(path, 'w') as fh:
            fh.write(sdf(name, lay, header))
        truth = w.true_map(path)
        reach = w.reachable(truth, (LEADER_X, COLUMN_Y))
        hall = inside(truth)
        free = (truth.data == w.FREE) & hall
        share = float(np.count_nonzero(reach & free) / np.count_nonzero(free))
        if share < 0.995:
            raise SystemExit(f'{name}: only {share:.1%} of the free floor is reachable from the depot')
        sites['layouts'][name] = {'reachable_m2': round(float((reach & hall).sum()) * truth.res ** 2, 1),
                                  'reachable_share': round(share, 4)}
        img = np.full(truth.data.shape, 160, np.uint8)
        img[reach] = 255
        img[truth.data == w.OCC] = 0
        img = cv2.cvtColor(img[::-1], cv2.COLOR_GRAY2BGR)
        for x, y, _ in start_poses(7, 1):
            r, c = truth.cell(x, y)
            cv2.circle(img, (c, truth.data.shape[0] - 1 - r), 4, (0, 0, 220), -1)
        cv2.putText(img, name, (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 130, 0), 2)
        tiles.append(cv2.copyMakeBorder(img, 6, 6, 6, 6, cv2.BORDER_CONSTANT, value=(90, 90, 90)))
    with open(os.path.join(HERE, 'rack_sites.json'), 'w') as fh:
        json.dump(sites, fh, indent=1)
    cv2.imwrite(os.path.join(HERE, 'rack_overview.png'),
                np.vstack([np.hstack(tiles[:2]), np.hstack(tiles[2:])]))
    print(json.dumps(sites['layouts']))


if __name__ == '__main__':
    main()
