#!/usr/bin/env python3
"""OFFLINE layout tool (uses the true map; nothing at runtime): place a langrobot_formation formation in an open area
of a world, for the start layout 'formation' (config/start_layouts.yaml).

    place_formation.py [world] [formation] [n] [key=value ...]   defaults: warehouse circle 7
    key=value: catalogue parameters (e.g. spacing=2.7); heading_deg=<0|90|180|270> keeps only that heading

The slots come from langrobot_formation.formation_catalog.build(formation, robot_count=n) (index 0 = leader slot,
x forward of the leader, y left). Candidates: formation centre on a 0.5 m grid of the world, heading 0 / 90 / 180 /
270 deg. A candidate is kept when every robot starts >= START_MIN_CLEARANCE m from any obstacle and the area ahead of
the formation is open (the leader's lane is clear for DRIVE_OUT_M). Among those, the most open one (largest smallest
start clearance, then the longest free distance ahead) is printed as YAML for start_layouts.yaml, with the
eval/check_worlds.check_layout() report. Lane-separation problems are expected: in a compact formation the robots
behind sit in the lanes of the robots in front (boot_mode scan_limited limits their start-up drive by the scan).
"""
import math
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, '..', 'langrobot_mapscale')]
import check_worlds  # noqa: E402
import layouts  # noqa: E402
import worldmap as w  # noqa: E402  (on the path set by check_worlds)
from langrobot_formation import formation_catalog as fc  # noqa: E402

START_MIN_CLEARANCE = 1.0    # [m] every robot from any obstacle at the start (room to turn out of the formation)
DRIVE_OUT_M = 4.0            # [m] free straight ahead of the leader
GRID_M = 0.5                 # [m] candidate spacing


def world_poses(slots, cx, cy, heading):
    """Map-frame poses of the slots for a formation whose CENTRE (mean of the slots) is at (cx, cy)."""
    sx = np.mean([s.x for s in slots])
    sy = np.mean([s.y for s in slots])
    c, s = math.cos(heading), math.sin(heading)
    out = []
    for q in slots:
        dx, dy = q.x - sx, q.y - sy
        out.append([round(cx + c * dx - s * dy, 3), round(cy + s * dx + c * dy, 3), round(heading + q.yaw, 6)])
    return out


def main():
    world = sys.argv[1] if len(sys.argv) > 1 else 'warehouse'
    name = sys.argv[2] if len(sys.argv) > 2 else 'circle'
    n = int(sys.argv[3]) if len(sys.argv) > 3 else 7
    # optional catalogue parameters, e.g. spacing=2.6
    params = {k: float(v) for k, v in (a.split('=', 1) for a in sys.argv[4:])}
    only = params.pop('heading_deg', None)
    headings = (0.0, math.pi / 2, math.pi, -math.pi / 2) if only is None else (math.radians(only),)
    cfg = layouts.load(os.path.join(HERE, '..', 'config', 'worlds.yaml'))[world]
    truth = w.true_map(check_worlds.world_path(world, cfg))
    shape = fc.build(name, params or None, n)
    free = (truth.data == w.FREE).astype(np.uint8)
    dist = cv2.distanceTransform(free, cv2.DIST_L2, 5) * truth.res
    rows, cols = dist.shape

    def clear(x, y):
        r, c = truth.cell(x, y)
        return float(dist[r, c]) if 0 <= r < rows and 0 <= c < cols else 0.0
    x0, y0, x1, y1 = cfg['score_box']
    best = None
    for cx in np.arange(x0, x1 + 1e-9, GRID_M):
        for cy in np.arange(y0, y1 + 1e-9, GRID_M):
            for heading in headings:
                poses = world_poses(shape.slots, cx, cy, heading)
                worst = min(clear(p[0], p[1]) for p in poses)
                if worst < START_MIN_CLEARANCE:
                    continue
                lx, ly, _ = poses[0]
                ahead = 0.0
                while ahead < 15.0 and clear(lx + (ahead + 0.1) * math.cos(heading),
                                             ly + (ahead + 0.1) * math.sin(heading)) >= check_worlds.LANE_CLEARANCE:
                    ahead += 0.1
                if ahead < DRIVE_OUT_M:
                    continue
                key = (round(worst, 2), round(ahead, 1))
                if best is None or key > best[0]:
                    best = (key, poses, (float(cx), float(cy), heading))
    if best is None:
        print('no placement found')
        return 1
    (worst, ahead), poses, (cx, cy, heading) = best
    print(f'# {name} formation, {n} robots, catalogue defaults {shape.params}')
    print(f'# centre ({cx:.2f}, {cy:.2f}), heading {math.degrees(heading):.0f} deg; smallest start clearance '
          f'{worst:.2f} m; free ahead of the leader {ahead:.1f} m (place_formation.py, true map, offline)')
    print('  formation:')
    for p in poses:
        print(f'    - [{p[0]}, {p[1]}, {p[2]}]')
    problems = check_worlds.check_layout(truth, poses)
    print('# check_layout:', problems or 'no problems')
    return 0


if __name__ == '__main__':
    sys.exit(main())
