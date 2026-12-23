"""Where the formation starts: the place nearest to the world's usual start where every robot has room. Uses the true map of the world,
like the tool that writes the start layouts; the robots are never told it."""
import math
import os
import sys

from langrobot_cli.config import WORLDS, ConfigError

SRC = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))      # <repository>/src
ROOM_M = (0.6, 0.45, 0.35)    # [m] distance of every robot's centre from anything; the best that some place offers is taken
AHEAD_M = 3.0                 # [m] free in front of the leader, so that the team can set off
GRID_M = 0.5


def _tools():
    src = os.environ.get('LANGROBOT_ROOT', '') and os.path.join(os.environ['LANGROBOT_ROOT'], 'src') or SRC
    pkg = os.path.join(src, 'langrobot_mapscale')
    for p in (os.path.join(pkg, 'langrobot_mapscale'), os.path.join(pkg, 'eval')):
        if p not in sys.path:
            sys.path.insert(0, p)
    import check_worlds
    import layouts
    import worldmap
    return pkg, check_worlds, layouts, worldmap


def find(cfg) -> dict:
    """{'layout': text for the launch argument, 'poses': [...], 'room_m': smallest clearance}. ConfigError if it fits nowhere."""
    import cv2
    import numpy as np
    pkg, check_worlds, layouts, worldmap = _tools()
    world = WORLDS[cfg.world]
    table = layouts.load(os.path.join(pkg, 'config', 'worlds.yaml'))[world.name]
    truth = worldmap.true_map(check_worlds.world_path(world.name, table))
    free = (truth.data == worldmap.FREE).astype(np.uint8)
    dist = cv2.distanceTransform(free, cv2.DIST_L2, 5) * truth.res

    def clear(xs, ys):
        r = np.floor((np.asarray(ys) - truth.origin[1]) / truth.res).astype(int)
        c = np.floor((np.asarray(xs) - truth.origin[0]) / truth.res).astype(int)
        ok = (r >= 0) & (r < dist.shape[0]) & (c >= 0) & (c < dist.shape[1])
        return np.where(ok, dist[np.clip(r, 0, dist.shape[0] - 1), np.clip(c, 0, dist.shape[1] - 1)], 0.0)
    shape = f'formation:{cfg.formation}:{cfg.size_parameter():g}'
    ax, ay, ayaw = world.anchor
    x0, y0, x1, y1 = table['score_box']
    places = [(ax, ay)] + sorted(((x, y) for x in np.arange(x0, x1, GRID_M) for y in np.arange(y0, y1, GRID_M)),
                                 key=lambda p: math.dist(p, (ax, ay)))
    base = np.array(layouts.poses({}, world.name, f'{shape}@0,0,{ayaw:g}', cfg.robots))
    yaw = math.radians(ayaw)
    run = np.arange(0.0, AHEAD_M + 1e-9, 0.1)
    best = {}
    for x, y in places:
        room = float(clear(base[:, 0] + x, base[:, 1] + y).min())
        want = next((m for m in ROOM_M if room >= m), None)
        if want is None or want in best or \
                clear(x + run * math.cos(yaw), y + run * math.sin(yaw)).min() < check_worlds.LANE_CLEARANCE:
            continue
        poses = layouts.poses({}, world.name, f'{shape}@{x:g},{y:g},{ayaw:g}', cfg.robots)
        if any('not reachable' in p or 'outside' in p for p in check_worlds.check_layout(truth, poses)):
            continue
        best[want] = {'layout': f'{shape}@{x:g},{y:g},{ayaw:g}', 'poses': poses, 'room_m': round(room, 2)}
        if want == ROOM_M[0]:
            break
    for want in ROOM_M:
        if want in best:
            return best[want]
    raise ConfigError(f'{cfg.formation} with {cfg.robots} robots {cfg.distance:g} m apart fits nowhere in the {cfg.world}. '
                      'Choose a smaller distance, fewer robots or another formation')


def picture(poses, width: int = 46) -> list:
    """The formation as text lines, seen from above, driving direction to the right."""
    lead = poses[0]
    c, s = math.cos(lead[2]), math.sin(lead[2])
    uv = [((p[0] - lead[0]) * c + (p[1] - lead[1]) * s, -(p[0] - lead[0]) * s + (p[1] - lead[1]) * c) for p in poses]
    us, vs = [u for u, _ in uv], [v for _, v in uv]
    k = min(6.0, (width - 1) / max(0.1, max(us) - min(us)))          # characters per metre; a line is about twice as high as wide
    rows = int(round((max(vs) - min(vs)) * k / 2)) + 1
    grid = [[' '] * (width + 1) for _ in range(rows)]
    for i, (u, v) in enumerate(uv, 1):
        grid[int(round((max(vs) - v) * k / 2))][int(round((u - min(us)) * k))] = str(i)
    return [''.join(r).rstrip() for r in grid]
