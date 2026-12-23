"""True 2D map of a world file at LiDAR height, and the free space reachable from a start point.

Ground truth for SCORING ONLY. Never give these grids to SLAM, exploration or the stop rule.
Handles box and cylinder collisions of static models in the world file; meshes are not read, and
<include>d models only if listed in INCLUDES below. Anything else raises an error so that a map is
never silently incomplete.
"""
import math
import xml.etree.ElementTree as ET

import cv2
import numpy as np

LIDAR_Z = 0.214   # [m] wheel_radius 0.0325 - wheel_offset_z 0.0131 + lidar joint 0.195
FREE, OCC = 0, 100

# Known <include>d models: what the LiDAR plane cuts of each, as (dx, dy, sx, sy) boxes in the
# model frame. The model files themselves are not opened.
INCLUDES = {
    # only a visual mesh and a ground plane; warehouse.sdf gives its walls etc. as depot_collision
    'OpenRobotics/models/Depot': [],
    # parked robot: base mesh and drive wheels at LIDAR_Z, measured on version 1 of the Fuel model
    'MovAi/models/Tugbot': [(0.032, 0.0, 0.452, 0.564)],
}


def _pose(el):
    v = [float(x) for x in (el.findtext('pose') or '0 0 0 0 0 0').split()]
    return v[0], v[1], v[2], v[3], v[4], v[5]


def _compose(a, b):
    c, s = math.cos(a[5]), math.sin(a[5])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2],
            a[3] + b[3], a[4] + b[4], a[5] + b[5])


def shapes(world, z=LIDAR_Z, allow_includes=False):
    """Collisions cut by the horizontal plane at z: ('box', x, y, yaw, sx, sy) / ('cyl', x, y, r)."""
    root = ET.parse(world).getroot()
    out = []
    for inc in root.iter('include'):
        uri = (inc.findtext('uri') or '').strip().rstrip('/')
        boxes = next((b for name, b in INCLUDES.items() if uri.endswith('/' + name)), None)
        if boxes is None:
            if allow_includes:
                continue
            raise ValueError(f'{world}: <include> of {uri} is not a model listed in worldmap.INCLUDES')
        p = _pose(inc)
        for dx, dy, sx, sy in boxes:
            c = _compose(p, (dx, dy, 0.0, 0.0, 0.0, 0.0))
            out.append(('box', c[0], c[1], c[5], sx, sy))
    for model in root.iter('model'):
        m = _pose(model)
        for link in model.findall('link'):
            lk = _compose(m, _pose(link))
            for col in link.findall('collision'):
                p = _compose(lk, _pose(col))
                geo = col.find('geometry')
                if geo.find('plane') is not None:
                    continue
                if geo.find('box') is not None:
                    sx, sy, sz = (float(v) for v in geo.findtext('box/size').split())
                elif geo.find('cylinder') is not None:
                    r = float(geo.findtext('cylinder/radius'))
                    sx, sy, sz = 2 * r, 2 * r, float(geo.findtext('cylinder/length'))
                else:
                    raise ValueError(f'{world}: unsupported geometry in model {model.get("name")}')
                if abs(p[3]) > 1e-3 or abs(p[4]) > 1e-3:
                    raise ValueError(f'{world}: tilted collision in model {model.get("name")}')
                if not p[2] - sz / 2 <= z <= p[2] + sz / 2:
                    continue
                if geo.find('box') is not None:
                    out.append(('box', p[0], p[1], p[5], sx, sy))
                else:
                    out.append(('cyl', p[0], p[1], sx / 2))
    return out


class Grid:
    """data[row, col]; cell (0, 0) has its lower-left corner at origin (world frame)."""

    def __init__(self, data, res, origin):
        self.data, self.res, self.origin = data, res, origin

    def cell(self, x, y):
        return (int(math.floor((y - self.origin[1]) / self.res)),
                int(math.floor((x - self.origin[0]) / self.res)))

    def centres(self):
        rows, cols = self.data.shape
        x = self.origin[0] + (np.arange(cols) + 0.5) * self.res
        y = self.origin[1] + (np.arange(rows) + 0.5) * self.res
        return np.meshgrid(x, y)


def true_map(world, res=0.05, margin=0.5, **kw):
    shp = shapes(world, **kw)
    pts = []
    for s in shp:
        if s[0] == 'cyl':
            hx = hy = s[3]
        else:
            c, sn = abs(math.cos(s[3])), abs(math.sin(s[3]))
            hx, hy = (c * s[4] + sn * s[5]) / 2, (sn * s[4] + c * s[5]) / 2
        pts += [(s[1] - hx, s[2] - hy), (s[1] + hx, s[2] + hy)]
    lo = np.min(pts, axis=0) - margin
    hi = np.max(pts, axis=0) + margin
    cols, rows = (int(math.ceil((hi[i] - lo[i]) / res)) for i in (0, 1))
    g = Grid(np.full((rows, cols), FREE, np.int8), res, (float(lo[0]), float(lo[1])))
    xs, ys = g.centres()
    half = res / 2   # a cell touching a shape is occupied
    for s in shp:
        dx, dy = xs - s[1], ys - s[2]
        if s[0] == 'cyl':
            g.data[np.hypot(dx, dy) <= s[3] + half] = OCC
        else:
            c, sn = math.cos(s[3]), math.sin(s[3])
            u, v = c * dx + sn * dy, -sn * dx + c * dy
            g.data[(np.abs(u) <= s[4] / 2 + half - 1e-9) & (np.abs(v) <= s[5] / 2 + half - 1e-9)] = OCC
    return g


def reachable(truth, start, robot_radius=0.115):
    """Free cells a robot of this radius can reach from start, grown back by the radius.

    A disc check only: it ignores the Ackermann turning radius, so it is an upper bound.
    """
    free = (truth.data == FREE).astype(np.uint8)
    dist = cv2.distanceTransform(free, cv2.DIST_L2, 5) * truth.res
    core = (dist > robot_radius).astype(np.uint8)
    _, labels = cv2.connectedComponents(core, connectivity=4)
    lab = labels[truth.cell(*start)]
    if lab == 0:
        raise ValueError(f'start {start} is not in free space')
    k = 2 * int(math.ceil(robot_radius / truth.res)) + 1
    grown = cv2.dilate((labels == lab).astype(np.uint8),
                       cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k)))
    return (grown > 0) & (free > 0)
