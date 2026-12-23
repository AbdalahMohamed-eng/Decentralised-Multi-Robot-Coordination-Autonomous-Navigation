#!/usr/bin/env python3
"""factory_plant.sdf: a large plant, 60 x 40 m, with two production lines, CNC hall, press shop, oven, storage and offices.

    make_factory_plant.py <out_dir>      writes <out_dir>/factory_plant.sdf and <out_dir>/factory_plant/ (meshes, textures)

Same rule as make_factory_real.py, whose parts it uses: below 0.45 m everything drawn fills its contact outline to within 3 cm and nothing is
drawn outside one (test_factory_plant.py). All drawings are merged into one mesh per material (few draw calls for the robots' sensors);
the contact shapes are separate models with names. Fixed seed, nothing is downloaded. SIMULATION ONLY."""
import math
import os
import sys

import numpy as np
from PIL import Image, ImageDraw

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import make_factory_real as R  # noqa: E402

L, W, H = 60.0, 40.0, 8.0                    # [m] hall
LINES = [(4.5, 7.5, 1), (15.2, 12.2, -1)]    # conveyor y, station y, side of the stations
SEGMENTS = [(12.0, 21.0), (23.4, 32.4), (34.8, 43.8)]
RNG = np.random.default_rng(21)


def place(dst, src, x, y, rot=0, scale=1.0, z=0.0):
    """Adds mesh src to dst, turned by rot quarter turns."""
    c, s = [(1, 0), (0, 1), (-1, 0), (0, -1)][rot % 4]
    m = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]], float) * scale
    for mat, faces in src.faces.items():
        dst.faces.setdefault(mat, []).extend((p @ m.T + (x, y, z), uv) for p, uv in faces)


def line_segment(sx, sy, tunnel):
    """Closed roller conveyor with cartons, side rails, a sensor arch and (optional) an inspection tunnel over it."""
    m, hx, hy = R.Mesh(), sx / 2, sy / 2
    m.box('greymachine', (-hx, -hy, 0), (hx, hy, 0.62), 1.0, 'xXyY')
    m.box('hazard', (-hx - 0.0008, -hy - 0.0008, 0.02), (hx + 0.0008, hy + 0.0008, 0.12), 0.4, 'xXyY')
    m.box('darksteel', (-hx, -hy, 0.60), (hx, hy, 0.62), 1.0, 'Z')
    for y in (-hy, hy - 0.06):
        m.box('bluesteel', (-hx, y, 0.62), (hx, y + 0.06, 0.82))
    for x in np.arange(-hx + 0.08, hx, 0.16):
        m.cyl('chrome', (x, -hy + 0.06, 0.735), 0.045, sy - 0.12, 'y', 8, caps=False)
    if tunnel:
        m.box('white', (-1.3, -hy, 0.82), (1.3, hy, 2.05), 1.0, 'xXyYZ')
        m.box('frontcnc', (-1.3, -hy - 0.001, 0.82), (1.3, hy + 0.001, 2.05), 1.0, 'yY', 'yY')
        m.box('darksteel', (-1.302, -0.25, 0.84), (1.302, 0.25, 1.35), 1.0, 'xX')
        m.cyl('greysteel', (0.7, 0.0, 2.05), 0.13, H - 2.6)
    x = -hx + 0.6
    while x < hx - 0.5:
        if not (tunnel and abs(x) < 1.7):
            w, d, h = RNG.uniform(0.18, 0.26), RNG.uniform(0.15, 0.22), RNG.uniform(0.22, 0.38)
            m.box(f'carton{int(RNG.integers(0, 3))}', (x - w, -d, 0.78), (x + w, d, 0.78 + h), 1.0, 'xXyYZ', 'xXyYZ')
        x += RNG.uniform(0.8, 1.5)
    for x in (-hx + 0.3, hx - 0.36):
        for y in (-hy, hy - 0.05):
            m.box('yellowsteel', (x, y, 0.82), (x + 0.05, y + 0.05, 1.5))
        m.box('yellowsteel', (x, -hy, 1.45), (x + 0.05, hy, 1.5))
        m.box('lampgreen', (x, -0.05, 1.5), (x + 0.05, 0.05, 1.6))
    return m


def arm_station(reach):
    """Industrial robot on a closed pedestal (1.6 x 1.6 m); it reaches over the conveyor, above 1 m."""
    m = R.Mesh()
    m.box('greymachine', (-0.8, -0.8, 0), (0.8, 0.8, 0.55))
    m.box('hazard', (-0.8008, -0.8008, 0.38), (0.8008, 0.8008, 0.52), 0.4, 'xXyY')
    m.cyl('darksteel', (0, 0, 0.55), 0.38, 0.14, n=28)
    m.cyl('robotorange', (0, 0, 0.69), 0.30, 0.42, n=28)
    a, b, c = (0, 0, 1.05), (0.10, 0.75 * reach, 2.55), (0.06, 2.85 * reach, 2.0)
    m.beam('robotorange', a, b, 0.30)
    m.cyl('darksteel', (b[0] - 0.24, b[1], b[2]), 0.21, 0.48, 'x', 24)
    m.beam('robotorange', b, c, 0.21)
    m.cyl('darksteel', (c[0] - 0.14, c[1], c[2]), 0.12, 0.28, 'x', 18)
    m.beam('greysteel', c, (c[0], c[1] + 0.12 * reach, 1.42), 0.10)
    m.beam('darksteel', (b[0] + 0.16, b[1], b[2] + 0.12), (c[0] + 0.12, c[1], c[2] + 0.14), 0.035)
    m.box('darksteel', (c[0] - 0.22, c[1] + 0.12 * reach - 0.12, 1.36), (c[0] + 0.22, c[1] + 0.12 * reach + 0.12, 1.42))
    m.box('white', (-0.78, 0.35 * -reach - 0.2, 0.55), (-0.45, 0.35 * -reach + 0.2, 1.75))
    return m


def bench(sx, sy):
    """Assembly island: closed cabinets, work top, tool wall in the middle, screens, small bins, lamps."""
    m, hx, hy = R.Mesh(), sx / 2, sy / 2
    m.box('bluesteel', (-hx, -hy, 0), (hx, hy, 0.82), 1.0, 'xXyY')
    for x in np.arange(-hx + 0.05, hx - 0.52, 0.595):
        for y, f in ((-hy - 0.001, 'y'), (hy + 0.001, 'Y')):
            m.box('greysteel', (x, min(y, 0), 0.10), (x + 0.52, max(y, 0), 0.40), 1.0, f)
            m.box('greysteel', (x, min(y, 0), 0.44), (x + 0.52, max(y, 0), 0.74), 1.0, f)
    m.box('wood', (-hx, -hy, 0.82), (hx, hy, 0.88), 1.2)
    m.box('mesh', (-hx + 0.05, -0.02, 0.88), (hx - 0.05, 0.02, 1.75), 0.4)
    for x in (-hx + 0.05, hx - 0.09):
        m.box('darksteel', (x, -0.03, 0.88), (x + 0.04, 0.03, 2.2))
    m.box('lamp', (-hx + 0.2, -0.10, 2.16), (hx - 0.2, 0.10, 2.20))
    for i, x in enumerate(np.arange(-hx + 0.35, hx - 0.3, 0.55)):
        for s in (-1, 1):
            if (i + s) % 3 == 0:
                m.box('frontpanel', (x - 0.2, s * 0.10 - 0.02, 1.0), (x + 0.2, s * 0.10 + 0.02, 1.32), 1.0, 'yY', 'yY')
            else:
                m.box(('crateblue', 'crategreen')[i % 2], (x - 0.15, s * 0.30 - 0.10, 0.88), (x + 0.15, s * 0.30 + 0.10, 1.02), 1.0, 'xXyYZ', 'xXyY')
    return m


def oven(sx, sy, h):
    """Drying oven / paint line: insulated tunnel with panel joints, doors, fans and ducts to the roof."""
    m, hx, hy = R.Mesh(), sx / 2, sy / 2
    m.box('darksteel', (-hx + 0.01, -hy + 0.01, 0), (hx - 0.01, hy - 0.01, 0.12), 1.0, 'xXyY')
    m.box('white', (-hx, -hy, 0.12), (hx, hy, h), 2.0)
    for x in np.arange(-hx + 1.5, hx, 1.5):
        m.box('greysteel', (x - 0.02, -hy - 0.0015, 0.12), (x + 0.02, hy + 0.0015, h), 1.0, 'yY')
    for x in (-hx, hx):
        m.box('darksteel', (x - 0.0015, -0.9, 0.55), (x + 0.0015, 0.9, 2.1), 1.0, 'xX')
        m.box('hazard', (x - 0.0025, -hy, h - 0.35), (x + 0.0025, hy, h - 0.12), 0.5, 'xX')
    m.box('pipered', (-hx, -hy - 0.0025, h - 0.62), (hx, hy + 0.0025, h - 0.45), 1.0, 'yY')
    for x in (-hx * 0.6, 0.0, hx * 0.6):
        m.box('greymachine', (x - 0.6, -0.6, h), (x + 0.6, 0.6, h + 0.6))
        m.cyl('greysteel', (x, 0, h + 0.6), 0.32, H - h - 0.9, n=24)
    m.box('frontpanel', (hx * 0.3, -hy - 0.003, 0.9), (hx * 0.3 + 0.9, 0, 1.9), 1.0, 'y', 'y')
    return m


def silo(r, h):
    m = R.Mesh()
    m.cyl('chrome', (0, 0, 0), r, h, n=40, caps=True, tile=2.0)
    for z in np.arange(0.6, h, 0.9):
        m.cyl('greysteel', (0, 0, z), r + 0.0015, 0.05, n=40, caps=False)
    m.cyl('chrome', (0, 0, h), r * 0.6, 0.35, n=30)
    m.cyl('pipeblue', (0, 0, h + 0.35), 0.09, H - h - 0.8)
    m.cyl('hazard', (0, 0, 0.02), r + 0.002, 0.30, n=40, caps=False, tile=0.5)
    return m


def forklift():
    """Parked with a loaded pallet on the forks: 1.7 x 1.1 m truck plus 1.2 x 1.0 m container, all closed to the floor."""
    m = R.Mesh()
    m.box('darksteel', (-1.45, -0.55, 0), (0.25, 0.55, 0.32), 1.0, 'xXyY')
    m.box('yellowsteel', (-1.45, -0.55, 0.32), (0.25, 0.55, 0.95))
    m.box('darksteel', (-1.43, -0.50, 0.95), (-0.95, 0.50, 1.25))
    m.box('darksteel', (-0.80, -0.28, 0.95), (-0.40, 0.28, 1.05))
    m.box('darksteel', (-0.88, -0.28, 0.95), (-0.80, 0.28, 1.55))
    for x in (-1.25, 0.05):
        for y in (-0.52, 0.47):
            m.box('darksteel', (x, y, 0.95), (x + 0.05, y + 0.05, 2.15))
    m.box('yellowsteel', (-1.30, -0.55, 2.15), (0.15, 0.55, 2.20))
    m.cyl('lampyellow', (-1.15, 0.0, 2.20), 0.05, 0.12, n=14)
    for y in (-0.36, 0.28):
        m.box('greysteel', (0.17, y, 0.30), (0.25, y + 0.08, 2.75))
    m.box('greysteel', (0.17, -0.36, 2.67), (0.25, 0.36, 2.75))
    m.box('crategrey', (0.25, -0.5, 0), (1.45, 0.5, 0.80), 1.2, 'xXyYZ', 'xXyY')
    return m


def crates(n):
    m = R.Mesh()
    for k in range(n):
        m.box(('crateblue', 'crategreen', 'crategrey')[int(RNG.integers(0, 3))], (-0.6, -0.5, k * 0.76), (0.6, 0.5, k * 0.76 + 0.75), 1.2, 'xXyYZ', 'xXyY')
    m.box('darksteel', (-0.55, -0.45, n * 0.76 - 0.008), (0.55, 0.45, n * 0.76 - 0.005), 1.0, 'Z')
    return m


def cabinets(sx, sy):
    m = R.Mesh()
    m.box('greymachine', (-sx / 2, -sy / 2, 0), (sx / 2, sy / 2, 2.1))
    for x in np.arange(-sx / 2, sx / 2 - 0.1, 0.8):
        m.box('darksteel', (max(x - 0.006, -sx / 2), -sy / 2 - 0.001, 0.05), (x + 0.006, sy / 2 + 0.001, 2.05), 1.0, 'yY')
        m.box('frontpanel', (x + 0.22, -sy / 2 - 0.0015, 1.25), (x + 0.58, sy / 2 + 0.0015, 1.70), 1.0, 'yY', 'yY')
    m.box('greysteel', (-sx / 2, -0.2, 2.1), (sx / 2, 0.2, 2.35))
    return m


def office(sx, sy, h):
    m = R.Mesh()
    m.box('office_long', (-sx / 2, -sy / 2, 0), (sx / 2, sy / 2, h), 1.0, 'yY', 'yY')
    m.box('office_short', (-sx / 2, -sy / 2, 0), (sx / 2, sy / 2, h), 1.0, 'xX', 'xX')
    m.box('darksteel', (-sx / 2, -sy / 2, h), (sx / 2, sy / 2, h + 0.12))
    for x in np.arange(-sx / 2 + 1, sx / 2 - 0.5, 2.0):
        m.box('greysteel', (x, -0.5, h + 0.12), (x + 1.0, 0.5, h + 0.75))
    return m


def rack_long(sx, sy, h, seed):
    """R.rack builds 3 bays; a long rack is two of them end to end."""
    m = R.Mesh()
    for k in (0, 1):
        place(m, R.rack(sx / 2, sy, h, seed + 10 * k), (k - 0.5) * sx / 2, 0)
    return m


def plan():
    """[(name, kind, x, y, rot, contact boxes/cylinders in the own frame [(dx, dy, sx, sy, h) or (dx, dy, r, h)], mesh)]"""
    out = []

    def add(name, x, y, mesh, shapes, rot=0, scale=1.0):
        out.append((name, x, y, rot, scale, shapes, mesh))
    for k, y in enumerate((25.6, 29.0, 32.4, 35.8)):
        add(f'rack_{k + 1}', 19.0, y, rack_long(12.0, 1.1, 4.3, 40 + k), [(0, 0, 12.0, 1.1, 4.3)])
    foot = R.Mesh()
    foot.box('darksteel', (-1.5, -1.5, 0), (1.5, 1.5, 0.19))
    cnc, lathe, press, cell = R.machine('CNC', 'y'), R.machine('LATHE', 'y'), R.machine('PRESS', 'x'), R.machine('CELL', 'x')
    for n, (cy, sy, side) in enumerate(LINES):
        for k, (a, b) in enumerate(SEGMENTS):
            add(f'line_{"AB"[n]}{k + 1}', (a + b) / 2, cy, line_segment(b - a, 0.8, k == 1), [(0, 0, b - a, 0.8, 0.82)] + ([(0, 0, 2.6, 0.8, 2.05)] if k == 1 else []))
            for i, f in enumerate((0.22, 0.78)):
                x = a + f * (b - a)
                if (k + i + n) % 3 == 2:
                    # door of the machine towards the line
                    add(f'machine_{"AB"[n]}{2 * k + i + 1}', x, sy, (cnc, lathe)[(k + n) % 2], [(0, 0, 2, 2, (2.05, 1.75)[(k + n) % 2])], 0 if side > 0 else 2)
                else:
                    add(f'robot_{"AB"[n]}{2 * k + i + 1}', x, sy, arm_station(-side), [(0, 0, 1.6, 1.6, 1.8)])
    for i, x in enumerate((14.5, 19.5, 26.5, 31.5, 38.5)):
        add(f'assembly_{i + 1}', x, 20.2, bench(3.0, 1.0), [(0, 0, 3.0, 1.0, 1.75)])
    n = 0
    for j, y in enumerate((27.0, 31.5, 36.0)):
        for i, x in enumerate((31.0, 35.0, 39.0, 43.0)):
            n += 1
            add(f'cnc_{n}', x, y, (cnc, lathe)[(i + j) % 2], [(0, 0, 2, 2, (2.05, 1.75)[(i + j) % 2])], 0)
    for i, y in enumerate((5.5, 11.0, 16.5)):
        big = R.Mesh()
        place(big, press, 0, 0, 0, 1.5)
        place(big, foot, 0, 0)
        add(f'press_{i + 1}', 53.0, y, big, [(0, 0, 3, 3, 4.4)])
    for i, y in enumerate((8.3, 13.8)):
        add(f'weldingcell_{i + 1}', 57.6, y, cell, [(0, 0, 2, 2, 2.0)])
    add('oven', 52.5, 24.0, oven(10.0, 3.0, 2.9), [(0, 0, 10.0, 3.0, 2.9)])
    for i, y in enumerate((31.0, 34.5, 38.0)):
        add(f'silo_{i + 1}', 57.8, y, silo(1.2, 5.6), [(0, 0, 1.2, 5.6)])
    add('cabinets_1', 50.5, 39.65, cabinets(5.6, 0.7), [(0, 0, 5.6, 0.7, 2.1)])
    add('cabinets_2', 20.0, 0.35, cabinets(6.4, 0.7), [(0, 0, 6.4, 0.7, 2.1)], 2)
    add('cabinets_3', 38.0, 0.35, cabinets(6.4, 0.7), [(0, 0, 6.4, 0.7, 2.1)], 2)
    add('office', 4.0, 37.4, office(8.0, 5.2, 3.2), [(0, 0, 8.0, 5.2, 3.2)])
    lift = [(-0.6, 0, 1.7, 1.1, 2.2), (0.85, 0, 1.2, 1.0, 0.8)]
    for i, (x, y, r) in enumerate(((3.0, 4.0, 1), (49.5, 31.5, 0), (10.0, 31.0, 1))):
        add(f'forklift_{i + 1}', x, y, forklift(), lift, r)
    for i, (x, y, k) in enumerate(((5.6, 3.2, 2), (7.4, 3.2, 1), (5.6, 28.0, 2), (3.4, 28.0, 2), (47.8, 4.5, 2), (47.8, 15.2, 1), (50.0, 35.2, 2), (52.2, 35.2, 1), (10.0, 8.0, 1))):
        add(f'containers_{i + 1}', x, y, crates(k), [(0, 0, 1.2, 1.0, k * 0.76)])
    pil = R.pillar(0.25, H - 0.35)
    for i, x in enumerate((10.0, 22.2, 33.6, 46.0)):
        for j, y in enumerate((17.8, 23.0)):
            add(f'pillar_{2 * i + j + 1}', x, y, pil, [(0, 0, 0.25, H - 0.35)])
    return out


def roof():
    m = R.Mesh()
    z0 = H - 0.45
    for x in np.arange(3.0, L, 6.0):
        m.beam('steelwhite', (x, 0, z0), (x, W, z0), 0.16)
        ys = np.linspace(0, W, 17)
        top = [H + 1.4 - 1.0 * abs(v - W / 2) / (W / 2) for v in ys]
        for i in range(16):
            m.beam('steelwhite', (x, ys[i], top[i]), (x, ys[i + 1], top[i + 1]), 0.16)
            m.beam('steelwhite', (x, ys[i], top[i] if i % 2 else z0), (x, ys[i + 1], z0 if i % 2 else top[i + 1]), 0.09)
        for y in (5.0, 12.5, 20.0, 27.5, 35.0):
            m.cyl('darksteel', (x, y, z0 - 0.6), 0.014, 0.6, n=6, caps=False)
            m.cyl('greysteel', (x, y, z0 - 0.8), 0.13, 0.2, n=16)
            m.cyl('lamp', (x, y, z0 - 0.84), 0.28, 0.04, n=20)
    for y in np.linspace(0.1, W - 0.1, 9):
        z = H + 1.5 - 1.0 * abs(y - W / 2) / (W / 2)
        m.beam('steelwhite', (0, y, z), (L, y, z), 0.10)
    for y in (17.8, 23.0):                                     # crane rails with an overhead crane
        m.beam('yellowsteel', (0.3, y, 6.6), (L - 0.3, y, 6.6), 0.22)
    m.beam('yellowsteel', (28.0, 17.8, 6.85), (28.0, 23.0, 6.85), 0.34)
    m.box('darksteel', (27.6, 20.0, 6.35), (28.4, 20.9, 6.80))
    m.cyl('greysteel', (28.0, 20.45, 4.2), 0.02, 2.15, n=6)
    m.box('yellowsteel', (27.88, 20.33, 3.95), (28.12, 20.57, 4.2))
    for k, mat in enumerate(('pipeblue', 'pipered', 'greysteel')):
        for y in (0.16, W - 0.16):
            m.cyl(mat, (0.05, y, 5.6 + 0.2 * k), 0.07, L - 0.1, 'x', 12)
    for y in (LINES[0][0], LINES[1][0]):                       # cable trays over the lines
        m.box('greysteel', (11.0, y - 0.2, 4.6), (45.0, y + 0.2, 4.68))
        for x in np.arange(12.0, 45.0, 6.0):
            m.cyl('darksteel', (x, y, 4.68), 0.015, z0 - 4.68, n=6, caps=False)
    return m


def floor(items):
    s = 80
    w, h = int(L * s), int(W * s)
    f = np.ones((h, w, 3), np.float32) * np.array((152, 156, 158), np.float32)
    f += (R.noise(h, w, 420, 7) + R.noise(h, w, 80, 4) + R.noise(h, w, 10, 2) + R.RNG.normal(0, 2, (h, w)).astype(np.float32))[..., None]
    lay = Image.new('RGBA', (w, h), (0, 0, 0, 0))
    d = ImageDraw.Draw(lay)
    yellow, white, green, grey = (236, 188, 26, 225), (232, 232, 228, 220), (62, 126, 90, 185), (118, 122, 126, 255)

    def rect(x0, y0, x1, y1, col, width=None):
        d.rectangle((x0 * s, (W - y1) * s, x1 * s, (W - y0) * s), fill=col if width is None else None, outline=None if width is None else col, width=int((width or 0) * s))
    rect(12.2, 0, 47.0, 0.001, grey)
    rect(8.6, 21.4, 47.0, 22.5, green)                          # pedestrian way through the hall
    rect(8.6, 21.32, 47.0, 21.4, white)
    rect(8.6, 22.5, 47.0, 22.58, white)
    for x in np.arange(11, 45, 6.0):
        d.text((x * s, (W - 22.22) * s), 'PEDESTRIANS  >', font=R.font(38), fill=(230, 236, 230, 215))
    for y0, y1 in ((8.95, 10.75), (17.0, 18.9)):               # truck lanes
        for y in (y0, y1):
            rect(9.0, y - 0.05, 48.5, y + 0.05, yellow)
        for x in np.arange(12.5, 47, 8.0):
            q = [(-0.9, -0.1), (0.3, -0.1), (0.3, -0.3), (0.9, 0), (0.3, 0.3), (0.3, 0.1), (-0.9, 0.1)]
            g = 1 if y0 < 12 else -1
            d.polygon([((x + g * a) * s, (W - (y0 + y1) / 2 - b) * s) for a, b in q], fill=white)
    for x in (8.6, 49.2):
        rect(x - 0.05, 0.6, x + 0.05, 34.0, yellow)
    zones = ((1.0, 5.6, 'GOODS IN'), (27.2, 23.9, ''), (12.6, 1.9, 'LINE A'), (12.6, 16.25, 'LINE B'), (13.2, 38.2, 'STORAGE'), (31.0, 38.3, 'CNC HALL'),
             (50.6, 1.6, 'PRESS SHOP'), (50.0, 27.3, 'DRYING OVEN'), (13.0, 18.95, 'ASSEMBLY'))
    for x, y, t in zones:
        d.text((x * s, (W - y - 0.7) * s), t, font=R.font(60), fill=(236, 236, 230, 200))
    for name, x, y, rot, scale, shapes, _ in items:
        for q in shapes[:1] if name.startswith('line') else shapes:
            if len(q) == 4:
                continue
            dx, dy, sx, sy = q[:4]
            if rot % 2:
                dx, dy, sx, sy = -dy, dx, sy, sx
            if rot == 2:
                dx, dy = -dx, -dy
            x0, x1, y0, y1 = x + dx - sx / 2, x + dx + sx / 2, y + dy - sy / 2, y + dy + sy / 2
            if name.startswith(('machine', 'robot', 'press', 'cnc', 'weld', 'oven')):
                m = 0.35
                z = Image.new('RGBA', (int((sx + 2 * m) * s), int((sy + 2 * m) * s)), (0, 0, 0, 0))
                zd = ImageDraw.Draw(z)
                for k in range(-z.size[1], z.size[0], 48):
                    zd.line((k, z.size[1], k + z.size[1], 0), fill=(236, 188, 26, 215), width=17)
                i = int(0.22 * s)
                zd.rectangle((i, i, z.size[0] - i, z.size[1] - i), fill=(0, 0, 0, 0))
                lay.paste(z, (int((x0 - m) * s), int((W - y1 - m) * s)), z)
            elif name.startswith(('rack', 'line', 'containers')):
                rect(x0 - 0.16, y0 - 0.16, x1 + 0.16, y1 + 0.16, yellow, 0.07)
    for _ in range(60):
        x, y, r = R.RNG.uniform(1, 58), R.RNG.uniform(1, 38), R.RNG.uniform(1.2, 4)
        a0 = R.RNG.uniform(0, 360)
        d.arc(((x - r) * s, (W - y - r) * s, (x + r) * s, (W - y + r) * s), a0, a0 + R.RNG.uniform(15, 50), fill=(46, 46, 48, int(R.RNG.integers(25, 60))), width=6)
    p = np.asarray(lay).astype(np.float32)
    al = (p[..., 3] / 255 * np.clip(0.86 + R.noise(h, w, 18, 0.13) + R.noise(h, w, 4, 0.07), 0.15, 1))[..., None]
    f = f * (1 - al) + p[..., :3] * al
    for x in range(6, 60, 6):
        f[:, x * s - 1:x * s + 1] *= 0.72
    for y in range(5, 40, 5):
        f[y * s - 1:y * s + 1] *= 0.72
    return np.clip(f, 0, 255).astype(np.uint8)


def office_side(length, h):
    s = 110
    im = Image.fromarray(R.paint((214, 218, 220), int(h * s), int(length * s), 4, 1.5))
    d = ImageDraw.Draw(im)
    w = im.size[0]
    d.rectangle((0, int(h * s) - 40, w, int(h * s)), fill=(70, 74, 80))
    d.rectangle((0, 0, w, 46), fill=(34, 74, 132))
    d.text((20, 4), 'PRODUCTION OFFICE', font=R.font(32), fill=(245, 245, 245))
    for x in range(40, w - 200, 230):
        d.rectangle((x, 90, x + 200, 215), fill=(120, 158, 182), outline=(60, 64, 70), width=7)
        d.polygon([(x + 20, 208), (x + 80, 97), (x + 110, 97), (x + 50, 208)], fill=(176, 204, 220))
        d.line((x + 100, 90, x + 100, 215), fill=(60, 64, 70), width=5)
    d.rectangle((w - 140, 100, w - 40, int(h * s) - 4), fill=(60, 92, 84), outline=(36, 40, 40), width=6)
    return np.asarray(im)


def main(out):
    base = os.path.join(out, 'factory_plant')
    mdir, tdir = os.path.join(base, 'meshes'), os.path.join(base, 'textures')
    os.makedirs(mdir, exist_ok=True)
    os.makedirs(tdir, exist_ok=True)
    R.WALL_H = H
    items = plan()
    R.textures(tdir, [])
    for f in ('floor', 'wall_south', 'wall_north', 'wall_west', 'wall_east'):
        os.remove(os.path.join(tdir, f + '.jpg'))

    def save(name, img, q=80):
        Image.fromarray(img).save(os.path.join(tdir, f'{name}.jpg'), quality=q)
    save('floor', floor(items), 80)
    save('wall_south', R.wall_texture(L, 1, [(6.0, 'gate'), (29.0, 'door'), (46.5, 'gate')]))
    save('wall_north', R.wall_texture(L, 0, [(11.0, 'door'), (27.5, 'gate'), (46.0, 'door')]))
    save('wall_west', R.wall_texture(W, 2, [(8.0, 'gate'), (14.0, 'gate'), (20.0, 'gate'), (31.5, 'door')]))
    save('wall_east', R.wall_texture(W, 3, [(4.0, 'door'), (18.5, 'gate'), (28.0, 'door')]))
    save('office_long', office_side(8.0, 3.2))
    save('office_short', office_side(5.2, 3.2))
    R.MATERIALS.update(office_long=((0, 0, 0), 0.0, 0.7), office_short=((0, 0, 0), 0.0, 0.7))
    whole, contact = R.Mesh(), []

    def shape(name, x, y, q):
        if len(q) == 4:
            dx, dy, r, h = q
            g = f'<cylinder><radius>{r:.3f}</radius><length>{h:.3f}</length></cylinder>'
        else:
            dx, dy, sx, sy, h = q
            g = f'<box><size>{sx:.3f} {sy:.3f} {h:.3f}</size></box>'
        return f"<collision name='c{{}}'><pose>{dx:.3f} {dy:.3f} {h / 2:.3f} 0 0 0</pose><geometry>{g}</geometry></collision>"
    walls = [('wall_south', L / 2, -0.1, (0, 0, L + 0.4, 0.2, H), 'Y'), ('wall_north', L / 2, W + 0.1, (0, 0, L + 0.4, 0.2, H), 'y'),
             ('wall_west', -0.1, W / 2, (0, 0, 0.2, W, H), 'X'), ('wall_east', L + 0.1, W / 2, (0, 0, 0.2, W, H), 'x')]
    for name, x, y, q, inner in walls:
        m = R.Mesh()
        a, b = (-q[2] / 2, -q[3] / 2, 0), (q[2] / 2, q[3] / 2, H)
        m.box(name, a, b, 1.0, inner, inner)
        m.box('steelwhite', a, b, 1.0, 'xXyYZ'.replace(inner, ''))
        place(whole, m, x, y)
        contact.append((name, x, y, [q]))
    for name, x, y, rot, scale, shapes, mesh in items:
        place(whole, mesh, x, y, rot, scale)
        qs = []
        for q in shapes:
            q = list(q)
            c, s = [(1, 0), (0, 1), (-1, 0), (0, -1)][rot]
            q[0], q[1] = q[0] * c - q[1] * s, q[0] * s + q[1] * c
            if len(q) == 5 and rot % 2:
                q[2], q[3] = q[3], q[2]
            qs.append(tuple(q))
        contact.append((name, x, y, qs))
    whole.quad('floor', [(0, 0, 0.001), (L, 0, 0.001), (L, W, 0.001), (0, W, 0.001)], [(0, 0), (1, 0), (1, 1), (0, 1)])
    place(whole, roof(), 0, 0)
    vis = ''.join(f"\n        <visual name='{mat}'><cast_shadows>{int(mat not in ('lamp', 'floor'))}</cast_shadows><geometry><mesh><uri>factory_plant/meshes/{f}</uri></mesh>"
                  f"</geometry>{R.material_xml(mat).replace('factory_real/', 'factory_plant/')}</visual>" for mat, f in whole.write(mdir, 'plant'))
    models = ''.join(f"    <model name='{n}'><static>1</static><pose>{x:.3f} {y:.3f} 0 0 0 0</pose><link name='link'>"
                     + ''.join(shape(n, x, y, q).format(i) for i, q in enumerate(qs)) + '</link></model>\n' for n, x, y, qs in contact)
    lights = ''.join(f"    <light type='point' name='hall_{i}'><pose>{x} {y} 6.4 0 0 0</pose><cast_shadows>0</cast_shadows><intensity>0.6</intensity><diffuse>1 0.97 0.9 1</diffuse>"
                     '<specular>0.25 0.25 0.25 1</specular><attenuation><range>20</range><constant>0.35</constant><linear>0.06</linear><quadratic>0.01</quadratic></attenuation></light>\n'
                     for i, (x, y) in enumerate([(8, 10), (8, 30), (24, 10), (24, 30), (40, 10), (40, 30), (54, 10), (54, 30)]))
    with open(os.path.join(out, 'factory_plant.sdf'), 'w') as fh:
        fh.write(f"""<?xml version='1.0' encoding='UTF-8'?>
<!-- GENERATED by worlds/make_factory_plant.py. Do not edit by hand. -->
<sdf version='1.7'>
  <world name='langrobot_factory_plant'>
    <physics name='1ms' type='ignored'><max_step_size>0.01</max_step_size><real_time_factor>1</real_time_factor></physics>
    <plugin name='ignition::gazebo::systems::Physics' filename='libignition-gazebo-physics-system.so'/>
    <plugin name='ignition::gazebo::systems::UserCommands' filename='libignition-gazebo-user-commands-system.so'/>
    <plugin name='ignition::gazebo::systems::SceneBroadcaster' filename='libignition-gazebo-scene-broadcaster-system.so'/>
    <plugin name='ignition::gazebo::systems::Imu' filename='ignition-gazebo-imu-system'/>
    <plugin name='ignition::gazebo::systems::Sensors' filename='ignition-gazebo-sensors-system'><render_engine>ogre2</render_engine></plugin>
    <scene><ambient>0.55 0.56 0.58 1</ambient><background>0.70 0.78 0.86 1</background><shadows>1</shadows><grid>0</grid></scene>
    <light type='directional' name='sun'><cast_shadows>1</cast_shadows><pose>0 0 20 0 0 0</pose><diffuse>0.75 0.73 0.68 1</diffuse><specular>0.25 0.25 0.25 1</specular><direction>-0.35 0.3 -0.9</direction></light>
{lights}    <model name='ground_plane'>
      <static>1</static>
      <link name='link'>
        <collision name='collision'><geometry><plane><normal>0 0 1</normal><size>140 140</size></plane></geometry></collision>
        <visual name='outside'><pose>0 0 -0.02 0 0 0</pose><cast_shadows>0</cast_shadows><geometry><plane><normal>0 0 1</normal><size>140 140</size></plane></geometry><material><ambient>0.35 0.37 0.36 1</ambient><diffuse>0.35 0.37 0.36 1</diffuse></material></visual>
      </link>
    </model>
{models}    <model name='plant_looks'>
      <static>1</static>
      <link name='link'>{vis}
      </link>
    </model>
  </world>
</sdf>
""")


if __name__ == '__main__':
    main(sys.argv[1])
