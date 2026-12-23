"""logic.gap_fill (the /map_planning copy, launch argument planning_map, default false)."""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(os.path.dirname(HERE), "langrobot_mapscale"), HERE]
import logic  # noqa: E402

F, U, OCC = 0, -1, 100


def row_gap(k, total=20):
    """One row: free, k unknown cells, free (and unknown rows above and below)."""
    a = np.full((5, total), U, np.int8)
    a[2, :] = F
    a[2, 5:5 + k] = U
    return a


def test_fills_gaps_up_to_3_cells_and_never_more():
    for k in (1, 2, 3):
        out, n = logic.gap_fill(row_gap(k))
        assert n >= k and (out[2, 5:5 + k] == F).all(), k
    out, n = logic.gap_fill(row_gap(4))
    assert (out[2, 5:9] == U).all()                       # a 4-cell gap stays unknown


def test_fills_only_between_free_cells_on_both_sides():
    a = np.full((5, 20), U, np.int8)
    a[2, :8] = F                                          # free on one side only: the run continues to the edge
    out, _ = logic.gap_fill(a)
    assert (out[2, 8:] == U).all()


def test_never_fills_next_to_an_obstacle_and_never_changes_occupied_or_uncertain():
    a = row_gap(3)
    a[1, 6] = OCC                                           # an occupied cell 1 cell from the gap
    a[2, 2] = 50                                          # an uncertain cell
    out, _ = logic.gap_fill(a)
    assert out[1, 6] == OCC and out[2, 2] == 50
    assert (out[2, 5:8] == U).all()                       # within 0.10 m (2 cells) of the obstacle: not filled
    b = row_gap(3)
    b[0, 6] = OCC                                           # 2 cells away: still within the margin
    assert (logic.gap_fill(b)[0][2, 5:8] == U).all()


def test_random_maps_invariants():
    rng = np.random.default_rng(3)
    for _ in range(20):
        a = rng.choice(np.array([F, U, OCC, 40], np.int8), size=(60, 60), p=[0.5, 0.4, 0.05, 0.05])
        out, n = logic.gap_fill(a)
        changed = out != a
        assert n == int(changed.sum())
        assert (a[changed] == U).all() and (out[changed] == F).all()        # only unknown -> free
        occ = np.argwhere(a >= 65)
        for r, c in np.argwhere(changed):
            assert occ.size == 0 or np.max(np.abs(occ - (r, c)), axis=1).min() > logic.PLAN_OCC_MARGIN_CELLS
        # every filled cell lies in a run of <= 3 non-free cells between free cells, in some direction
        free = (a >= 0) & (a < 25)
        for r, c in np.argwhere(changed):
            ok = False
            for dr, dc in ((0, 1), (1, 0), (1, 1), (1, -1)):
                for back in range(0, 3):
                    r0, c0 = r - back * dr, c - back * dc
                    for length in range(back + 1, 4):
                        lo = (r0 - dr, c0 - dc)
                        hi = (r0 + length * dr, c0 + length * dc)
                        inside = all(0 <= v < 60 for v in (*lo, *hi))
                        if inside and free[lo] and free[hi] and \
                                not any(free[r0 + i * dr, c0 + i * dc] for i in range(length)):
                            ok = True
            assert ok, (r, c)


def test_does_nothing_without_unknown_cells():
    a = np.zeros((10, 10), np.int8)
    a[5, :] = OCC
    out, n = logic.gap_fill(a)
    assert n == 0 and (out == a).all()


def test_extract_with_planning_grid_keeps_frontiers_and_gain_from_map():
    """The allocator takes reachability from /map_planning only: same frontiers, same gains, same open unknown; the
    reachable (free_like) area can only grow, never shrink."""
    import alloc
    from test_alloc_los import DATA, XP, grid
    from langrobot_formation.frontiers import OccGrid
    g = grid('n2_warehouse')
    d, (res, ox, oy) = DATA['n2_warehouse_map'], DATA['n2_warehouse_info']
    filled, n = logic.gap_fill(d)
    assert n > 0
    pg = OccGrid.from_msg_data(filled.ravel().tolist(), d.shape[1], d.shape[0], float(res), float(ox), float(oy),
                               XP.free_threshold, XP.occupied_threshold)
    a, b = alloc.extract(g, XP), alloc.extract(g, XP, pg)
    assert [f.rep for f in a.frontiers] == [f.rep for f in b.frontiers]
    assert a.gain_m2 == b.gain_m2 and (a.open_unknown == b.open_unknown).all()
    assert (b.free_like >= a.free_like).all() and b.free_like.sum() > a.free_like.sum()


def test_window_takes_the_same_lattice_cells():
    data = np.arange(20, dtype=np.int8).reshape(4, 5)
    out = logic.window(data, (0.0, 0.0), 0.05, (0.05, 0.10), (3, 3))     # starts at col 1, row 2
    assert (out[:2] == data[2:4, 1:4]).all() and (out[2] == -1).all()


# ---------------------------------------------------------------- clear_no_return
def ray_scan(n=360, inf_at=(), finite=5.0):
    r = np.full(n, finite)
    r[list(inf_at)] = np.inf
    return r


def test_no_return_ray_stops_at_10_m():
    layer, occ = np.zeros((600, 600), bool), np.zeros((600, 600), bool)
    raw = ray_scan(inf_at=[180])                       # angle_min -pi + 180 deg = 0 rad: along +x
    n = logic.clear_no_return(layer, occ, raw, raw, -np.pi, np.pi / 180, (5.0, 15.0, 0.0), (0.0, 0.0))
    assert n == 1
    cols = np.flatnonzero(layer[300])                  # row of y = 15.0
    x_end = (cols.max() + 1) * logic.CANVAS_RES
    assert abs(x_end - (5.0 + logic.NO_RETURN_RANGE)) <= logic.CANVAS_RES + 1e-9
    assert layer.sum() == cols.size                    # one ray, one row


def test_no_return_never_marks_occupied_and_never_passes_through():
    layer, occ = np.zeros((600, 600), bool), np.zeros((600, 600), bool)
    occ[300, 200] = True                               # x = 10.0 .. 10.05 on the ray
    raw = ray_scan(inf_at=[180])
    logic.clear_no_return(layer, occ, raw, raw, -np.pi, np.pi / 180, (5.0, 15.0, 0.0), (0.0, 0.0))
    assert not (layer & occ).any()
    assert layer[300, :200].any() and not layer[300, 200:].any()


def test_no_return_ignores_rays_the_teammate_filter_removed_and_finite_rays():
    layer, occ = np.zeros((600, 600), bool), np.zeros((600, 600), bool)
    raw = ray_scan(inf_at=[10])                        # only ray 10 has no return
    filtered = raw.copy()
    filtered[90] = np.inf                              # removed by the teammate filter: raw is finite there
    n = logic.clear_no_return(layer, occ, raw, filtered, -np.pi, np.pi / 180, (15.0, 15.0, 0.0), (0.0, 0.0))
    assert n == 1                                      # ray 10 only
    ang = -np.pi + 90 * np.pi / 180
    for s in np.arange(0.5, 9.5, 0.5):                 # nothing along the filtered ray
        r = int((15.0 + s * np.sin(ang)) / logic.CANVAS_RES)
        c = int((15.0 + s * np.cos(ang)) / logic.CANVAS_RES)
        assert not layer[r, c]


def test_no_return_clips_at_the_canvas_edge():
    layer, occ = np.zeros((100, 100), bool), np.zeros((100, 100), bool)
    raw = ray_scan(inf_at=[180])
    logic.clear_no_return(layer, occ, raw, raw, -np.pi, np.pi / 180, (2.5, 2.5, 0.0), (0.0, 0.0))
    assert layer[50, 50:].all()


# ---------------------------------------------------------------- growing canvas
def test_grow_canvas_holds_every_crop_and_never_shrinks():
    e1 = [logic.local_extent(200, 100, 0.05, (-5.0, -2.5), (6.0, 8.0, 0.0))]
    b1 = logic.grow_canvas(e1, None)
    b2 = logic.grow_canvas([logic.local_extent(80, 80, 0.05, (-2.0, -2.0), (30.0, -10.0, 1.0))], b1)
    assert b2[0] <= b1[0] and b2[1] >= b1[1] and b2[2] <= b1[2] and b2[3] >= b1[3]
    r0, r1, c0, c1 = b1
    x0, x1, y0, y1 = e1[0]
    rows = np.array([int(y0 / 0.05), int(y1 / 0.05) - 1])
    cols = np.array([int(x0 / 0.05), int(x1 / 0.05) - 1])
    cr = logic.grow_crop(rows, cols, None)            # crop of cells known at the very edge of the local map
    assert r0 <= cr[0] and cr[1] <= r1 and c0 <= cr[2] and cr[3] <= c1


def test_growing_canvas_gives_the_same_map_as_the_old_fixed_canvas():
    """The /map crop of the growing canvas equals the old fixed campaign canvas (-20, -20, 1400 x 1200) cell for
    cell when nothing was clipped (merger.py before and after the change, same lattice)."""
    rng = np.random.default_rng(1)
    locals_ = [(rng.choice(np.array([-1, 0, 100], np.int8), size=(160, 240)), (-4.0, -3.0), (6.0, 8.0, 0.3)),
               (rng.choice(np.array([-1, 0, 100], np.int8), size=(120, 120)), (-3.0, -3.0), (14.0, 2.0, -1.2))]
    old = np.full((1200, 1400), -1, np.int8)
    for data, o, pose in locals_:
        logic.resample_into(old, data, 0.05, o, pose, 0.05, (-20.0, -20.0))
    rr, cc = np.nonzero(old >= 0)
    a0, a1, b0, b1 = logic.grow_crop(rr, cc, None)
    old_map = old[a0:a1, b0:b1]
    old_origin = (-20.0 + b0 * 0.05, -20.0 + a0 * 0.05)
    box = logic.grow_canvas([logic.local_extent(d.shape[1], d.shape[0], 0.05, o, p) for d, o, p in locals_], None)
    R0, R1, C0, C1 = box                                    # noqa: N806
    origin = (round(C0 * 0.05, 6), round(R0 * 0.05, 6))
    new = np.full((R1 - R0, C1 - C0), -1, np.int8)
    for data, o, pose in locals_:
        logic.resample_into(new, data, 0.05, o, pose, 0.05, origin)
    rr, cc = np.nonzero(new >= 0)
    r0, r1, c0, c1 = logic.grow_crop(rr + R0, cc + C0, None)
    new_map = new[r0 - R0:r1 - R0, c0 - C0:c1 - C0]
    assert np.allclose((c0 * 0.05, r0 * 0.05), old_origin)
    assert new_map.shape == old_map.shape and (new_map == old_map).all()


def test_compose2d_map_odom_then_odom_sensor():
    """map -> odom (1, 2, 90 deg) composed with odom -> lidar (1, 0, 180 deg): lidar at (1, 3), yaw -90 deg."""
    x, y, yaw = logic.compose2d((1.0, 2.0, math.pi / 2), (1.0, 0.0, math.pi))
    assert abs(x - 1.0) < 1e-9 and abs(y - 3.0) < 1e-9 and abs(yaw + math.pi / 2) < 1e-9
