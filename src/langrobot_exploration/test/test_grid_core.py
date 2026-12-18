import numpy as np

from langrobot_exploration import grid_core as g


def _room():
    t = np.zeros((60, 60), dtype=np.int8)
    t[0, :] = t[-1, :] = t[:, 0] = t[:, -1] = g.OCC
    return t


def test_raycast_stops_at_wall_and_marks_it():
    t = _room()
    t[:, 40] = g.OCC  # wall at x = 4.0 m
    free, occ = g.raycast_scan(t, 0.1, (2.0, 3.0), max_range=12.0)
    assert free[:, 1].max() < 40            # nothing seen behind the wall
    assert (occ[:, 1] == 40).any()          # wall cells detected


def test_integrate_never_overwrites_occupied_with_free():
    m = g.new_map((5, 5))
    m[2, 2] = g.OCC
    g.integrate_scan(m, np.array([[2, 2], [1, 1]]), np.empty((0, 2), int))
    assert m[2, 2] == g.OCC and m[1, 1] == g.FREE


def test_merge_unknown_yields_and_conflict_is_occupied():
    a = np.array([[g.UNKNOWN, g.FREE, g.FREE]], dtype=np.int8)
    b = np.array([[g.FREE, g.UNKNOWN, g.OCC]], dtype=np.int8)
    assert g.merge_maps(a, b).tolist() == [[g.FREE, g.FREE, g.OCC]]
    assert g.merge_maps(a, b).tolist() == g.merge_maps(b, a).tolist()  # commutative


def test_coverage_counts_only_reachable_truth_cells():
    reach = np.zeros((2, 2), bool); reach[0, :] = True
    m = np.array([[g.FREE, g.UNKNOWN], [g.FREE, g.FREE]], dtype=np.int8)
    assert g.coverage(m, reach) == 0.5


def test_frontier_found_between_known_free_and_unknown():
    m = g.new_map((10, 10))
    m[4:6, 0:5] = g.FREE
    cl = g.frontier_clusters(m, min_size=1)
    assert cl and all(m[rc] == g.FREE for _, rc in cl)


def test_bfs_and_path_respect_walls():
    p = np.ones((5, 5), bool); p[:, 2] = False; p[0, 2] = True  # one gap at the top
    dist, parent = g.bfs_field(p, (4, 0))
    assert dist[4, 4] > 0
    path = g.path_to(parent, (4, 0), (4, 4))
    assert (0, 2) in path


def test_coordination_spreads_targets():
    clusters = [(10, (5, 5)), (10, (5, 6)), (10, (40, 40))]
    d = np.full((50, 50), 5, np.int32)
    fields = {0: d, 1: d}
    spread = g.choose_frontiers([0, 1], clusters, fields, 0.1, coordinate=True, sep_m=3.0)
    assert spread[0] != spread[1]
    same = g.choose_frontiers([0, 1], clusters, fields, 0.1, coordinate=False)
    assert same[0] == same[1]
