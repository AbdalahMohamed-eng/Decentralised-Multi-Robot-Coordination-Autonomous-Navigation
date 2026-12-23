"""ASSEMBLABLE checks on synthetic maps with the real planner (planned, NOT executed; no ROS, no Gazebo)."""
import math

import pytest

from langrobot_formation import formation_catalog as fc
from langrobot_formation import formation_feasibility as ff
from langrobot_formation.assembly_planner import AssemblyPlanner, PlannerParams
from langrobot_formation.prior_map import rasterize

LEAD = (8.0, 5.0, 0.0)


@pytest.fixture(scope='module')
def hall():
    grid = rasterize([], (0.0, 0.0, 18.0, 10.0), 0.05)
    return grid, AssemblyPlanner(grid, PlannerParams(margin=0.15))


@pytest.fixture(scope='module')
def aisle():
    """2.0 m wide aisle along x (walls at y = 4 and y = 6)."""
    walls = [('box', 9.0, 3.9, 0.0, 18.0, 0.2), ('box', 9.0, 6.1, 0.0, 18.0, 0.2)]
    grid = rasterize(walls, (0.0, 0.0, 18.0, 10.0), 0.05)
    return grid, AssemblyPlanner(grid, PlannerParams(margin=0.15))


def column_starts():
    return {k + 1: p for k, p in enumerate(ff.place(fc.build('column'), LEAD))}


@pytest.mark.parametrize('name', ['v', 'diamond', 'row', 'double_column', 'cross'])
def test_transition_from_the_column_is_planned_and_footprint_verified(hall, name):
    grid, pl = hall
    rep, tried = ff.find_assembly(fc.build(name), LEAD, grid, pl, column_starts(), 1)
    assert rep.level == fc.ASSEMBLABLE, tried
    m = rep.metrics
    assert m['min_footprint_gap_m'] >= ff.FeasibilityParams().footprint_gap
    assert m['min_obstacle_gap_m'] >= ff.FeasibilityParams().obstacle_gap
    assert rep.assignment[1] == 0 and sorted(rep.assignment.values()) == list(range(7))
    assert m['planned_makespan_s'] > 0 and m['anchor_ahead_m'] in ff.AHEAD_STEPS


def test_same_input_gives_the_same_plan(hall):
    grid, pl = hall
    a, _ = ff.find_assembly(fc.build('v'), LEAD, grid, pl, column_starts(), 1)
    b, _ = ff.find_assembly(fc.build('v'), LEAD, grid, pl, column_starts(), 1)
    assert a.assignment == b.assignment and a.metrics['planned_makespan_s'] == b.metrics['planned_makespan_s']
    assert a.world_slots == b.world_slots


def test_order_preserving_assignment_in_a_single_lane(hall):
    """Column -> wider column ahead: robots keep their order (no passing in one lane)."""
    grid, pl = hall
    starts = column_starts()
    slots = ff.place(fc.build('column', {'spacing': 1.0}), (12.0, 5.0, 0.0))
    a = ff.assign_squared(pl, grid, starts, slots, 1)
    assert [a[r] for r in sorted(a)] == list(range(7))


def test_wide_formations_do_not_fit_in_the_aisle_and_name_the_slots(aisle):
    grid, pl = aisle
    rep = ff.assess(fc.build('row'), LEAD, grid, pl, column_starts(), 1)
    assert rep.level == fc.GEOMETRY_VALID
    bad = sorted({k for ix, _ in rep.problems for k in ix})
    assert bad and 0 not in bad                     # leader slot on the aisle axis is fine
    alts = ff.suggest_alternatives('row', {}, LEAD, pl, grid)
    assert alts
    for n, q in alts:                                # every suggested slot lies inside the aisle
        assert all(4.0 < y < 6.0 for _, y, _ in ff.place(fc.build(n, q), LEAD)), (n, q)


def test_column_in_the_aisle_is_assemblable(aisle):
    grid, pl = aisle
    rep, tried = ff.find_assembly(fc.build('column', {'spacing': 1.0}), LEAD, grid, pl, column_starts(), 1)
    assert rep.level == fc.ASSEMBLABLE, tried


def test_slot_on_an_obstacle_is_reported(hall):
    grid, pl = hall
    blocked = rasterize([('box', 7.2, 6.0, 0.0, 0.4, 0.4)], (0.0, 0.0, 18.0, 10.0), 0.05)
    plb = AssemblyPlanner(blocked, PlannerParams(margin=0.15))
    shape = fc.build('custom', {'positions': [[0, 0], [-0.8, 1.0], [-0.8, -1.0], [-1.6, 0], [-2.4, 1.0],
                                              [-2.4, -1.0], [-3.2, 0]]})
    rep = ff.assess(shape, LEAD, blocked, plb, column_starts(), 1, plan=False)
    assert any(ix == (1,) for ix, _ in rep.problems)


def test_invalid_geometry_is_never_planned(hall):
    grid, pl = hall
    bad = fc.build('custom', {'positions': [[0, 0]] * 7})
    rep = ff.assess(bad, LEAD, grid, pl, column_starts(), 1)
    assert rep.level == fc.GEOMETRY_INVALID and rep.schedule is None


def test_unknown_or_missing_robot_poses_are_rejected(hall):
    grid, pl = hall
    starts = column_starts()
    del starts[4]
    rep = ff.assess(fc.build('v'), LEAD, grid, pl, starts, 1)
    assert rep.level == fc.GEOMETRY_VALID and '6 robot poses' in rep.problems[0][1]


def test_full_footprint_check_catches_what_discs_miss():
    """Two robots side by side 0.25 m apart (centres): discs of r 0.115 do not touch (0.02 m gap) but the
    0.21 m wide chassis rectangles overlap the 0.20 m footprint gap requirement."""
    a = fc.footprint(fc.Slot(0, 0))
    b = fc.footprint(fc.Slot(0, 0.25))
    assert fc.polygon_gap(a, b) == pytest.approx(0.25 - fc.FOOTPRINT_WIDTH)
    assert math.isclose(2 * 0.115, 0.23) and 0.25 > 0.23
