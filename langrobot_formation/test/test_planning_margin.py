"""planning_margin: extra distance for the start-delay search only (no ROS, no Gazebo; NOT Gazebo results)."""
from dataclasses import replace

import pytest

from langrobot_formation.assembly_planner import AssemblyPlanner
from langrobot_formation.multi_robot_assembly import MultiParams, assign_slots, plan_paths, schedule
from langrobot_formation.prior_map import column_slots, rasterize

STARTS = {1: (2.0, 2.0, 0.6), 2: (2.0, 8.0, -0.6), 3: (1.5, 5.0, 0.0)}   # routes cross mid-hall


def _plan(p):
    pl = AssemblyPlanner(rasterize([], (0.0, 0.0, 14.0, 10.0), 0.05))
    slots = column_slots((12.0, 5.0, 0.0), 2, 0.8)
    a = assign_slots(pl, STARTS, slots, 1)
    return schedule(STARTS, a, plan_paths(pl, STARTS, a, slots, p), p)


def test_zero_margin_keeps_the_old_threshold():
    p = MultiParams()
    assert p.reserve_distance == p.min_disc_distance


def test_margin_is_kept_by_the_search_and_safety_distance_is_unchanged():
    p0, p1 = MultiParams(), replace(MultiParams(), planning_margin=0.06)
    assert p1.min_disc_distance == p0.min_disc_distance               # the safety check is not loosened
    s0, s1 = _plan(p0), _plan(p1)
    assert s1.min_separation >= p1.reserve_distance
    assert s0.min_separation >= p0.min_disc_distance


@pytest.mark.parametrize('bad', [-0.01, 0.51])
def test_margin_outside_range_is_refused(bad):
    with pytest.raises(ValueError):
        MultiParams(planning_margin=bad)
