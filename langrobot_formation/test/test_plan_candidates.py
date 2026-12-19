"""Choice between plan candidates (no ROS, no Gazebo); small open hall so the plans are quick."""
import math

from langrobot_formation import formation_catalog as fc
from langrobot_formation import formation_feasibility as ff
from langrobot_formation.assembly_planner import AssemblyPlanner
from langrobot_formation.multi_robot_assembly import schedule_record
from langrobot_formation.planning.candidates import choose, plan_candidates
from langrobot_formation.planning.robust_input import split_sets
from langrobot_formation.prior_map import rasterize


def _report(level, makespan=None):
    return ff.Report(level, None, (0, 0, 0), metrics={'planned_makespan_s': makespan}), []


def test_choice_prefers_feasible_then_short():
    bad, slow, fast = _report(fc.GEOMETRY_VALID), _report(fc.ASSEMBLABLE, 90.0), _report(fc.ASSEMBLABLE, 70.0)
    assert choose([bad, slow, fast]) == 2 and choose([slow, bad]) == 0 and choose([bad, bad]) == 0


def test_split_sets():
    assert split_sets(list(range(20)), 2) == [list(range(10)), list(range(10, 20))]
    assert split_sets([1], 2) == [[1]] and split_sets([1, 2, 3], 1) == [[1, 2, 3]]


def test_parallel_and_sequential_candidates_agree():
    grid = rasterize([], (0.0, 0.0, 14.0, 10.0), 0.05)
    planner, shape = AssemblyPlanner(grid), fc.build('column', {}, robot_count=3)
    sets = [{1: (4.0, 3.0 + e, 0.0), 2: (3.0, 6.0, 1.0), 3: (5.0, 7.5 - e, math.pi)} for e in (0.0, 0.01)]
    args = (shape, (9.0, 5.0, 0.0), grid, planner, sets, 1, None, None, (0.0,))
    a, _ = plan_candidates(*args)
    b, _ = plan_candidates(*args, parallel=False)
    c = a.metrics['candidates']
    assert a.level == fc.ASSEMBLABLE and c == b.metrics['candidates']
    assert a.metrics['planned_makespan_s'] == min(c['makespan_s'])
    assert schedule_record(a.schedule) == schedule_record(b.schedule)
    assert a.schedule.min_separation >= 0.58 - 1e-9          # the reserved distance is never relaxed


def test_spread_tool_keeps_the_same_plan_as_the_mission():
    from langrobot_formation.experiment.assembly_plan_spread import best_of
    plans = [{'assemblable': False, 'planned_makespan_s': None},
             {'assemblable': True, 'planned_makespan_s': 80.0},
             {'assemblable': True, 'planned_makespan_s': 70.0}]
    assert best_of(plans) is plans[2] and best_of(plans[:1]) is plans[0]
