"""Leader orders enforced (owner 2026-12-21): goal inside the robot's region, visit orders, compliance monitor.

Evidence: runs rearfix / frontfix / helpers2 (2026-12-21): every frontier was in the robot's own region, but 57-69 %
of the goal spots stood outside it; in helpers2 two regions 97-99 % mapped were never entered, never DONE, and the
mission ran to the time limit. UNVERIFIED IN GAZEBO: these are ROS-free tests.
"""
import importlib.util
import json
import math
import os
import sys
import types
from types import SimpleNamespace

import numpy as np
import pytest

HERE = os.path.dirname(__file__)
sys.path.insert(0, os.path.join(HERE, '..', 'langrobot_mapscale'))
sys.path.insert(0, HERE)
import alloc  # noqa: E402
import sector_division as sd  # noqa: E402
from langrobot_formation.frontiers import OccGrid  # noqa: E402
from test_division_runtime import centre_xy, finished_plan, state_of  # noqa: E402
from test_reliability import room as empty_hall  # noqa: E402


# ------------------------------------------------------------ maps
def room(openings=True):
    """10 x 12 m room at 0.05 m: free inside, walls, a few openings to unknown (frontiers)."""
    data = np.full((200, 240), -1, np.int8)
    data[30:170, 0:150] = 0
    data[29, 0:150] = data[170, 0:150] = 100
    data[30:170, 0] = 100
    if openings:
        data[29, 20:45] = 0
        data[170, 60:90] = 0
        data[29, 100:120] = 0
    g = OccGrid.from_msg_data(data.ravel().tolist(), 240, 200, 0.05, 0.0, 0.0)
    xp = alloc.explore_params()
    return alloc.extract(g, xp), xp


# ------------------------------------------------------------ region mask
def test_region_mask_shrinks_closed_borders_only():
    left = {'u_min': 0.0, 'u_max': 10.0, 'side': 'left', 'v_split': 1.0}
    u = np.array([0.2, 0.6, 9.4, 9.6, 5.0, 5.0, 5.0])
    v = np.array([3.0, 3.0, 3.0, 3.0, 1.4, 1.6, 0.0])
    assert sd.in_region_mask(u, v, left, 0.5).tolist() == [False, True, True, False, False, True, False]
    assert sd.in_region_mask(u, v, left, 0.0).tolist() == [sd.in_region(a, b, left) for a, b in zip(u, v, strict=False)]
    open_right = {'u_min': None, 'u_max': -0.3, 'side': 'right', 'v_split': 1.0}
    assert sd.in_region_mask([-50.0, -0.9, -0.7], [0.0, 0.0, 0.0], open_right, 0.5).tolist() == [True, True, False]


def test_goal_mask_follows_the_working_region():
    plan = finished_plan()
    st = state_of(plan.to_json())
    k = st.working['robot7']
    x, y = centre_xy(plan, st, k)
    m = st.goal_mask('robot7', 0.5)
    assert m(np.array([x]), np.array([y]))[0]
    other = next(j for j in range(st.n) if j != k)
    ox, oy = centre_xy(plan, st, other)
    assert not m(np.array([ox]), np.array([oy]))[0]
    st.working['robot7'] = None
    assert st.goal_mask('robot7') is None


# ------------------------------------------------------------ goal inside the region
def test_rank_without_prefer_is_unchanged():
    fm, xp = room()
    pose = (1.5, 5.0, 0.0)
    a = alloc.rank(fm, pose, [], xp)
    b = alloc.rank(fm, pose, [], xp, prefer=None, outside=set())
    assert a and a == b


def test_rank_puts_the_goal_inside_the_preferred_area():
    fm, xp = room()
    pose = (1.5, 5.0, 0.0)
    free = alloc.rank(fm, pose, [], xp)
    outside = set()
    inside = alloc.rank(fm, pose, [], xp, prefer=lambda xs, ys: np.asarray(ys) < 5.0, outside=outside)
    assert inside.keys() == free.keys()                         # no frontier lost
    for i, (_, goal) in inside.items():
        assert (goal[1] < 5.0) or (i in outside)
    moved = [i for i in free if free[i][1][1] >= 5.0 and i not in outside]
    assert all(inside[i][1][1] < 5.0 for i in moved)


def test_rank_falls_back_outside_and_flags_it():
    fm, xp = room()
    pose = (1.5, 5.0, 0.0)
    free = alloc.rank(fm, pose, [], xp)
    outside = set()
    got = alloc.rank(fm, pose, [], xp, prefer=lambda xs, ys: np.zeros(np.shape(xs), bool), outside=outside)
    assert got == free and outside == set(free)                  # nothing inside: old goal, every one flagged


# ------------------------------------------------------------ visit goal
def test_visit_goal_is_reachable_and_inside():
    fm, xp = room(openings=False)
    pose = (1.5, 5.0, 0.0)
    goal = alloc.visit_goal(fm, pose, [], xp, lambda xs, ys: np.asarray(xs) > 5.0)
    assert goal is not None and goal[0] > 5.0
    assert math.hypot(goal[0] - pose[0], goal[1] - pose[1]) >= xp.min_goal_distance
    assert alloc.visit_goal(fm, pose, [], xp, lambda xs, ys: np.zeros(np.shape(xs), bool)) is None
    assert alloc.visit_goal(fm, pose, [], xp, lambda xs, ys: np.asarray(xs) > 50.0) is None   # outside the map


# ------------------------------------------------------------ compliance monitor
def test_compliance_inside_transit_outside():
    plan = finished_plan()
    st = state_of(plan.to_json())
    k = st.working['robot7']
    other = next(j for j in range(st.n) if j != k)
    pin, pout = (*centre_xy(plan, st, k), 0.0), (*centre_xy(plan, st, other), 0.0)
    assert st.observe({'robot7': pout})['robot7'] == 'transit'      # new order, not arrived yet
    assert st.observe({'robot7': pin})['robot7'] == 'inside'
    assert st.observe({'robot7': pout})['robot7'] == 'outside'      # left its region: counted against it
    st.working['robot7'] = other                                    # the leader re-assigns it
    assert st.observe({'robot7': pin})['robot7'] == 'transit'
    rep = st.compliance_report()['robot7']
    assert (rep['inside'], rep['transit'], rep['outside']) == (1, 2, 1) and rep['pct_in_own_region'] == 50.0


# ------------------------------------------------------------ visit order in the allocator (ROS stubbed)
def load_allocator():
    """scripts/allocator.py with stand-in ROS modules (test only: no node is created). The stand-ins are removed from
    sys.modules again afterwards: left there, a later test's real rclpy.create_node imported the stand-in Node
    (test_record_shutdown failed in the full suite only, 2026-12-21)."""
    stubs = []
    try:
        return _load_allocator(stubs)
    finally:
        for name in stubs:                              # only the stand-ins this call put there
            sys.modules.pop(name, None)


def _load_allocator(stubs):
    def mod(name, **attrs):
        if name not in sys.modules:
            m = types.ModuleType(name)
            m.__dict__.update(attrs)
            sys.modules[name] = m
            stubs.append(name)
        return sys.modules[name]

    class AnyMeta(type):
        def __getattr__(cls, name):                     # enum members such as ReliabilityPolicy.RELIABLE
            return name

    class Any(metaclass=AnyMeta):
        def __init__(self, *a, **k):
            self.__dict__.update(k)
    mod('rclpy', init=lambda *a: None, spin=lambda *a: None)
    mod('rclpy.node', Node=Any)
    mod('rclpy.qos', DurabilityPolicy=Any, QoSProfile=Any, ReliabilityPolicy=Any)
    for pkg, names_ in (('nav_msgs', ['OccupancyGrid']), ('geometry_msgs', ['Point']),
                        ('std_msgs', ['ColorRGBA', 'String']), ('visualization_msgs', ['Marker', 'MarkerArray'])):
        mod(pkg)
        mod(pkg + '.msg', **{n: Any for n in names_})
    spec = importlib.util.spec_from_file_location('allocator_under_test',
                                                  os.path.join(HERE, '..', 'scripts', 'allocator.py'))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def hall(plan, st):
    """An all-free hall around every region box (walls on the rim), in the world frame."""
    xs, ys = [], []
    for k in range(st.n):
        u0, u1, v0, v1 = st.box(k)
        for u in (u0, u1):
            for v in (v0, v1):
                x, y = plan.div.frame.xy(u, v)
                xs.append(x)
                ys.append(y)
    res, x0, y0 = 0.1, min(xs) - 1.0, min(ys) - 1.0
    w, h = int((max(xs) + 1.0 - x0) / res), int((max(ys) + 1.0 - y0) / res)
    data = np.zeros((h, w), np.int8)
    data[0, :] = data[-1, :] = data[:, 0] = data[:, -1] = 100
    g = OccGrid.from_msg_data(data.ravel().tolist(), w, h, res, x0, y0)
    return alloc.extract(g, alloc.explore_params())


def fake_allocator(st, poses):
    sent, notes = [], []
    return SimpleNamespace(
        sectors=st, poses=poses, xp=alloc.explore_params(), registry=alloc.ClaimRegistry(radius=1.5),
        blacklist=alloc.GoalAreaBlacklist(list(poses)), counts={'visit_grants': 0, 'grants_refused_by_registry': 0},
        assign_pub=SimpleNamespace(publish=lambda m: sent.append(m)), note=lambda **kw: notes.append(kw),
        visit_ids={}, visit_tries={}, div_visit_tries=sd.DEFAULT_VISIT_TRIES,
        div_goal_margin_m=sd.DEFAULT_GOAL_REGION_MARGIN_M), sent, notes


@pytest.fixture(scope='module')
def allocator_mod():
    return load_allocator()


def test_visit_order_sends_the_robot_inside_its_unvisited_region(allocator_mod):
    plan = finished_plan()
    st = state_of(plan.to_json())
    st.div_json['startup'] = False
    k = st.working['robot7']
    other = next(j for j in range(st.n) if j != k and j not in (st.working.get('robot6'),))
    poses = {'robot7': (*centre_xy(plan, st, other), 0.0)}         # parked in another region
    fm = hall(plan, st)
    me, sent, notes = fake_allocator(st, poses)
    reach = {}
    left = allocator_mod.Allocator.dispatch_visits(me, ['robot7'], {'robot7': {}}, fm, 0.0, reach)
    assert left == [] and reach[k] is True and me.visit_tries[k] == 1
    goal = notes[0]['goal']
    u, v = st.frame.uv(goal[0], goal[1])
    assert sd.in_region_mask([u], [v], st.region(k), sd.DEFAULT_GOAL_REGION_MARGIN_M)[0]
    assert notes[0]['event'] == 'visit_grant' and notes[0]['kind'] == 'visit'
    # the claim is active: the region keeps counting as having work on later ticks
    reach2 = {}
    allocator_mod.Allocator.dispatch_visits(me, [], {}, fm, 1.0, reach2)
    assert reach2 == {k: True}


def test_no_visit_with_candidates_visited_done_or_out_of_tries(allocator_mod):
    plan = finished_plan()
    st = state_of(plan.to_json())
    st.div_json['startup'] = False
    k = st.working['robot7']
    other = next(j for j in range(st.n) if j != k)
    poses = {'robot7': (*centre_xy(plan, st, other), 0.0)}
    fm = hall(plan, st)
    for change in ('cands', 'visited', 'done', 'tries', 'startup', 'inside'):
        me, _, notes = fake_allocator(st, poses)
        cands = {'robot7': {}}
        if change == 'cands':
            cands = {'robot7': {0: (1.0, (0.0, 0.0, 0.0))}}
        elif change == 'visited':
            st.visited.add(k)
        elif change == 'done':
            st.done.add(k)
        elif change == 'tries':
            me.visit_tries[k] = sd.DEFAULT_VISIT_TRIES
        elif change == 'startup':
            st.div_json['startup'] = True
        elif change == 'inside':                                    # arrived, not yet marked visited
            me.poses = {'robot7': (*centre_xy(plan, st, k), 0.0)}
        left = allocator_mod.Allocator.dispatch_visits(me, ['robot7'], cands, fm, 0.0, {})
        assert left == ['robot7'] and not notes, change
        st.visited.discard(k)
        st.done.discard(k)
        st.div_json['startup'] = False


# ------------------------------------------------------------ owner 2026-12-21 evening: one helper, the rest park
def leader_state(plan, **kw):
    st = sd.DivisionState([f'robot{i}' for i in range(1, 8)], 1, help_mode='leader', **kw)
    assert st.set_division(plan.to_json())
    return st


def centres(plan, st):
    return {r: (*centre_xy(plan, st, k), 0.0) for r, k in st.working.items()}


def test_leader_mode_one_helper_nearest_the_leader_rest_park():
    plan = finished_plan()
    st = leader_state(plan)
    leader = st.div_json['leader']
    job = st.leader_job()
    assert st.working[leader] in job and len(job) == 2
    poses = centres(plan, st)
    others = [r for r in st.working if r != leader]
    finished = others[:3]
    for r in finished:
        st.done.add(st.working[r])
    before = dict(st.working)
    lx, ly = poses[leader][:2]
    nearest = min(finished, key=lambda r: (math.hypot(poses[r][0] - lx, poses[r][1] - ly), r))
    out = st.update({}, poses, {k: 30.0 for k in range(st.n)})
    moved = [e for e in out if e.get('robot')]
    assert [e['robot'] for e in moved] == [nearest] and moved[0]['helper'] is True
    free_side = next(k for k in job if k != before[leader])
    assert st.working[nearest] == free_side                         # the job region nobody works in
    for r in finished:
        if r != nearest:
            assert st.working[r] == before[r]                       # parked in its own (done) region
    for r in others[3:]:
        assert st.working[r] == before[r]                           # still working its own region
    # a later finisher never becomes a second helper
    late = others[3]
    st.done.add(st.working[late])
    out = st.update({}, poses, {k: 30.0 for k in range(st.n)})
    assert not [e for e in out if e.get('robot')] and st.leader_helper == nearest
    assert st.working[late] == before[late]


def test_leader_takes_the_free_side_after_its_region():
    plan = finished_plan()
    st = leader_state(plan)
    leader = st.div_json['leader']
    own = st.working[leader]
    st.done.add(own)
    out = st.update({}, centres(plan, st), {k: 30.0 for k in range(st.n)})
    free_side = next(k for k in st.leader_job() if k != own)
    assert st.working[leader] == free_side
    assert [e['robot'] for e in out if e.get('robot')] == [leader]


def test_no_helper_when_the_leaders_job_is_done():
    """No helper is chosen once the leader's job is done; since 2026-12-21 night the leader itself goes on to help
    an unfinished region, and nobody else moves."""
    plan = finished_plan()
    st = leader_state(plan)
    leader = st.div_json['leader']
    st.done.update(st.leader_job())
    r = next(r for r in st.working if r != leader)
    st.done.add(st.working[r])
    before = dict(st.working)
    out = st.update({}, centres(plan, st), {k: 30.0 for k in range(st.n)})
    moved = [e for e in out if e.get('robot')]
    assert [e['robot'] for e in moved] == [leader] and moved[0]['leader_helps'] and st.leader_helper is None
    assert all(st.working[x] == before[x] for x in st.working if x != leader)


def test_stalled_region_robot_stays_in_leader_mode():
    plan = finished_plan()
    st = leader_state(plan, stall_ticks=5, done_after_stalls=0)
    r = next(r for r in st.working if r != st.div_json['leader'])
    k = st.working[r]
    full = {j: 0.9 * st.box_area(j) for j in range(st.n)}
    out = st.update({k: False}, {}, full)
    assert any(e.get('stalled') == k for e in out) and st.working[r] == k


def test_visited_region_that_stalls_twice_is_done():
    plan = finished_plan()
    st = leader_state(plan, stall_ticks=2, done_after_stalls=2)
    r = next(r for r in st.working if r != st.div_json['leader'])
    k = st.working[r]
    pose = {r: (*centre_xy(plan, st, k), 0.0)}
    full = {j: 0.9 * st.box_area(j) for j in range(st.n)}          # too much unknown for the owner rule
    st.update({k: False}, pose, full)                               # stall 1 (visited: the robot is inside)
    assert k in st.stalled and k not in st.done
    st.update({k: False}, pose, full)                               # n7_helper1: DONE here, 1 s after the stall
    assert k in st.stalled and k not in st.done                     # now: not while it is stalled
    for _ in range(3):
        st.update({}, pose, full)                                   # reopens
    assert k not in st.stalled
    st.update({k: False}, pose, full)                               # nothing reachable again
    assert k in st.done and st.done_by[k] == 'no_reachable_inside'


def test_unvisited_region_never_done_by_stalls():
    plan = finished_plan()
    st = leader_state(plan, stall_ticks=1, done_after_stalls=2)
    r = next(r for r in st.working if r != st.div_json['leader'])
    k = st.working[r]
    full = {j: 0.9 * st.box_area(j) for j in range(st.n)}
    for _ in range(10):
        st.update({k: False}, {}, full)                             # no pose: never inside
    assert k not in st.done


def test_make_way_stays_inside_the_blockers_region():
    plan = finished_plan()
    st = leader_state(plan)
    for blocker in st.working:
        k = st.working[blocker]
        bx = centre_xy(plan, st, k)
        u0, u1, v0, v1 = st.box(k)
        near_edge = st.frame.xy(u1 - 0.6, 0.5 * (v0 + v1))         # blocker near the front edge of its region
        for start in (bx, near_edge):
            t = sd.make_way_target(st, blocker, start, (start[0] - 1.0, start[1]), (start[0] + 5.0, start[1]),
                                   3.0, keep_in_region=True)
            u, v = st.frame.uv(t[0], t[1])
            assert sd.in_region_mask([u], [v], st.region(k), sd.DEFAULT_GOAL_REGION_MARGIN_M - 1e-6)[0], blocker
            su, sv = st.frame.uv(*start)
            assert math.hypot(u - su, v - sv) > 0.5                 # it still moves aside


def test_bad_leader_mode_parameters_refused():
    with pytest.raises(ValueError):
        sd.DivisionState(['robot1'], 1, help_mode='nearest')
    with pytest.raises(ValueError):
        sd.DivisionState(['robot1'], 1, done_after_stalls=-1)


def test_measure_step_cancelled_when_the_run_ended(allocator_mod):
    """n7_helper1: the leader kept driving its last measurement step after the division and stuck on a pillar."""
    sent, notes = [], []
    reg = alloc.ClaimRegistry(radius=1.5)
    claim = reg.grant('robot1', (17.8, 0.0), (17.8, 0.0, 0.0), 0.0, exclusive=False)
    reg.grant('robot2', (3.0, 3.0), (3.0, 3.0, 0.0), 0.0)
    me = SimpleNamespace(registry=reg, measure_ids={claim.ident: 2}, counts={},
                         assign_pub=SimpleNamespace(publish=lambda m: sent.append(m)),
                         note=lambda **kw: notes.append(kw))
    allocator_mod.Allocator.cancel_finished_measure(me, {'measuring': ['robot1']})
    assert not sent and 'robot1' in reg.claims                       # still on its run: nothing happens
    allocator_mod.Allocator.cancel_finished_measure(me, {'measuring': []})
    assert len(sent) == 1 and 'robot1' not in reg.claims and 'robot2' in reg.claims   # a frontier goal is kept
    assert me.counts['measure_cancelled'] == 1 and notes[0]['event'] == 'measure_cancel'


# ------------------------------------------------------------ owner 2026-12-21 night: fully scanned, leader helps
def test_rank_looks_further_from_inside_before_giving_up():
    import dataclasses
    fm, xp = room()
    xp = dataclasses.replace(xp, view_distance=2.0)                   # short view: nothing inside sees the frontiers
    pose = (3.0, 6.0, 0.0)
    pref = lambda xs, ys: np.asarray(ys) > 5.0                       # noqa: E731
    low = {i for i, f in enumerate(fm.frontiers) if f.centroid[1] < 3.0}   # > 2 m from every preferred cell
    out_near = set()
    near = alloc.rank(fm, pose, [], xp, prefer=pref, outside=out_near)
    assert low and low & set(near) <= out_near                        # they fall back outside
    out_far = set()
    far = alloc.rank(fm, pose, [], xp, prefer=pref, outside=out_far, prefer_view=8.0)
    inside = [i for i in low if i in far and i not in out_far]
    assert inside and all(far[i][1][1] > 5.0 for i in inside)         # seen from inside, farther away


def test_fully_scanned_needs_no_frontier_left():
    plan = finished_plan()
    st = leader_state(plan, stall_ticks=50, done_after_stalls=0)
    r = next(r for r in st.working if r != st.div_json['leader'])
    k = st.working[r]
    pose = {r: (*centre_xy(plan, st, k), 0.0)}
    little = {j: 0.01 * st.box_area(j) for j in range(st.n)}          # the old rule would close it at once
    st.update({k: False}, pose, little, frontier_m={k: 2.5})
    assert k not in st.done                                           # 2.5 m of frontier left: not fully scanned
    st.update({k: False}, pose, little, frontier_m={k: 0.0})
    assert k in st.done and st.done_by[k] == 'fully_scanned'


def test_old_rule_without_frontier_lengths():
    plan = finished_plan()
    st = leader_state(plan, stall_ticks=50, done_after_stalls=0)
    r = next(r for r in st.working if r != st.div_json['leader'])
    k = st.working[r]
    pose = {r: (*centre_xy(plan, st, k), 0.0)}
    st.update({k: False}, pose, {j: 0.01 * st.box_area(j) for j in range(st.n)})
    assert k in st.done and st.done_by[k] == 'owner_rule'


def test_closed_region_records_the_frontier_it_could_not_scan():
    plan = finished_plan()
    st = leader_state(plan, stall_ticks=1, done_after_stalls=2)
    r = next(r for r in st.working if r != st.div_json['leader'])
    k = st.working[r]
    pose = {r: (*centre_xy(plan, st, k), 0.0)}
    big = {j: 0.5 * st.box_area(j) for j in range(st.n)}
    for _ in range(6):
        st.update({k: False}, pose, big, frontier_m={k: 3.2})
    assert st.done_by.get(k) == 'no_reachable_inside' and st.frontier_left[k] == 3.2


CLOSED_CASES = [(0.7, 'no_reachable_inside'), (0.0, 'fully_scanned')]


@pytest.mark.parametrize('left_m, closed_by', CLOSED_CASES)
def test_no_frontier_is_offered_in_a_closed_region(left_m, closed_by):
    """Run n7_final_r3 (2026-12-21): 'band 3, right' was closed at 178 s, parked robot3 got a goal in it at 270 s and
    the mission ran into the time limit (completion needs 30 quiet ticks)."""
    plan = finished_plan()
    st = leader_state(plan, stall_ticks=1, done_after_stalls=2)
    r = next(r for r in st.working if r != st.div_json['leader'])
    k = st.working[r]
    xy = centre_xy(plan, st, k)
    offer = ([xy], [28.9], {0: (1.0, (*xy, 0.0))}, [0], 2.0)        # centroids, gains, ranked, ok, min_gain
    reach = {}
    assert st.filter(r, *offer, reach) == [0] and reach == {k: True}    # open: offered, and it is work left
    big = {j: 0.5 * st.box_area(j) for j in range(st.n)}
    for _ in range(6):
        st.update({k: False}, {r: (*xy, 0.0)}, big, frontier_m={k: left_m})
    assert st.done_by.get(k) == closed_by and st.working[r] == k        # closed, its robot is parked in it
    assert st.filter(r, *offer, {}) == []


def test_leader_helps_the_unfinished_region_with_most_frontier_after_its_job():
    plan = finished_plan()
    st = leader_state(plan)
    leader = st.div_json['leader']
    st.done.update(st.leader_job())
    others = [k for k in range(st.n) if k not in st.leader_job()]
    st.done.update(others[2:])                                        # two regions still unfinished
    fr = {k: 0.0 for k in range(st.n)}
    fr[others[0]], fr[others[1]] = 1.5, 6.0
    before = dict(st.working)
    out = st.update({}, centres(plan, st), {k: 1.0 for k in range(st.n)}, frontier_m=fr)
    moved = [e for e in out if e.get('robot')]
    assert [e['robot'] for e in moved] == [leader] and moved[0]['leader_helps'] is True
    assert st.working[leader] == others[1]                            # the most frontier left
    assert all(st.working[r] == before[r] for r in st.working if r != leader)   # nobody else moves


def test_bad_done_rule_refused():
    with pytest.raises(ValueError):
        sd.DivisionState(['robot1'], 1, done_rule='area')


# ------------------------------------------------------------ the collective map and the verdict
def fake_run(tmp_path, regions_done, stop='COMPLETED', coverage=99.2, outside=0, switches=()):
    import json as js
    run = tmp_path / 'run'
    (run / 'maps').mkdir(parents=True)
    names = ['band 1, left', 'band 1, right']
    (run / 'allocation.jsonl').write_text(js.dumps({'event': 'division', 'regions': {n: 'robot1' for n in names},
                                                    'edges': [None, 1.0, None], 'v_split': 0.0, 't': 60}) + '\n')
    (run / 'allocator.json').write_text(js.dumps({'regions_done': regions_done, 'goals_inside_region': 9,
                                                  'goals_outside_region': outside,
                                                  'sector_switches': list(switches)}))
    (run / 'metrics.json').write_text(js.dumps({'stop_condition': stop, 'time_start_to_stop_sim_s': 200.0,
                                                'coverage_pct': coverage, 'free_iou': 0.96,
                                                'run_failed_collision': False}))
    (run / 'tf_lag.txt').write_text('max lag 0.1 s; pass (every robot max < 0.5 s): True\n')
    (run / 'meta.txt').write_text('run\n')
    (run / 'maps' / 'map.pgm').write_bytes(b'P5\n1 1\n255\n\x00')
    (run / 'maps' / 'map.yaml').write_text('image: map.pgm\n')
    return str(run)


def final_map_mod():
    spec = importlib.util.spec_from_file_location('final_map', os.path.join(HERE, '..', 'eval', 'final_map.py'))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def test_part_done_when_every_check_passes(tmp_path):
    fmod = final_map_mod()
    run = fake_run(tmp_path, [{'region': 0, 'name': 'band 1, left', 'done_by': 'fully_scanned'},
                              {'region': 1, 'name': 'band 1, right', 'done_by': 'no_reachable_inside',
                               'frontier_left_m': 0.4}],
                   switches=[{'robot': 'robot7', 'helper': True, 'why': 'helps the leader'}])
    assert fmod.main(run) == 0
    assert os.path.exists(os.path.join(run, 'collective_map.pgm'))
    assert 'collective_map.pgm' in open(os.path.join(run, 'collective_map.yaml')).read()


def test_not_done_when_a_region_was_not_fully_scanned_or_a_rule_broke(tmp_path):
    fmod = final_map_mod()
    full = {'region': 0, 'name': 'band 1, left', 'done_by': 'fully_scanned'}
    for regions, kw in (([full, {'region': 1, 'name': 'band 1, right', 'done_by': 'no_reachable_inside',
                                 'frontier_left_m': 3.0}], {}),
                        ([full, {'region': 1, 'done_by': 'no_reachable_inside'}], {}),      # not recorded
                        ([full], {}),                                                       # a region not done
                        ([full, dict(full, region=1, name='band 1, right')], {'stop': 'TIME_LIMIT'}),
                        ([full, dict(full, region=1, name='band 1, right')], {'outside': 2}),
                        ([full, dict(full, region=1, name='band 1, right')],
                         {'switches': [{'robot': 'robot3', 'why': 'region band 1, left done'}]})):
        d = tmp_path / str(len(list(tmp_path.iterdir())))
        d.mkdir()
        assert fmod.main(fake_run(d, regions, **kw)) == 1, (regions, kw)


def test_last_open_region_closes_without_a_second_stall():
    plan = finished_plan()
    st = leader_state(plan, stall_ticks=30, done_after_stalls=2)
    r = next(r for r in st.working if r != st.div_json['leader'])
    k = st.working[r]
    pose, big = {r: (*centre_xy(plan, st, k), 0.0)}, {j: 0.5 * st.box_area(j) for j in range(st.n)}
    st.done = set(range(st.n)) - {k}
    st.busy = {k}
    st.update({k: False}, pose, big, frontier_m={k: 0.7})
    assert k not in st.done                                          # a robot is still driving
    st = leader_state(plan, stall_ticks=30, done_after_stalls=2)
    st.done = set(range(st.n)) - {k}
    st.update({k: False}, pose, big, frontier_m={k: 0.7})
    assert k in st.done and st.done_by[k] == 'no_reachable_inside' and st.frontier_left[k] == 0.7


def test_killed_robot_does_not_fail_the_run_but_any_other_does(tmp_path):
    """n7_fail_f1 2026-12-22: robot4 was killed at 60 s, the mission completed; only its own lag and map failed."""
    fmod = final_map_mod()
    run = fake_run(tmp_path, [{'region': k, 'name': n, 'done_by': 'fully_scanned'}
                              for k, n in enumerate(('band 1, left', 'band 1, right'))])

    def files(lag2, failed, dead=True):
        with open(os.path.join(run, 'tf_lag.txt'), 'w') as fh:
            fh.write(f"robot2 {{'samples': 9, 'max_s': {lag2}, 'x': 0}}\nrobot4 {{'samples': 9, 'max_s': 9.9, 'x': 0}}\n"
                     'max lag 9.9 s; pass (every robot max < 0.5 s): False\n')
        with open(os.path.join(run, 'meta.txt'), 'w') as fh:
            fh.writelines(f'map_saver failed for /{r}/map (2 tries)\n' for r in failed)
        path = os.path.join(run, 'injected_failure.json')
        if dead:
            with open(path, 'w') as fh:
                fh.write('{"robot": "robot4"}')
        elif os.path.exists(path):
            os.remove(path)
        return all(ok for _, ok, _ in fmod.checks(run)[0])
    assert files(-0.1, ['robot4'])
    assert not files(0.9, ['robot4'])                       # another robot lags
    assert not files(-0.1, ['robot4', 'robot2'])            # another robot's map is missing
    assert not files(-0.1, ['robot4'], dead=False)          # nobody was killed on purpose


def test_regions_closed_before_the_final_division_do_not_count(tmp_path):
    """n7_wedge_w2 2026-12-22: 3 regions of the first division, 8 of the corrected one, '11 of 8'. Division at t = 60."""
    fmod = final_map_mod()
    early = [{'region': 0, 'name': 'band 1, left', 'done_by': 'fully_scanned', 't': 47.0}]
    late = [{'region': k, 'name': n, 'done_by': 'fully_scanned', 't': 90.0}
            for k, n in enumerate(('band 1, left', 'band 1, right'))]
    for sub, regions, good in (('a', early + late, True), ('b', early + late[1:], False)):
        os.makedirs(tmp_path / sub)
        c, _, _ = fmod.checks(fake_run(tmp_path / sub, regions))
        assert dict((n, ok) for n, ok, _ in c)['every region done'] is good


def test_a_cooperative_mission_has_no_region_checks(tmp_path):
    fmod = final_map_mod()
    run = fake_run(tmp_path, [])
    assert not all(ok for _, ok, _ in fmod.checks(run)[0])
    path = os.path.join(run, 'allocator.json')
    import json as js
    a = js.load(open(path))
    a['cooperative_from'] = {'t': 5.0, 'whole_mission': True}
    with open(path, 'w') as fh:
        js.dump(a, fh)
    assert all(ok for _, ok, _ in fmod.checks(run)[0])


def walled_in_setup(ghost):
    """Hall 12 x 8 m, left part mapped, robot4 at (4, 4) looking along +x; ghost: an object drawn on top of it by drift."""
    from langrobot_formation.frontiers import OccGrid
    d = np.full((160, 240), -1, np.int8)
    d[2:158, 2:140] = 0
    d[[0, 1, 158, 159], :140] = d[:, :2] = 100
    if ghost:
        d[76:84, 78:92] = 100                                   # over the robot and 0.6 m ahead of it
    xp = alloc.explore_params()
    fm = alloc.extract(OccGrid.from_msg_data(d.ravel(), 240, 160, 0.05, 0.0, 0.0), xp)
    sent = []
    me = types.SimpleNamespace(idle_ticks={}, nudges_left={}, poses={'robot4': (4.0, 4.0, 0.0)}, xp=xp,
                               nudge=lambda robot, way, now: sent.append((robot, way)) or True)
    return me, fm, sent


def test_robot_walled_in_on_the_map_creeps_out_in_the_cooperative_phase(allocator_mod):
    """n4_rgbd_c9 2026-12-22: two camera robots stood inside obstacles that drift had drawn, without a goal for 450 s."""
    mod = allocator_mod
    run = mod.Allocator.free_walled_in
    me, fm, sent = walled_in_setup(ghost=True)
    assert not alloc.rank(fm, me.poses['robot4'], [], me.xp)
    for t in range(mod.WALLED_IN_TICKS):
        assert not sent
        left = run(me, ['robot4'], {'robot4': {}}, fm, float(t))
    assert sent == [('robot4', -1)] and left == []              # back: the ghost reaches further ahead
    for t in range(40):
        run(me, ['robot4'], {'robot4': {}}, fm, 10.0 + t)
    assert len(sent) == mod.NUDGE_TRIES               # then a pause ...
    for t in range(mod.WALLED_IN_PAUSE):
        run(me, ['robot4'], {'robot4': {}}, fm, 60.0 + t)
    assert len(sent) == 2 * mod.NUDGE_TRIES                     # ... and as many new tries


def test_robot_with_room_but_without_work_stays_where_it_is(allocator_mod):
    me, fm, sent = walled_in_setup(ghost=False)
    assert alloc.can_reach_a_goal(fm, me.poses['robot4'], [], me.xp)
    mod = allocator_mod
    for t in range(50):
        assert mod.Allocator.free_walled_in(me, ['robot4'], {'robot4': {}}, fm, float(t)) == ['robot4']
    assert not sent


def test_given_up_frontier_does_not_keep_a_region_open(allocator_mod):
    """n7_factory_w1 2026-12-22: specks at shelf edges, looked at 2 to 4 times and offered to nobody, still counted as work left."""
    from langrobot_formation.mission_logic import ExplorationSupervisor
    sup = ExplorationSupervisor(max_observations=2)
    fm = SimpleNamespace(keys=[(39, 15), (10, 10)], gain_m2=[31.0, 20.0],
                         frontiers=[SimpleNamespace(centroid=(29.3, 11.2), size_m=0.6), SimpleNamespace(centroid=(7.5, 7.5), size_m=2.0)])
    me = SimpleNamespace(strategy='sector_division', sup=sup, sectors=SimpleNamespace(n=2, sector_of=lambda x, y: int(x > 20)))
    cls = allocator_mod.Allocator
    me.work_gains = lambda f: cls.work_gains(me, f)
    assert cls.frontier_m_by_region(me, fm) == {0: 2.0, 1: 0.6} and cls.given_up(me, fm, 1) == {'given_up_m': 0.0, 'given_up_at': []}
    for _ in range(2):
        sup.on_nav_result((24.0, 11.0, 0.0), (39, 15), 'SUCCEEDED')
    assert cls.frontier_m_by_region(me, fm) == {0: 2.0, 1: 0.0} \
        and cls.given_up(me, fm, 1) == {'given_up_m': 0.6, 'given_up_at': [[29.3, 11.2]]}
    assert cls.work_gains(me, fm) == [0.0, 20.0]
    me.strategy = 'coop'
    assert cls.work_gains(me, fm) == [31.0, 20.0]               # the other strategies as they were
    final_map = final_map_mod()
    assert final_map.region_full({'done_by': 'fully_scanned', 'given_up_m': 0.6})
    much = {'name': 'band 4, right', 'done_by': 'fully_scanned', 'given_up_m': 1.15, 'given_up_at': [[15.8, -1.9]]}
    assert final_map.region_full(much, coverage_ok=True) and not final_map.region_full(much)      # owner's rule 2026-12-22
    assert '1.15 m at [[15.8, -1.9]]' in final_map.given_up_text([much])
    assert not final_map.region_full({'done_by': 'no_reachable_inside', 'frontier_left_m': 1.2}, coverage_ok=True)
    assert '0.6' in final_map.given_up_text([{'name': 'band 3, right', 'given_up_m': 0.6}]) and not final_map.given_up_text([{'name': 'a'}])


def test_the_allocator_offers_a_given_up_frontier_again_when_it_has_grown(allocator_mod, monkeypatch):
    """Audit 2026-12-25: what was closed once stayed closed, however long it became."""
    from langrobot_formation.mission_logic import ExplorationSupervisor
    f, notes = SimpleNamespace(centroid=(5.0, 5.0), size_m=0.6), []
    monkeypatch.setattr(alloc, 'extract', lambda *a: SimpleNamespace(frontiers=[f], keys=[(6, 6)]))
    me = SimpleNamespace(counts={'extractions': 0}, xp=None, plan_grid=lambda: None, phase_ms={'extract': []}, strategy='sector_division',
                         closed=alloc.Closed(), sup=ExplorationSupervisor(max_observations=2), is_spent=lambda f, grid: f.size_m <= 1.2,
                         note=lambda **k: notes.append(k['event']))
    extract = allocator_mod.Allocator.extract
    extract(me, None)
    assert me.sup.is_exhausted((6, 6)) and notes == ['spent']
    f.size_m = 1.4
    extract(me, None)
    assert me.sup.is_exhausted((6, 6)), 'not longer by a metre'
    f.size_m = 7.5
    extract(me, None)
    assert not me.sup.is_exhausted((6, 6)) and notes == ['spent', 'reopened']


def test_a_small_rest_that_moves_a_little_with_every_look_is_given_up():
    """n7_pictures_real1 (Gazebo, 2026-12-24): eleven goals in the last 122 s to a gap between a rack and the south wall that is too narrow to drive into."""
    import alloc
    seen = [((22.91, 1.26), 'SUCCEEDED'), ((21.94, 0.38), 'SUCCEEDED'), ((19.06, 0.82), 'SUCCEEDED'), ((19.01, 0.82), 'BLOCKED'), ((19.01, 0.82), 'BLOCKED')]
    spent, given_up = alloc.SpentPlaces(), []
    for c, result in seen:
        given_up.append(spent.is_spent(c, 0.9))
        spent.add(c, result)
    assert not any(given_up) and spent.is_spent((19.03, 0.86), 0.9), 'the sixth goal and all later ones are saved'
    assert not spent.is_spent((19.03, 0.86), 3.0) and not spent.is_spent((12.0, 0.8), 0.9), 'a long frontier, another place'
    fresh = alloc.SpentPlaces()
    for _ in range(3):
        fresh.add((5.0, 5.0), 'DECLINED')
        fresh.add((5.0, 5.0), 'GONE')
    assert not fresh.is_spent((5.0, 5.0), 0.5), 'nobody has looked'


def test_finished_robot_without_a_region_cleans_up_closed_ones():
    """Owner 2026-12-22: every finished robot may help. n7_real_all1: two robots idle for 300 s while frontiers in closed regions waited."""
    st = sd.DivisionState(['robot1', 'robot2'], 1)
    assert st.help_mode == 'share'
    st.div_json, st.n, st.done = {'startup': False}, 4, {0, 2}
    st.working = {'robot1': 1, 'robot2': None}
    assert st.cleanup_regions('robot2') == {0, 2} and st.cleanup_regions('robot1') == set()
    st.done = {0, 1, 2, 3}
    assert st.cleanup_regions('robot2') == set()                 # all closed: work_beyond decides whether it goes on
    st.done, st.help_mode = {0}, 'leader'
    assert st.cleanup_regions('robot2') == set()
    st.help_mode, st.div_json = 'share', {'startup': True}
    assert st.cleanup_regions('robot2') == set()


def test_robot_is_called_off_when_its_frontier_is_gone(allocator_mod):
    """n7_real_all1 2026-12-22: robot7 drove on for 24 s to a frontier that was mapped already."""
    sent, claims = [], {'robot7': SimpleNamespace(ident=9, centroid=(18.6, 8.5), granted=0.0),
                        'robot1': SimpleNamespace(ident=8, centroid=(3.0, 3.0), granted=0.0),
                        'robot2': SimpleNamespace(ident=7, centroid=(18.6, 8.5), granted=0.0)}
    me = SimpleNamespace(strategy='sector_division', visit_ids={7: ('robot2', 1)}, make_way_ids={}, gap_ids={}, measure_ids={}, nudge_ids={}, view_ids={},
                         convoy_ids={}, gone={}, view_over=None, passing={},
                         registry=SimpleNamespace(claims=claims, release=claims.pop), now=lambda: 30.0, counts={'released': {}}, note=lambda **k: None,
                         assign_pub=SimpleNamespace(publish=sent.append))
    # the second one has moved by 2.8 m (n7_rel_r18)
    here = SimpleNamespace(frontiers=[SimpleNamespace(centroid=(3.4, 3.2)), SimpleNamespace(centroid=(18.5, 5.7))], gain_m2=[20.0, 20.0])
    gone = SimpleNamespace(frontiers=here.frontiers[:1], gain_m2=[20.0])
    me.take_back = lambda *a: allocator_mod.Allocator.take_back(me, *a)
    run = allocator_mod.Allocator.call_off
    for fm in (gone, gone, here, gone, gone):                     # back in between: counted from the start
        run(me, fm)
    assert not sent and len(claims) == 3
    run(me, gone)
    assert set(claims) == {'robot1', 'robot2'} and len(sent) == 1 and me.counts['released'] == {'GONE': 1}


ALL4 = {'robot1', 'robot2', 'robot3', 'robot4'}


@pytest.mark.parametrize('left, over, idle, explores, kept', [
    ([], 'too slow', {}, False, {'robot3', 'robot4'}), ([], None, {}, False, ALL4), ([20.0], 'too slow', {}, False, ALL4),
    ([20.0], 'too slow', {'robot5': 0, 'robot6': 9}, False, ALL4),                  # robot5 has only just become free: it may be able to go there
    ([20.0], 'too slow', {'robot5': 9, 'robot6': 9}, False, {'robot3', 'robot4'}),
    ([20.0], 'too slow', {'robot5': 9, 'robot6': 9}, True, ALL4 | {'robot7'})])
def test_the_last_drives_are_called_off_when_the_round_is_over(allocator_mod, left, over, idle, explores, kept):
    """Offline 2026-12-25: robots finished useless drives for up to 66 s after the round. Not while there is floor to explore, never inside a narrow aisle.
    n7_fast3: 35 s were driven all the same. Through the beams the camera had seen a bit of the inside of a rack; no robot could go there, but it counted
    as floor to explore."""
    sent, claims = [], {f'robot{k}': SimpleNamespace(ident=k, centroid=(3.0 * k, 3.0), granted=0.0) for k in (1, 2, 3, 4)}
    me = SimpleNamespace(strategy='sector_division', visit_ids={}, make_way_ids={2: 'robot1'}, gap_ids={}, measure_ids={}, nudge_ids={4: 'robot4'},
                         view_ids={1: None, 3: None}, convoy_ids={}, gone={}, view_over=over, passing={'robot3': None}, work_gains=lambda fm: left,
                         registry=SimpleNamespace(claims=claims, release=claims.pop), now=lambda: 30.0, counts={'released': {}}, note=lambda **k: None,
                         assign_pub=SimpleNamespace(publish=sent.append), view_wait=dict(idle), names=[f'robot{k}' for k in range(1, 8)],
                         health=SimpleNamespace(unavailable={'robot7': 'lost'} if not explores else {}))
    me.nobody_explores = lambda: allocator_mod.Allocator.nobody_explores(me)
    me.exploring = lambda: allocator_mod.Allocator.exploring(me)
    me.take_back = lambda *a: allocator_mod.Allocator.take_back(me, *a)
    if explores:
        claims['robot7'] = SimpleNamespace(ident=7, centroid=(9.0, 9.0), granted=0.0)
    before = len(claims)
    goals = [SimpleNamespace(centroid=(9.0, 9.0))] if explores else []
    allocator_mod.Allocator.call_off(me, SimpleNamespace(frontiers=goals, gain_m2=[20.0] * len(goals)))
    assert set(claims) == kept and len(sent) == before - len(kept)


def test_a_robot_is_called_off_when_its_photo_has_been_taken(allocator_mod):
    """Not after one list (the map may flicker), not on the run-up to a place (robot2), not in a narrow aisle (robot3), not when it still adds something."""
    sent, claims = [], {f'robot{k}': SimpleNamespace(ident=k, centroid=(3.0 * k, 3.0), granted=0.0) for k in (1, 2, 3, 4)}
    me = SimpleNamespace(view_ids={1: 'a', 2: None, 3: 'c', 4: 'd'}, view_tries={'a': 1, 'd': 1}, passing={'robot3': None}, views=None, needless={},
                         registry=SimpleNamespace(claims=claims, release=claims.pop), now=lambda: 30.0, counts={'released': {}}, note=lambda **k: None,
                         assign_pub=SimpleNamespace(publish=sent.append))
    me.take_back = lambda *a: allocator_mod.Allocator.take_back(me, *a)

    def hears(*gains):
        allocator_mod.Allocator.on_views(me, SimpleNamespace(data=json.dumps({'t': 1.0, 'offers': [], 'still': [[i + 1, g] for i, g in enumerate(gains)]})))
        allocator_mod.Allocator.call_off_photos(me, 30.0)
    hears(0.0, 0.0, 0.0, 6.0)
    hears(5.0, 0.0, 0.0, 6.0)                                       # there again: counted from the start
    hears(0.4, 0.0, 0.0, 1.0)
    assert not sent and len(claims) == 4
    hears(0.4, 0.0, 0.0, 1.0)
    assert set(claims) == {'robot2', 'robot3', 'robot4'} and [json.loads(m.data) for m in sent] == [{'robot': 'robot1', 'cancel': 1}]
    assert me.counts['released'] == {'PHOTOGRAPHED': 1} and me.view_tries == {'a': 0, 'd': 1} and 1 not in me.view_ids


def test_a_photo_place_goes_to_the_robot_with_the_shortest_way(allocator_mod):
    """n7_fast3 2026-12-25, 395 s: robot7 was sent 26 m to a corner although robot3 stood free 3 m from it, because robot7 had waited longer."""
    fm, xp, now = empty_hall(), alloc.explore_params(), [100.0]
    corner = {'x': 17.0, 'y': 5.0, 'yaw': 0.0, 'gain': 15.0, 'at': [19.0, 5.0]}
    me = SimpleNamespace(poses={'robot7': (2.0, 5.0, 0.0), 'robot3': (14.0, 5.0, 0.0)}, registry=SimpleNamespace(claims={}), passing={}, view_left={},
                         health=SimpleNamespace(unavailable={}))
    limits = lambda robot: allocator_mod.Allocator.view_limits(me, robot, [('corner', corner)], now[0])                # noqa: E731

    def takes(robot):
        left = []
        got = alloc.view_goal(fm, me.poses[robot], [], xp, [corner], 0.3, 4.0, per_m=0.5, limits=limits(robot), left=left)
        assert (got is None) == (left == [0])
        return got is not None
    assert not takes('robot7') and takes('robot3')
    me.poses['robot3'] = (16.0, 5.0, math.pi)                                                   # near, but it looks away: offline it needed two drives
    assert alloc.way_to_place(me.poses['robot3'], (17.0, 5.0, 0.0)) == pytest.approx(1.0 + sum(alloc.RUN_UP_M))
    me.poses['robot7'] = (9.5, 5.0, 0.0)
    assert takes('robot7')
    me.poses.update(robot7=(2.0, 5.0, 0.0), robot3=(14.0, 5.0, 0.0))
    me.registry.claims['robot3'] = SimpleNamespace(goal=(16.0, 8.0, 0.0))                       # it still drives, but it is there sooner all the same
    assert not takes('robot7')
    me.registry.claims['robot3'] = SimpleNamespace(goal=(2.0, 8.0, 0.0))                        # it drives away from there
    assert takes('robot7')
    me.registry.claims.clear()
    me.passing['robot3'] = object()                                                             # in a narrow aisle: nobody knows how long
    assert takes('robot7')
    me.passing.clear()
    me.health.unavailable['robot3'] = 'lost'                                                    # broken down
    assert takes('robot7')
    me.health.unavailable.clear()
    me.view_left[('robot7', 'corner')] = now[0]                                                 # robot3 does not come: not for ever
    now[0] += allocator_mod.VIEW_LEAVE_S - 1
    assert not takes('robot7')
    now[0] += 1
    assert takes('robot7') and allocator_mod.VIEW_LEAVE_S < allocator_mod.VIEW_STUCK_S
    now[0] += allocator_mod.VIEW_LEFT_S
    assert not takes('robot7'), 'minutes later a teammate near by comes first again'


def test_a_robot_stays_on_its_own_floor_for_photos():
    """The drives of the picture round were 42 to 64 % of the floor driven by two robots (four Gazebo runs, 2026-12-24 and 25)."""
    fm, xp, floor = empty_hall(), alloc.explore_params(), alloc.DrivenFloor()
    pose, places = (9.0, 5.2, 0.0), [{'x': x, 'y': 5.2, 'yaw': 0.0, 'gain': 10.0, 'at': [x, 5.2]} for x in (14.0, 14.5)]
    assert alloc.view_goal(fm, pose, [], xp, places, 0.3, 4.0)[0] == 0
    for x in np.arange(9.0, 14.5, 0.1):
        floor.add('robot2', x, 5.2)
    taken = floor.of_mates('robot1', fm.grid)
    geo = alloc._goal_cells(fm, pose, [], xp)[4]
    r, c = fm.grid.to_cell(14.0, 5.2)
    assert alloc.way_over(geo, (r, c), taken, fm.grid.res) == pytest.approx(5.0, abs=0.6) and geo[r, c] == pytest.approx(5.0, abs=0.2)
    beside = {'x': 9.0, 'y': 8.6, 'yaw': math.pi / 2, 'gain': 7.0, 'at': [9.0, 9.5]}                      # fewer pieces, but nobody drove there
    got = [alloc.view_goal(fm, pose, [], xp, [places[0], beside], 0.3, 4.0, taken=taken, taken_cost=cost) for cost in (0.0, 1.0)]
    assert [g[0] for g in got] == [0, 1] and got[0][2] == pytest.approx(5.0, abs=0.2), 'the way that is told is the real one'
    assert not floor.of_mates('robot2', fm.grid).any(), 'its own floor is not a second drive'
    for x in np.arange(9.0, 14.5, 0.1):
        floor.add('robot1', x, 5.2)
    assert not floor.of_mates('robot1', fm.grid).any(), 'driven by both already'


def test_a_robot_explores_where_no_teammate_has_driven():
    """Two unknown ends of the same size, the nearer one over floor that robot2 drove over."""
    res, xp, floor = 0.1, alloc.explore_params(), alloc.DrivenFloor()
    data = np.zeros((100, 300), np.int8)
    data[[0, -1], :] = 100
    data[1:-1, :20] = data[1:-1, -20:] = -1
    fm = alloc.extract(OccGrid.from_msg_data(data.ravel().tolist(), 300, 100, res, 0.0, 0.0), xp)
    pose = (14.0, 5.2, math.pi / 2)                                                                       # 1 m nearer to the left end
    for x in np.arange(2.0, 14.0, 0.1):
        for y in np.arange(0.5, 9.5, 0.4):
            floor.add('robot2', x, y)
    taken = floor.of_mates('robot1', fm.grid)
    free, dear = (alloc.rank(fm, pose, [], xp, taken=taken, taken_cost=cost) for cost in (0.0, 1.0))
    ends = {i: fm.frontiers[i].centroid[0] for i in free}
    assert set(free) == set(dear) and len(free) == 2 and all(free[i][1] == dear[i][1] for i in free), 'the same spots, only the choice changes'
    assert ends[min(free, key=lambda i: free[i][0])] < 5.0 and ends[min(dear, key=lambda i: dear[i][0])] > 25.0


def test_checklist_reports_near_collisions():
    """n7_rel_r10: every check passed with one near-collision of 0.052 m and the checklist did not say so."""
    final_map = final_map_mod()
    safety = {'near_collisions': 1, 'obstacle': {'robot2': {'near_collisions': 0, 'min_gap_m': 0.395},
                                                 'robot3': {'near_collisions': 1, 'min_gap_m': 0.052}}}
    assert '1' in final_map.near_text(safety) and '0.052' in final_map.near_text(safety)
    assert 'robot2' not in final_map.near_text(safety) and '0 near' in final_map.near_text({'near_collisions': 0})


def test_a_robot_that_is_in_the_way_again_backs_out_far(allocator_mod):
    """n7_ware2 2026-12-25: robot1 crept 0.5 m back twice and stood in the aisle until the end."""
    sent = []
    me = SimpleNamespace(back_off={'robot1'}, crept={}, poses={'robot1': (15.3, -5.16, math.pi), 'robot2': (14.7, -5.6, 0.0)}, make_way_req={}, waits_for={},
                         cooperative=True, div_goal_in_region=True, registry=SimpleNamespace(claims={}),
                         nudge=lambda robot, way, now, far=False: sent.append((robot, way, far)) or True)
    run = allocator_mod.Allocator.dispatch_make_way
    run(me, ['robot1'], 0.0)
    me.back_off, me.poses['robot1'] = {'robot1'}, (15.8, -5.16, math.pi)
    run(me, ['robot1'], 20.0)
    me.back_off, me.poses['robot1'] = {'robot1'}, (19.0, -5.16, math.pi)                # somewhere else: a short one again
    run(me, ['robot1'], 60.0)
    assert sent == [('robot1', -1, False), ('robot1', -1, True), ('robot1', -1, False)]


@pytest.mark.parametrize('joint, driving, planner_lag, ends_at',
                         [(True, False, 1.0, 17.0), (True, False, 6.0, 22.0), (True, True, 1.0, None), (False, False, 1.0, None)])
def test_the_round_ends_when_no_place_is_worth_its_way_for_anybody(allocator_mod, joint, driving, planner_lag, ends_at):
    """Offline missions 2026-12-25: for the last 20 to 50 s most robots stood while places were left that no tour wanted."""
    me = SimpleNamespace(joint=joint, no_tour=11.0, quiet=None, view_none={}, view_since=None, view_stuck=None, view_over=None,
                         view_mark=(90, 0), view_gained=10.0, registry=SimpleNamespace(claims={'robot1': 1} if driving else {}), passing={},
                         open_views=lambda: [1], nobody_can=lambda: False, nothing_taken=lambda now: False, gaps_left=0,
                         names=['robot1', 'robot2'], view_slow=30.0,
                         view_time=600.0, view_last=0.0, note=lambda **k: None, elapsed=lambda now: now,
                         get_logger=lambda: SimpleNamespace(info=lambda t: None), counts={'view_results': {}})
    ended = None
    for now in range(10, 24):
        me.views = {'ready': 90, 'possible': 100, 'facets': 0, 'pictures': 0, 't': now - planner_lag}
        me.report = {'candidates': 0, 'all_done': False}
        allocator_mod.Allocator.view_report(me, False, float(now))
        if me.view_over and ended is None:
            ended = float(now), me.view_over
    assert ended == (ends_at and (ends_at, 'not worth the way')), 'the planner has seen a map with everything in it'
