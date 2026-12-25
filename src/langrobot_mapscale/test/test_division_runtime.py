"""Unit tests for the runtime logic of sector_division.py (DivisionPlan, RearReport, DivisionState). Pure, no ROS.
Spec: docs/features/sector-division.md, phase 4, and the owner's fixes of 2026-12-20 (after the aborted depot runs):
  1. DONE only with low unknown area, a visit by its robot, never during the column start-up;
  2. at most one helper per region, ties by distance;
  3. column start-up: robots 6/7 back at t = 0 (explorer reverse creep), the leader forward, robots 2-5 follow in
     order once the robot in front has cleared.

The hall is a straight rectangle in the formation frame: front wall at u = front, rear wall at u = rear, left wall at
v = LEFT, right wall at v = RIGHT. A Nav2 goal is "reached" one tick after it is sent; the rear robots' reverse creep
moves them 0.5 m per tick until 1 m from the wall or the robot behind."""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'langrobot_mapscale'))
import sector_division as sd  # noqa: E402

FRONT, REAR, LEFT, RIGHT = 20.0, -26.2, 5.0, -7.0
OVERHANG = 0.3
GAP = 2.7
PACKED = 0.8            # the assembled column of the depot runs (layout assembled_column_08)
CREEP_STEP, CREEP_STOP, CREEP_MAX = 0.5, 1.0, 30.0     # CREEP_MAX = explorer boot_reverse_max_m default


def column(n, gap=GAP, heading=0.0):
    c, s = math.cos(heading), math.sin(heading)
    return [(-k * gap * c, -k * gap * s, heading) for k in range(n)]


def names(n):
    return [f'robot{i + 1}' for i in range(n)]


def report(plan, robot, x, y, front=FRONT, rear=REAR, lidar=False):
    """Free-extent report of a robot (teammates filtered); lidar: walls beyond 12 m are not seen (None)."""
    u, v = plan.div.frame.uv(x, y)
    w = {'ahead': front - u, 'behind': u - rear, 'left': LEFT - v, 'right': v - RIGHT}
    if lidar:
        w = {k: (d if d <= sd.LIDAR_MAX_RANGE_M else None) for k, d in w.items()}
    t = {k: (None if w[k] is None else w[k] - OVERHANG) for k in ('ahead', 'behind')}
    return {'robot': robot, 'u': u, 'v': v, 'wall_m': w, 'travel_m': t}


class Sim:
    """Feeds DivisionPlan as the nodes would: extents, explorer states, goals sent and reached, reverse creeps."""

    def __init__(self, n=7, gap=GAP, heading=0.0, rear_moves=True, front=FRONT, rear=REAR, lidar=False, **kw):
        self.start = column(n, gap, heading)
        self.plan = sd.DivisionPlan(self.start, 0, names(n), **kw)
        self.poses = {r: p for r, p in zip(names(n), self.start, strict=True)}
        self.front, self.rear, self.lidar = front, rear, lidar
        self.states = {r: ('BOOT' if r in self.plan.rear_group else 'IDLE') for r in self.poses}
        self.rear_moves, self.ident, self.t, self.stalled = rear_moves, 0, 0.0, {}
        self.sent_seq = {}
        self.feed()

    def u(self, r):
        return self.plan.div.frame.uv(*self.poses[r][:2])[0]

    def move_to_u(self, r, u):
        x, y = self.plan.div.frame.xy(u, self.plan.div.frame.uv(*self.poses[r][:2])[1])
        self.poses[r] = (x, y, self.poses[r][2])

    def feed(self):
        for r, (x, y, _) in self.poses.items():
            self.plan.on_extent(report(self.plan, r, x, y, self.front, self.rear, self.lidar))

    def creep(self):
        """Rear robots in BOOT back up, the rear-most first; each stops CREEP_STOP from the wall or the robot behind;
        two ticks without moving end the creep (state IDLE)."""
        for r in sorted(self.plan.rear_group, key=self.u):
            if self.states[r] != 'BOOT' or not self.rear_moves:
                continue
            behind = [self.u(o) for o in self.poses if o != r and self.u(o) < self.u(r)]
            limit = max([self.rear + CREEP_STOP, self.plan.div.u_start[r] - CREEP_MAX] +
                        [b + CREEP_STOP for b in behind])
            new = max(self.u(r) - CREEP_STEP, limit)
            if new < self.u(r) - 1e-9:
                self.move_to_u(r, new)
                self.stalled[r] = 0
            else:
                self.stalled[r] = self.stalled.get(r, 0) + 1
                if self.stalled[r] >= 2:
                    self.states[r] = 'IDLE'

    def step(self):
        for r, tgt in list(self.plan.targets.items()):          # the allocator sends each new target once
            if r in self.plan.active or self.sent_seq.get(r) == tgt['seq']:
                continue
            self.ident += 1
            self.sent_seq[r] = tgt['seq']
            self.plan.on_goal(r, self.ident, tgt['seq'])
        for r, ident in list(self.plan.active.items()):          # ... and the robot reaches it
            tgt = self.plan.targets[r]
            self.poses[r] = (tgt['x'], tgt['y'], tgt['yaw'])
            self.plan.on_result(r, ident, 'SUCCEEDED', self.t)
        self.creep()
        self.feed()
        idle = {r for r, s in self.states.items() if s == 'IDLE'}
        self.plan.tick(self.t, self.poses, idle, dict(self.states))
        self.t += 1.0

    def run(self, t_end):
        self.plan.start(self.t)
        while self.t <= t_end:
            self.step()
        return self.plan


def ends(plan):
    return [e for e in plan.events if e['event'] == 'measure_end']


def divides(plan):
    return [e for e in plan.events if e['event'] == 'divide']


# ------------------------------------------------------------ measurement and division
@pytest.mark.parametrize('heading', [0.0, 2.1, math.pi])
def test_full_measurement_and_one_redivision(heading):
    plan = Sim(heading=heading).run(200)
    assert plan.phase == 'EXPLORING' and plan.measuring() == [] and not plan.startup()
    by = {e['robot']: e for e in ends(plan)}
    assert set(by) == {'robot1', 'robot6', 'robot7'}
    assert by['robot1']['why'] == 'space_ends' and not by['robot1']['lower_bound']     # drove to the front wall
    assert by['robot7']['why'] == 'wall_seen' and by['robot7']['travelled_m'] > 0     # it backed up first
    re = divides(plan)[-1]
    assert re['kind'] == 'redivision' and plan.redivisions == 1
    assert re['u_front'] == pytest.approx(FRONT - OVERHANG, abs=1e-6)
    assert re['u_rear'] == pytest.approx(REAR + OVERHANG, abs=1e-6)       # driven back + seen behind = the wall
    assert re['v_split'] == pytest.approx((LEFT + RIGHT) / 2)
    widths = sd.band_widths(re['u_rear'], re['u_front'], plan.div.edges)
    assert widths == pytest.approx([widths[0]] * 4)
    assert plan.div.label('band 1, right') == 'Robot 7 - band 1, right'


def test_provisional_division_at_start_from_first_scans():
    sim = Sim()
    sim.plan.start(0.0)
    d = divides(sim.plan)
    assert len(d) == 1 and d[0]['kind'] == 'provisional'
    assert d[0]['u_front'] == pytest.approx(FRONT - OVERHANG)
    assert d[0]['u_rear'] == pytest.approx(REAR + OVERHANG)
    assert sim.plan.startup()


def test_provisional_front_without_wall_is_lidar_range_not_zero():
    assert sd.provisional_ends(0.0, None, -5.0, 3.0) == (-8.0, sd.LIDAR_MAX_RANGE_M)
    assert sd.provisional_ends(0.0, 0.0, -5.0, None) == (None, 0.0)      # a wall at the bumper is 0 m, not "none"


def test_provisional_division_open_hall_ahead():
    sim = Sim(front=60.0, rear=-19.0, lidar=True)
    sim.plan.start(0.0)
    d = divides(sim.plan)[0]
    assert d['u_front'] == pytest.approx(sd.LIDAR_MAX_RANGE_M)
    assert min(sd.band_widths(d['u_rear'], d['u_front'], sim.plan.div.edges)) > 5.0


def test_redivision_leader_saw_nothing_uses_lidar_range():
    plan = Sim(n=3, front=200.0, rear=-6.0, lidar=True, run_kw={'max_run_m': 8.0}).run(60)
    re = [e for e in divides(plan) if e['kind'] == 'redivision']
    lead = plan.runs['robot1']
    assert len(re) == 1 and lead.why == 'max_run'
    assert re[0]['u_front'] == pytest.approx(lead.u_last + sd.LIDAR_MAX_RANGE_M, abs=1e-3)


# ------------------------------------------------------------ fix 3: column start-up
def test_startup_rear_back_leader_forward_followers_wait():
    sim = Sim(gap=PACKED)
    sim.plan.start(0.0)
    sim.step()
    t = sim.plan.targets                                                      # front wall 20 m: in sight later
    assert set(t) == {'robot1'} and t['robot1']['u'] > 0                     # the leader leaves forward at t = 0
    assert sim.u('robot7') < sim.plan.div.u_start['robot7']                   # robot7 is already backing up
    assert sim.states['robot6'] == 'BOOT'                                     # robot6 backs up behind it


def test_followers_leave_in_order_once_the_robot_in_front_has_cleared():
    sim = Sim(gap=PACKED, front=60.0, lidar=True)
    sim.plan.start(0.0)
    order = ['robot2', 'robot3', 'robot4', 'robot5']
    first = {}
    for _ in range(40):
        sim.step()
        for e in sim.plan.events:
            if e['event'] == 'depart_step' and e['robot'] not in first:
                first[e['robot']] = e
    stepping = [f for f in order if f in first]
    assert stepping == order[:len(stepping)] and stepping                     # in column order, from the front
    for e in first.values():
        assert e['ahead_u'] - e['u'] >= sd.DEFAULT_FOLLOW_CLEAR_M - 1e-9      # only once the front robot cleared
        assert e['target_u'] <= e['ahead_u'] - sd.DEFAULT_FOLLOW_CLEAR_M + 1e-9   # never past the robot in front


# ------------------------------------------------------------ owner's plan, 2026-12-20 evening (after run r3d)
def test_followers_follow_the_leader_until_it_divides():
    """r3d: creep stops from the provisional bands (front = leader + 12 m) ended robot5's creep after 0.43 m.
    Robots 2-5 now have no stop and keep following the leader until it divides with the front it has seen."""
    sim = Sim(gap=PACKED, front=22.0, rear=-7.7, lidar=True)
    sim.plan.start(0.0)
    assert sim.plan.creep_stops() == {} and sim.plan.to_json(0.0)['creep_stop_u'] == {}
    followers = {'robot2', 'robot3', 'robot4', 'robot5'}
    for _ in range(200):
        if sim.plan.redivisions:
            break
        assert not (followers & sim.plan.departed)                            # nobody leaves the train early
        assert followers <= set(sim.plan.measuring())                         # so they get no frontier yet
        sim.step()
    assert sim.plan.redivisions == 1
    how = {e['robot']: e['how'] for e in sim.plan.events if e['event'] == 'departed'}
    assert all(how[f] == 'divided' for f in followers)
    assert sim.u('robot2') > sim.plan.div.u_start['robot2'] + 2.0            # the train moved forward behind it
    assert set(sim.plan.creep_stops()) == followers                           # stops exist only after the division


def test_division_as_soon_as_the_front_wall_is_seen():
    """The leader does not have to drive to the wall: the division comes when a real return is seen, its run is
    cancelled and it explores its band."""
    sim = Sim(gap=PACKED, front=22.0, rear=-7.7, lidar=True)
    sim.run(200)
    re = [e for e in divides(sim.plan) if e['kind'] == 'redivision']
    assert len(re) == 1 and re[0]['front_source'] == 'seen'
    assert re[0]['u_front'] == pytest.approx(22.0 - OVERHANG, abs=1e-6)
    lead_end = [e for e in ends(sim.plan) if e['robot'] == 'robot1'][-1]
    assert lead_end['why'] in ('front_seen', 'space_ends') and not lead_end['lower_bound']
    assert sim.plan.phase == 'EXPLORING' and sim.plan.measuring() == []


def test_lidar_range_front_is_corrected_once_when_the_wall_is_seen():
    """r3c: the front of the division was "leader + 12 m" although the wall was 6 m nearer. A front that was only
    a lower bound is now corrected by one extra division when a wall is seen; never a third."""
    sim = Sim(gap=PACKED, front=40.0, rear=-7.7, lidar=True, run_kw={'max_run_m': 4.0})
    sim.run(40)
    re = divides(sim.plan)
    assert [e['kind'] for e in re] == ['provisional', 'redivision'] and re[1]['front_source'] == 'lidar_range'
    for _ in range(60):
        sim.move_to_u('robot1', min(sim.u('robot1') + 1.0, 33.0))            # it explores on, the wall comes in sight
        sim.step()
    re = divides(sim.plan)
    assert [e['kind'] for e in re] == ['provisional', 'redivision', 'front_correction']
    assert re[2]['front_source'] == 'seen' and re[2]['u_front'] == pytest.approx(40.0 - OVERHANG, abs=1e-6)
    assert re[2]['u_rear'] == pytest.approx(re[1]['u_rear'])                   # the rear end is kept
    widths = sd.band_widths(re[2]['u_rear'], re[2]['u_front'], sim.plan.div.edges)
    assert widths == pytest.approx([widths[0]] * 4)


def test_seen_front_is_never_corrected():
    sim = Sim(gap=PACKED, front=22.0, rear=-7.7, lidar=True)
    sim.run(300)
    assert [e['kind'] for e in divides(sim.plan)] == ['provisional', 'redivision']


def test_a_return_behind_the_leader_is_not_the_front_wall():
    """rearfix run 2026-12-21: a return behind the leader counted as "front wall seen"; the division came at 54 s with
    the 'lidar_range' guess and was corrected at 65 s. Only a wall AHEAD of the leader may trigger the division."""
    sim = Sim(gap=PACKED, front=40.0, rear=-7.7, lidar=True, run_kw={'max_step_m': 1.0, 'min_step_m': 0.5})
    sim.plan.start(sim.t)
    sim.plan.u_front_seen = -3.0                                   # an obstacle behind the leader (u = 0)
    while sim.t <= 12:                                             # rear reports are in by now, the wall is 40 m off
        sim.step()
    assert sim.u('robot1') < 40.0 - sd.LIDAR_MAX_RANGE_M
    assert [e['kind'] for e in divides(sim.plan)] == ['provisional']
    while sim.t <= 80:
        sim.step()
    re = divides(sim.plan)
    assert [e['kind'] for e in re] == ['provisional', 'redivision'] and re[1]['front_source'] == 'seen'
    assert re[1]['u_front'] == pytest.approx(40.0 - OVERHANG, abs=1e-6)


def test_a_crate_seen_by_another_robot_is_not_the_front_wall():
    """Runs n7_orders_goalrule / n7_orders_full (2026-12-21): a follower's report of a crate 6.4 m / 10.6 m ahead
    counted as the front wall and the division came at 40 s (true wall 22.2 m). The front is the leader's to
    measure: only its own report counts."""
    sim = Sim(gap=PACKED, front=40.0, rear=-7.7, lidar=True, run_kw={'max_step_m': 1.0, 'min_step_m': 0.5})
    sim.plan.start(sim.t)
    crate = {'robot': 'robot5', 'u': 0.0, 'v': -4.0,
             'wall_m': {'ahead': 6.4, 'behind': None, 'left': None, 'right': None},
             'travel_m': {'ahead': 6.4 - OVERHANG, 'behind': None}}
    while sim.t <= 12:
        sim.step()
        sim.plan.on_extent(crate)
    assert sim.u('robot1') < 40.0 - sd.LIDAR_MAX_RANGE_M          # the leader cannot see the wall yet
    assert sim.plan.u_front_seen is None
    assert [e['kind'] for e in divides(sim.plan)] == ['provisional']
    while sim.t <= 80:
        sim.step()
        sim.plan.on_extent(crate)
    re = divides(sim.plan)
    assert re[1]['front_source'] == 'seen' and re[1]['u_front'] == pytest.approx(40.0 - OVERHANG, abs=1e-6)


# ------------------------------------------------------------ r3c fixes (2026-12-20)
def test_creep_stops_keep_followers_in_their_regions_and_apart():
    """r3c: robots 2-5 crept 8 m as a block, past their bands. After the division each has a stop in its region."""
    sim = Sim(gap=PACKED, front=22.0, rear=-7.7, lidar=True)
    for _ in range(200):
        if sim.plan.redivisions:
            break
        if sim.plan.phase == 'WAIT_START':
            sim.plan.start(0.0)
        sim.step()
    stops = sim.plan.creep_stops()
    assert list(stops) == ['robot2', 'robot3', 'robot4', 'robot5']
    for f, u in stops.items():
        r = sim.plan.div.regions[sim.plan.div.regions_of_robot(f)[0]]
        assert u >= sim.plan.div.u_start[f] - 1e-9                            # never behind its start
        if u > sim.plan.div.u_start[f] + 1e-9:                                # it moves: it stops inside its region
            assert (r['u_min'] is None or u >= r['u_min'] - 1e-9) and (r['u_max'] is None or u < r['u_max'])
    assert sim.plan.to_json(0.0)['creep_stop_u'] == stops


def test_forward_creep_ends_at_its_stop():
    import measure
    c = measure.TrainCreep(margin_m=0.3, direction=+1)
    assert c.step(0.0, 0.0, 5.0, stop_left_m=2.0) > 0
    assert c.step(1.0, 2.0, 5.0, stop_left_m=0.0) is None and c.why == 'region_reached'


def test_front_end_from_a_wall_seen_after_the_run_ended():
    """r3c: the leader's run timed out before the wall came in sight; the re-division used leader + 12 m (28.2 m in
    a ~22 m hall) although a later report saw the wall."""
    sim = Sim(gap=PACKED, front=22.0, rear=-60.0, lidar=True, rear_moves=False, rear_report_timeout_s=30.0,
              run_kw={'max_run_m': 4.0})                                      # rear reports late, as in r3c
    sim.run(5)
    assert sim.plan.runs['robot1'].done and sim.plan.runs['robot1'].distance() is None    # nothing seen in the run
    for _ in range(120):
        if [e for e in divides(sim.plan) if e['kind'] == 'redivision']:
            break
        sim.move_to_u('robot1', min(sim.u('robot1') + 1.0, 16.0))              # it keeps driving, wall in sight
        sim.step()
    re = [e for e in divides(sim.plan) if e['kind'] == 'redivision']
    assert re and re[0]['u_front'] == pytest.approx(22.0 - OVERHANG, abs=1e-6)


def test_counter_does_not_run_during_startup():
    """r3c: empty ticks counted during the start-up made band 1 right DONE 10 s after it ended."""
    plan = finished_plan()
    d = plan.to_json()
    st = state_of(dict(d, startup=True), done_ticks=5)
    k = st.working['robot7']
    inside = {'robot7': (*centre_xy(plan, st, k), 0.0)}
    for _ in range(20):
        st.update({k: False}, inside, {})
    assert st.empty[k] == 0 and k not in st.done
    st.set_division(dict(d, startup=False))
    for _ in range(4):
        st.update({k: False}, inside, {})
        assert k not in st.done
    st.update({k: False}, inside, {})
    assert k in st.done


def test_stalled_region_frees_its_robot_then_reopens():
    """r3c: robots 2/4/6 idled 220 s: no reachable frontier in their regions, not DONE (too much unknown)."""
    plan = finished_plan()
    st = sd.DivisionState(names(7), 2, 0.2, stall_ticks=5, help_mode='share', done_after_stalls=0)
    st.set_division(plan.to_json())
    k6 = st.working['robot6']
    pose = {'robot6': (*centre_xy(plan, st, k6), 0.0)}
    full = {k: 0.9 * st.box_area(k) for k in range(st.n)}                     # everything still mostly unknown
    out = []
    for _ in range(2):
        out += st.update({k6: False}, pose, full)
    stalled = [e for e in out if e.get('stalled') == k6]
    moved = [e for e in out if e.get('robot') == 'robot6']
    assert stalled and moved and moved[0]['to'] != k6 and k6 not in st.done
    assert k6 not in [st.working[r] for r in st.working if r != plan.div.regions[st.region_names[k6]]['owner']]
    for _ in range(5):
        out = st.update({}, {}, full)
    assert k6 not in st.stalled and any(e.get('reopened') == k6 for e in out)


def test_stalled_region_still_becomes_done_when_known():
    plan = finished_plan()
    st = sd.DivisionState(names(7), 1, 0.2, stall_ticks=50)
    st.set_division(plan.to_json())
    k = st.working['robot7']
    pose = {'robot7': (*centre_xy(plan, st, k), 0.0)}
    st.update({k: False}, pose, {k: 0.9 * st.box_area(k)})
    assert k in st.stalled
    st.update({k: False}, pose, {k: 0.05 * st.box_area(k)})
    assert k in st.done and k not in st.stalled


def test_followers_targets_are_depart_goals():
    sim = Sim(gap=PACKED, front=60.0, lidar=True)
    sim.plan.start(0.0)
    kinds = set()
    for _ in range(10):
        sim.step()
        kinds |= {(r, v.get('kind')) for r, v in sim.plan.targets.items()}
    assert ('robot2', 'depart') in kinds and all(k in (None, 'depart') for _, k in kinds)


def test_stuck_rear_robots_time_out_and_redivide_with_open_back_band():
    plan = Sim(rear_moves=False, front=18.0, rear=-60.0, lidar=True, rear_report_timeout_s=90.0).run(100)
    by = {e['robot']: e for e in ends(plan)}
    assert by['robot7']['why'] == 'timeout' and by['robot7']['lower_bound'] and by['robot7']['distance_m'] is None
    re = [e for e in divides(plan) if e['kind'] == 'redivision']
    assert len(re) == 1 and re[0]['t'] == pytest.approx(90.0)
    assert re[0]['u_rear'] is None and plan.div.edges[0] is None              # back band open to the rear
    assert {'robot6', 'robot7'} <= plan.departed                              # timed out: they join exploring


def test_rear_creep_without_wall_in_sight_reports_not_seen():
    plan = Sim(front=18.0, rear=-60.0, lidar=True).run(80)
    by = {e['robot']: e for e in ends(plan)}
    assert by['robot7']['why'] == 'not_seen' and by['robot7']['lower_bound']


def test_no_redivision_when_max_is_zero():
    plan = Sim(max_redivisions=0).run(200)
    assert [e['kind'] for e in divides(plan)] == ['provisional']


def test_single_robot_does_not_measure():
    plan = sd.DivisionPlan(column(1), 0, names(1))
    assert plan.runs == {} and plan.measuring() == [] and not plan.startup()


def test_lateral_readings_at_max_range_are_not_walls():
    plan = sd.DivisionPlan(column(3), 0, names(3))
    plan.on_extent({'robot': 'robot1', 'u': 0.0, 'v': 0.0,
                    'wall_m': {'ahead': None, 'behind': None, 'left': 11.9, 'right': 3.0}, 'travel_m': {}})
    assert plan.v_left is None and plan.v_right == pytest.approx(-3.0) and plan.v_split() is None


def test_bad_parameters_refused():
    with pytest.raises(ValueError):
        sd.DivisionPlan(column(7), 0, names(7), rear_report_timeout_s=0.0)
    with pytest.raises(ValueError):
        sd.DivisionPlan(column(7), 0, names(7), max_redivisions=-1)
    with pytest.raises(ValueError):
        sd.DivisionPlan(column(7), 0, names(7), follow_clear_m=0.0)
    with pytest.raises(ValueError):
        sd.DivisionState(names(7), 3, done_unknown_frac=0.0)


# ------------------------------------------------------------ DivisionState: fix 1 (DONE)
def state_of(d, done_ticks=3, frac=sd.DEFAULT_DONE_UNKNOWN_FRAC, **kw):
    """The dispatch tests below were written for the rule before 2026-12-21 evening: help_mode 'share', no
    done-after-stalls. The leader mode has its own tests (test_leader_orders.py)."""
    kw.setdefault('help_mode', 'share')
    kw.setdefault('done_after_stalls', 0)
    st = sd.DivisionState(names(7), done_ticks, frac, **kw)
    assert st.set_division(d)
    return st


def finished_plan():
    return Sim().run(200)


def centre_xy(plan, st, k):
    u0, u1, v0, v1 = st.box(k)
    return plan.div.frame.xy(0.5 * (u0 + u1), 0.5 * (v0 + v1))


def test_packed_column_at_t0_never_done():
    """The depot-run failure: robots packed in the 0.8 m column, no reachable frontier, nothing unknown counted:
    still never DONE while the start-up runs."""
    sim = Sim(gap=PACKED)
    sim.plan.start(0.0)
    d = sim.plan.to_json(0.0)
    assert d['startup']
    st = state_of(d, done_ticks=1)
    poses = {r: p for r, p in zip(names(7), column(7, PACKED), strict=True)}
    for _ in range(200):
        assert st.update({k: False for k in range(st.n)}, poses, {}) == []
    assert st.done == set()


def test_not_done_before_its_robot_has_been_inside():
    plan = finished_plan()
    st = state_of(plan.to_json(), done_ticks=1)
    for _ in range(20):                                                       # no robot pose known: no visit
        st.update({k: False for k in range(st.n)}, {}, {})
    assert st.done == set()


def test_not_done_while_unknown_above_threshold():
    plan = finished_plan()
    st = state_of(plan.to_json(), done_ticks=1, frac=0.2)
    k = st.working['robot7']
    inside = {'robot7': (*centre_xy(plan, st, k), 0.0)}
    area = st.box_area(k)
    for _ in range(5):
        st.update({k: False}, inside, {k: 0.5 * area})                       # half unknown
    assert k not in st.done and st.unknown_frac[k] == pytest.approx(0.5)
    st.update({k: False}, inside, {k: 0.1 * area})
    assert k in st.done


def test_no_reachable_frontier_alone_is_not_done():
    plan = finished_plan()
    st = state_of(plan.to_json(), done_ticks=1)
    k = st.working['robot7']
    inside = {'robot7': (*centre_xy(plan, st, k), 0.0)}
    st.update({k: False}, inside, {k: st.box_area(k)})                        # all unknown, no frontier
    assert k not in st.done


def test_reachable_frontier_keeps_region_open():
    plan = finished_plan()
    st = state_of(plan.to_json(), done_ticks=2)
    k = st.working['robot7']
    inside = {'robot7': (*centre_xy(plan, st, k), 0.0)}
    for _ in range(10):
        st.update({k: True}, inside, {})
    assert k not in st.done


# ------------------------------------------------------------ DivisionState: fix 2 (dispatch)
def finish(st, robot, plan):
    """Mark the robot's working region done (visited, no frontier, nothing unknown)."""
    k = st.working[robot]
    st.update({k: False}, {robot: (*centre_xy(plan, st, k), 0.0)}, {})
    assert k in st.done
    return k


def test_two_finished_robots_go_to_two_different_regions():
    plan = finished_plan()
    st = state_of(plan.to_json(), done_ticks=1)
    k6, k7 = st.working['robot6'], st.working['robot7']
    un = {k: 100.0 - k for k in range(st.n)}
    un[k6] = un[k7] = 0.0
    poses = {r: (*centre_xy(plan, st, st.working[r]), 0.0) for r in ('robot6', 'robot7')}
    sw = st.update({k6: False, k7: False}, poses, un)
    to = {s['robot']: s['to'] for s in sw}
    assert set(to) == {'robot6', 'robot7'} and to['robot6'] != to['robot7']
    for k in range(st.n):
        assert len(st.helpers(k)) <= 1


def test_max_helpers_1_keeps_one_helper_per_region_then_redispatched():
    """The rule before 2026-12-21 (div_max_helpers:=1)."""
    plan = finished_plan()
    st = state_of(plan.to_json(), done_ticks=1, max_helpers=1)
    # every region but two done; robots 6 and 7 finish: one region each; robot5 then has no free region
    keep = [st.working['robot1'], st.working['robot2']]
    st.done = {k for k in range(st.n) if k not in keep}
    st.visited = set(range(st.n))
    sw = st.update({}, {}, {k: 10.0 for k in keep})
    helpers = {k: st.helpers(k) for k in keep}
    assert all(len(h) <= 1 for h in helpers.values())
    waiting = [s['robot'] for s in sw if s['to'] is None]
    assert waiting and all(st.working[r] is None for r in waiting)
    # a helper's region gets done: the waiting robots are dispatched to the region that is still open
    h = helpers[keep[0]][0] if helpers[keep[0]] else None
    st.done.add(keep[0])
    if h is not None:
        st.working[h] = keep[0]
    sw2 = st.update({}, {}, {keep[1]: 10.0})
    assert all(len(st.helpers(k)) <= 1 for k in range(st.n))
    assert any(s['to'] is None or s['to'] == keep[1] for s in sw2)


def two_open(st):
    """Every region done but the owners' of robot1 and robot2; robots 3-7 have finished theirs."""
    keep = [st.working['robot1'], st.working['robot2']]
    st.done = {k for k in range(st.n) if k not in keep}
    st.visited = set(range(st.n))
    return keep


def test_no_robot_parks_while_two_open_regions_have_room():
    """rearfix run 2026-12-21: robots 5/7 (123-137 s) and 1/3 (244-261 s) idle, "every open region has a helper".
    With the default div_max_helpers 2, idle robots share the open regions, the largest share first."""
    plan = finished_plan()
    st = state_of(plan.to_json(), done_ticks=1)
    keep = two_open(st)
    sw = st.update({}, {}, {keep[0]: 80.0, keep[1]: 40.0})
    for k in keep:
        assert len(st.helpers(k)) <= sd.DEFAULT_MAX_HELPERS
    shared = [s for s in sw if s.get('shared')]
    assert shared and all(s['share_m2'] >= sd.DEFAULT_SHARE_MIN_M2 for s in shared)
    first_helpers = [s for s in sw if s['to'] is not None and not s.get('shared')]
    assert {s['to'] for s in first_helpers} == set(keep)               # first helpers spread, one per region
    # 80 m2: owner + 2 helpers = 26.7 m2 each; 40 m2: owner + 1 helper = 20 m2 each, a 3rd robot 13.3 m2 -> both full
    assert len(st.helpers(keep[0])) == 2 and len(st.helpers(keep[1])) == 2
    parked = [s['robot'] for s in sw if s['to'] is None]
    assert len(parked) == 5 - 4


def test_no_second_helper_where_too_little_is_left():
    plan = finished_plan()
    st = state_of(plan.to_json(), done_ticks=1)
    keep = two_open(st)
    sw = st.update({}, {}, {keep[0]: 25.0, keep[1]: 12.0})        # 2nd helper: 25 / 3 = 8.3, 12 / 3 = 4 < 10
    assert not [s for s in sw if s.get('shared')]
    assert all(len(st.helpers(k)) == 1 for k in keep)


def test_second_helper_goes_to_the_largest_share():
    plan = finished_plan()
    st = state_of(plan.to_json(), done_ticks=1, max_helpers=2, share_min_m2=0.0)
    keep = two_open(st)
    sw = st.update({}, {}, {keep[0]: 30.0, keep[1]: 90.0})
    shared = [s for s in sw if s.get('shared')]
    assert shared[0]['to'] == keep[1]                               # 90 / 3 = 30 > 30 / 3 = 10


def test_bad_dispatch_parameters_refused():
    with pytest.raises(ValueError):
        sd.DivisionState(names(7), 3, max_helpers=0)
    with pytest.raises(ValueError):
        sd.DivisionState(names(7), 3, share_min_m2=-1.0)


def test_ties_go_to_the_nearer_region():
    plan = finished_plan()
    st = state_of(plan.to_json(), done_ticks=1)
    k7 = st.working['robot7']
    un = {k: 50.0 for k in range(st.n)}
    un[k7] = 0.0
    pose = {'robot7': (*centre_xy(plan, st, k7), 0.0)}
    sw = st.update({k7: False}, pose, un)
    to = sw[0]['to']
    others = [k for k in st.open_regions() if not st.helpers(k) or st.helpers(k) == ['robot7']]
    assert st.distance(pose['robot7'], to) == pytest.approx(min(st.distance(pose['robot7'], k) for k in others))


def test_redivision_resets_state_same_division_does_not():
    plan = finished_plan()
    st = state_of(plan.to_json(1.0))
    st.done.add(0)
    assert not st.set_division(plan.to_json(2.0)) and 0 in st.done
    moved = plan.to_json(3.0)
    moved['v_split'] += 1.5
    assert st.set_division(moved) and st.done == set() and st.visited == set()


def test_state_maps_owners_and_leaves_free_side_open():
    plan = finished_plan()
    st = state_of(plan.to_json())
    regions = plan.to_json()['regions']
    assert st.n == len(regions) == 8
    free = [k for k, n in enumerate(st.region_names) if regions[n]['owner'] == sd.FREE]
    assert len(free) == 1 and free[0] not in st.working.values()


def test_state_sector_of_matches_division():
    plan = finished_plan()
    st = state_of(plan.to_json())
    for u in np.linspace(REAR + 0.5, FRONT - 0.5, 23):
        for v in (-6.0, -1.2, -0.9, 3.0):
            x, y = plan.div.frame.xy(u, v)
            assert st.region_names[st.sector_of(x, y)] == plan.div.region_of_point(x, y)


def test_inner_margin_stripes_order_outward():
    plan = finished_plan()
    st = state_of(plan.to_json())
    vs = plan.div.v_split
    near = st.stripe('robot2', *plan.div.frame.xy(5.0, vs - 0.5))
    far = st.stripe('robot2', *plan.div.frame.xy(5.0, vs - 5.5))
    assert near == 0 and far > near


def test_unknown_by_region_counts_only_inside_the_hall_box():
    plan = finished_plan()
    st = state_of(plan.to_json())
    rng = np.random.default_rng(0)
    u = rng.uniform(REAR - 5, FRONT + 5, 600)                                  # some cells outside the walls
    v = rng.uniform(RIGHT - 5, LEFT + 5, 600)
    xy = np.array([plan.div.frame.xy(a, b) for a, b in zip(u, v, strict=True)])
    got = sd.unknown_by_region_id(st, xy[:, 0], xy[:, 1], 0.25)
    want = {}
    for (x, y), a, b in zip(xy, u, v, strict=True):
        k = st.sector_of(x, y)
        u0, u1, v0, v1 = st.box(k)
        if u0 <= a < u1 and v0 <= b < v1:
            want[k] = want.get(k, 0.0) + 0.25
    assert {k: a for k, a in got.items() if a} == pytest.approx(want)


def test_refused_leader_step_is_shortened_in_the_plan():
    """r3b: the leader's refused step must not come back unchanged."""
    sim = Sim(gap=PACKED, front=60.0, lidar=True)
    sim.plan.start(0.0)
    sim.plan.tick(0.0, sim.poses, {'robot1'}, {'robot1': 'IDLE'})
    first = sim.plan.targets['robot1']
    sim.plan.on_goal('robot1', 99, first['seq'])
    sim.plan.on_result('robot1', 99, 'REJECTED', 1.0)
    sim.plan.tick(2.0, sim.poses, {'robot1'}, {'robot1': 'IDLE'})
    second = sim.plan.targets['robot1']
    assert second['seq'] != first['seq'] and second['u'] < first['u']


def test_launch_groups_rear_back_and_followers_forward():
    """The launch's split: rear group backs out, robots 2-5 creep forward, the leader drives its start-up."""
    start = column(7, PACKED)
    groups = sd.Division(start, 0, names(7), 'higher').groups
    rear = set(groups[0])
    follow = set(names(7)) - rear - {'robot1'}
    assert rear == {'robot6', 'robot7'} and follow == {'robot2', 'robot3', 'robot4', 'robot5'}


def test_blocker_named_in_a_parked_conflict():
    assert sd.blocker_of('parked conflict with robot6 at [-6.73, -0.37] (dt None s)') == 'robot6'
    assert sd.blocker_of('path too narrow or through unknown') is None and sd.blocker_of(None) is None


def test_make_way_moves_the_blocker_aside_and_ahead_inside_the_hall():
    """r3c: robot7 at the rear wall, robot6 parked 0.7 m in front of it, robot7's goal ahead."""
    plan = finished_plan()
    st = state_of(plan.to_json())
    f = plan.div.frame
    b6, b7 = f.xy(-23.0, -1.0), f.xy(-25.0, -1.0)
    goal = f.xy(5.0, -1.0)
    x, y, _ = sd.make_way_target(st, 'robot6', b6, b7, goal, 3.0)
    u, v = f.uv(x, y)
    side = st.region(st.working['robot6'])['side']
    assert u == pytest.approx(-20.0)                                          # ahead, toward the blocked goal
    assert v == pytest.approx(-1.0 + (3.0 if side == 'left' else -3.0))       # aside, to its own region's side
    b = plan.to_json()['box']                                                 # never outside the measured hall
    xw, yw, _ = sd.make_way_target(st, 'robot6', f.xy(b['u_front'] - 0.5, b['v_left'] - 0.5), b7,
                                   f.xy(b['u_front'], 0.0), 3.0)
    uw, vw = f.uv(xw, yw)
    assert uw <= b['u_front'] - sd.MAKE_WAY_WALL_MARGIN_M + 1e-6
    assert b['v_right'] + sd.MAKE_WAY_WALL_MARGIN_M - 1e-6 <= vw <= b['v_left'] - sd.MAKE_WAY_WALL_MARGIN_M + 1e-6


# ------------------------------------------------------------ night run 2026-12-21: the division waited for robot6
def test_division_does_not_wait_for_the_rear_robot_that_cannot_see_the_wall():
    """robot6 looks at robot7's back and cannot see the rear wall; the division waits only for robot7 (the
    rearmost) and the seen front, not for robot6's timeout."""
    sim = Sim(gap=PACKED, front=22.0, rear=-7.7, lidar=True)
    creep = sim.creep

    def creep_but_robot6_stays_in_boot():                      # as in the night run: robot6 never left BOOT
        creep()
        sim.states['robot6'] = 'BOOT'
    sim.creep = creep_but_robot6_stays_in_boot
    sim.plan.start(0.0)
    for _ in range(200):
        sim.step()
        if sim.plan.redivisions:
            break
    re = [e for e in divides(sim.plan) if e['kind'] == 'redivision']
    assert re and re[0]['t'] < sd.DEFAULT_REAR_REPORT_TIMEOUT_S             # no 90 s wait
    assert 'robot7' in re[0]['rear_reports'] and 'robot6' not in re[0]['rear_reports']
    assert re[0]['u_rear'] is not None and re[0]['rear_timeout'] is False


def _stalled_unvisited(abs_m2, unknown_m2):
    """A region with no reachable frontier, never visited (no pose), little unknown left."""
    plan = finished_plan()
    st = state_of(plan.to_json(), done_ticks=1, done_stalled_unknown_m2=abs_m2)
    k = st.working['robot7']
    for _ in range(3):
        st.update({k: False}, {}, {k: unknown_m2})
    return st, k


def test_option_b_off_by_default_keeps_unvisited_region_stalled():
    """Regression (helpers2 2026-12-21): with the default 0.0 a stalled, unvisited region with 1 m2 unknown is
    never DONE: the owner's rule unchanged."""
    st, k = _stalled_unvisited(sd.DEFAULT_DONE_STALLED_UNKNOWN_M2, 1.0)
    assert sd.DEFAULT_DONE_STALLED_UNKNOWN_M2 == 0.0
    assert k not in st.done and k in st.stalled


def test_option_b_closes_stalled_region_with_small_unknown():
    st, k = _stalled_unvisited(3.0, 1.0)
    assert k in st.done and k not in st.stalled and st.done_by[k] == 'small_unknown'


def test_option_b_keeps_region_open_at_or_above_threshold():
    st, k = _stalled_unvisited(3.0, 3.0)
    assert k not in st.done and k in st.stalled


def test_option_b_needs_no_reachable_frontier():
    plan = finished_plan()
    st = state_of(plan.to_json(), done_ticks=1, done_stalled_unknown_m2=3.0)
    k = st.working['robot7']
    for _ in range(5):
        st.update({k: True}, {}, {k: 0.5})                                   # a reachable frontier is left
    assert k not in st.done


def test_option_b_not_during_startup():
    sim = Sim(gap=PACKED)
    sim.plan.start(0.0)
    st = state_of(sim.plan.to_json(0.0), done_ticks=1, done_stalled_unknown_m2=3.0)
    for _ in range(20):
        st.update({k: False for k in range(st.n)}, {}, {})
    assert st.done == set()


def test_option_b_negative_refused():
    with pytest.raises(ValueError):
        sd.DivisionState(names(7), 1, 0.2, done_stalled_unknown_m2=-1.0)


def test_owner_rule_records_done_by():
    plan = finished_plan()
    st = state_of(plan.to_json(), done_ticks=1, done_stalled_unknown_m2=3.0)
    k = st.working['robot7']
    inside = {'robot7': (*centre_xy(plan, st, k), 0.0)}
    st.update({k: False}, inside, {k: 0.1 * st.box_area(k)})
    assert k in st.done and st.done_by[k] == 'owner_rule'


def test_a_leader_that_drove_back_past_the_start_does_not_stop_the_program():
    """Offline mission 2026-12-25 (warehouse, V start, seed 2): cameras, everybody explores everywhere, the leader stood behind the rearmost start place as the
    waiting time for the rear report was over. 'timeout fallback needs u_known_rear behind u_front' ended the program."""
    sim = Sim(gap=PACKED, front=60.0, rear=-60.0, lidar=True, rear_moves=False, run_kw={'max_run_m': 4.0})
    sim.run(5)
    before = dict(sim.plan.div.regions)
    sim.plan.u_front_seen = None
    sim.plan.runs['robot1'].cancel('test')
    sim.move_to_u('robot1', sim.plan.div.u_known_rear - 20.0)
    sim.plan._maybe_redivide(1e4, sim.poses)
    assert sim.plan.div.regions == before and sim.plan.redivisions == 0
