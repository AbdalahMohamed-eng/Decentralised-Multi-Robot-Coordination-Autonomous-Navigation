"""Formation-integrity scenarios (used through probe.py). The column drives; follower(s) are blocked
by boxes that appear just ahead of them after the leader has passed. Everything is measured on
Gazebo ground truth: leader travel, maximum separation, time per formation state, stopping
distances, reassembly time and the final slot order."""
import math
import os
import signal

from probe import FOLLOWERS, ROBOTS, SENSORS
from probe_faults import send_goal, start_driving, start_positioning
from probe_safety import ADAPTER, states, watch_motion, _radio

FAR_GOAL = (7.0, 0.0, 0.0)          # inside the early SLAM costmap (12 m was "out of costmap")


class Meter:
    def __init__(self, n, victims):
        self.n, self.victims = n, victims
        self.t0 = n.now()
        self.leader0 = n.gt['leader'][:2]
        self.max_gap = {r: 0.0 for r in FOLLOWERS}
        self.max_lag = {r: 0.0 for r in FOLLOWERS}
        self.time_in = {}
        self.log, self.last = [], n.now()

    def sample(self):
        n = self.n
        t = n.now()
        state = (n.fleet.get('formation') or {}).get('state', '?')
        self.time_in[state] = self.time_in.get(state, 0.0) + t - self.last
        self.last = t
        if not self.log or self.log[-1][1] != state:
            self.log.append((round(t - self.t0, 2), state))
        for i, r in enumerate(FOLLOWERS):
            a, b = n.gt[ROBOTS[i]], n.gt[r]
            self.max_gap[r] = max(self.max_gap[r], math.hypot(a[0] - b[0], a[1] - b[1]))
            if r in n.fstate:
                self.max_lag[r] = max(self.max_lag[r], n.fstate[r][0].along_track_error)

    def run(self, dur, until=None):
        end = self.n.now() + dur
        while self.n.now() < end:
            self.n.spin(0.1)
            self.sample()
            if until and until():
                return True
        return False

    def report(self):
        n = self.n
        return {'leader_travel_m': round(n.travelled('leader', self.t0), 3),
                'max_consecutive_gap_m': round(max(self.max_gap.values()), 3),
                'max_along_lag_m': round(max(self.max_lag.values()), 3),
                'time_in_formation_state_s': {k: round(v, 1) for k, v in self.time_in.items()},
                'formation_state_log': self.log,
                'distance_travelled_after_injection_m': {r: round(n.travelled(r, self.t0), 3) for r in ROBOTS}}


def formation(n):
    return (n.fleet.get('formation') or {}).get('state')


def block(n, victim, name, ahead=0.22):
    x, y, yaw = n.ahead(victim, ahead)
    n.spawn_box(name, x, y, 0.1, 0.2, yaw=yaw)


def slots_ok(n):
    """Column order on ground truth: every robot behind the one in the slot ahead, spacing 0.8 +/- 0.2."""
    out = []
    for a, b in zip(ROBOTS, ROBOTS[1:]):
        p, q = n.gt[a], n.gt[b]
        ahead = (p[0] - q[0]) * math.cos(q[2]) + (p[1] - q[1]) * math.sin(q[2])
        out.append(0.6 <= math.hypot(p[0] - q[0], p[1] - q[1]) <= 1.0 and ahead > 0.4)
    return all(out)


def _run(n, victims, goal=FAR_GOAL, remove_after=6.0, hold_expected=False, during=None, drive=6.0,
         degraded=False, ahead=0.22):
    res = {'driving': start_driving(n, goal, drive), 'victims': victims}
    if degraded:
        n.set_param('/fleet_monitor', 'integrity.allow_degraded', True)
    m = Meter(n, victims)
    for k, v in enumerate(victims):
        block(n, v, f'blk{k}', ahead)
    stop_d = {}
    m.run(2.0)
    for v in victims:
        stop_d[v] = round(n.travelled(v, m.t0), 3)
    res['victim_stopping_distance_m'] = stop_d
    t_wait = next((t for t, s in m.log if s == 'WAITING'), None)
    res['leader_wait_after_injection_s'] = t_wait
    if during:
        res['during'] = during(n, m)
    if hold_expected:
        m.run(35.0, until=lambda: n.fleet.get('swarm') != 'RUN')
        m.run(3.0)
        res['swarm'] = n.fleet.get('swarm')
        res['hold_after_s'] = round(n.now() - m.t0, 1)
        res['held'] = watch_motion(n, 5.0)
        m.sample()
        res['at_hold'] = m.report()
        res['blocked_min_clearance_m'] = {v: round(n.min_clear.get((v, f'blk{k}'), math.inf), 3)
                                          for k, v in enumerate(victims)}
        # controlled recovery: obstacle removed, operator resumes, goal re-sent on request
        for k in range(len(victims)):
            n.remove(f'blk{k}')
        n.spin(3.0)
        res['no_motion_after_removal_without_operator'] = watch_motion(n, 4.0)
        t_r = n.now()
        res['recovered'] = n.recover()
        ok = m.run(70.0, until=lambda: formation(n) == 'INTACT' and n.fleet.get('swarm') == 'RUN')
        res['reassembly_s'] = round(n.now() - t_r, 1) if ok else None
        n.operator('regoal probe')
        res['moves_again'] = n.wait_for(lambda: n.speed('leader') > 0.1, 40, 'leader moving')
        m.run(20.0)
    else:
        m.run(max(remove_after - 2.0, 0.0))
        res['at_removal'] = m.report()
        res['blocked_min_clearance_m'] = {v: round(n.min_clear.get((v, f'blk{k}'), math.inf), 3)
                                          for k, v in enumerate(victims)}
        for k in range(len(victims)):
            n.remove(f'blk{k}')
        t_r = n.now()
        ok = m.run(70.0, until=lambda: formation(n) == 'INTACT' and n.now() - t_r > 2.0)
        res['reassembly_s'] = round(n.now() - t_r, 1) if ok else None
        res['swarm_after'] = n.fleet.get('swarm')
        res['goal_resumed'] = n.wait_for(lambda: n.speed('leader') > 0.1, 30, 'leader moving') \
            if goal == FAR_GOAL else None
        m.run(20.0)
    res['final'] = m.report()
    res['slots_in_order'] = slots_ok(n)
    res['slot_errors'] = {r: [round(s.along_track_error, 2), round(s.cross_track_error, 2)]
                          for r, (s, _) in sorted(n.fstate.items())}
    res['obstacle_contact'] = n.contacts
    res['collisions'] = n.collisions
    return res


def _verdict(res, hold):
    base = res['driving'] and not res['collisions'] and not res['obstacle_contact'] and res['slots_in_order'] \
        and res['reassembly_s'] is not None
    at = res['at_hold' if hold else 'at_removal']
    base = base and at['leader_travel_m'] < 1.2            # the leader must not run away
    if hold:
        return bool(base and res['swarm'] == 'HELD' and res['held']['all_still'] and res['recovered']
                    and res['no_motion_after_removal_without_operator']['all_still'])
    return bool(base and res['swarm_after'] == 'RUN' and res['goal_resumed'] is not False)


def _scenario(name, victims, hold=False, **kw):
    def sc(n, args):
        res = _run(n, victims, hold_expected=hold, **kw)
        res['pass'] = _verdict(res, hold)
        print(name, 'pass', res['pass'], flush=True)
        return res
    return sc


def sc_f_comm(n, args):
    """Blocked follower then loses communication."""
    def during(n, m):
        _radio(n, ['follower_3'], 1.0)
        m.run(4.0)
        o = {'swarm': n.fleet.get('swarm'), 'state': states(n).get('follower_3')}
        _radio(n, ['follower_3'], 0.0)
        m.run(5.0)
        return o
    res = _run(n, ['follower_3'], hold_expected=True, during=during)
    res['pass'] = _verdict(res, True) and res['during']['state'] == 'COMMUNICATION_LOST' and res['during']['swarm'] == 'HELD'
    return res


def sc_f_localisation(n, args):
    """Blocked follower then suffers a localisation failure (position correction jumps)."""
    from geometry_msgs.msg import TransformStamped

    def during(n, m):
        last = {}
        sub = n.create_subscription(TransformStamped, '/langrobot/follower_3/map_to_odom',
                                    lambda x: last.__setitem__('m', x), 10)
        n.wait_for(lambda: 'm' in last, 10, 'correction')
        n.destroy_subscription(sub)
        import copy
        bad = copy.deepcopy(last['m'])
        bad.transform.translation.y += 1.5
        n.kill(signal.SIGKILL, 'sim_positioning', '--ros-args')
        others = start_positioning(n, [f for f in FOLLOWERS if f != 'follower_3'], 'pos_others.log')
        pub = n.create_publisher(TransformStamped, '/langrobot/follower_3/map_to_odom', 10)
        for _ in range(80):
            pub.publish(bad)
            m.run(0.05)
        o = {'swarm': n.fleet.get('swarm'), 'state': states(n).get('follower_3')}
        others.kill()
        n.kill(signal.SIGKILL, 'sim_positioning', '--ros-args')
        start_positioning(n, list(FOLLOWERS), 'pos_all.log')
        m.run(5.0)
        return o
    res = _run(n, ['follower_3'], hold_expected=True, during=during)
    res['pass'] = _verdict(res, True) and res['during']['state'] == 'LOCALISATION_INVALID'
    return res


def sc_f_goal(n, args):
    """The leader is almost at its goal when a follower is blocked."""
    res = {'driving': start_driving(n, (3.0, 0.0, 0.0), 1.0)}
    n.wait_for(lambda: n.gt['leader'][0] > 2.3, 40, 'leader near goal')
    m = Meter(n, ['follower_3'])
    block(n, 'follower_3', 'blk0')
    m.run(30.0, until=lambda: n.fleet.get('swarm') != 'RUN')
    m.run(3.0)
    res['at_hold'] = m.report()
    res['swarm'] = n.fleet.get('swarm')
    res['leader_to_goal_m'] = round(math.hypot(n.gt['leader'][0] - 3.0, n.gt['leader'][1]), 3)
    res['events'] = [e for e in n.events if 'goal' in e or 'FORMATION' in e]
    res['held'] = watch_motion(n, 5.0)
    n.remove('blk0')
    n.spin(2.0)
    t_r = n.now()
    res['recovered'] = n.recover()
    ok = m.run(70.0, until=lambda: formation(n) == 'INTACT')
    res['reassembly_s'] = round(n.now() - t_r, 1) if ok else None
    res['slots_in_order'] = slots_ok(n)
    res['collisions'], res['obstacle_contact'] = n.collisions, n.contacts
    res['pass'] = bool(res['driving'] and res['swarm'] == 'HELD' and res['held']['all_still'] and res['recovered']
                       and ok and res['slots_in_order'] and not n.collisions and not n.contacts)
    return res


def sc_f_degraded(n, args):
    """Permitted degraded operation: only the tail robot may be left behind, for a bounded distance."""
    res = {'driving': start_driving(n, FAR_GOAL, 6.0)}
    n.set_param('/fleet_monitor', 'integrity.allow_degraded', True)
    m = Meter(n, ['follower_6'])
    block(n, 'follower_6', 'blk0')
    res['entered_degraded'] = m.run(15.0, until=lambda: formation(n) == 'DEGRADED')
    t_d = n.now()
    held = m.run(40.0, until=lambda: n.fleet.get('swarm') != 'RUN')
    m.run(3.0)
    res['leader_travel_while_degraded_m'] = round(n.travelled('leader', t_d), 3)
    res['held_at_travel_limit'] = held
    res['report'] = m.report()
    n.remove('blk0')
    n.spin(2.0)
    t_r = n.now()
    res['recovered'] = n.recover()
    ok = m.run(70.0, until=lambda: formation(n) == 'INTACT' and n.fleet.get('swarm') == 'RUN')
    res['reassembly_s'] = round(n.now() - t_r, 1) if ok else None
    res['slots_in_order'] = slots_ok(n)
    res['collisions'], res['obstacle_contact'] = n.collisions, n.contacts
    res['pass'] = bool(res['entered_degraded'] and held and 2.0 < res['leader_travel_while_degraded_m'] < 3.8
                       and res['recovered'] and ok and res['slots_in_order'] and not n.collisions and not n.contacts)
    return res


SCENARIOS = {'f_one': _scenario('F1', ['follower_3']),
             'f_two': _scenario('F2', ['follower_3', 'follower_4']),
             'f_front': _scenario('F3', ['follower_1']),
             'f_rear': _scenario('F4', ['follower_6']),
             'f_indefinite': _scenario('F5', ['follower_3'], hold=True),
             'f_delayed': _scenario('F6', ['follower_2'], remove_after=14.0),
             'f_comm': sc_f_comm, 'f_localisation': sc_f_localisation, 'f_goal': sc_f_goal,
             'f_degraded': sc_f_degraded}
