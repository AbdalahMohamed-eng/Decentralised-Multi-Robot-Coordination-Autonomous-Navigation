"""Gazebo scenarios for numeric formation commands (used through probe.py). Commands go through the
real service; verdicts use Gazebo ground truth."""
import math
import time

from langrobot_msgs.msg import FormationStatus
from langrobot_msgs.srv import SetFormation

from probe import FOLLOWERS, LATCHED, ROBOTS
from probe_faults import start_driving
from probe_safety import _radio, states, watch_motion

FAR_WALL = (10.5, 0.0)      # inside the SLAM raster range (10 m) once the leader is at x >= 0.5


def ready_observed(n):
    """Formation ready AND the documented precondition of a formation change: the straight ahead of the
    leader is KNOWN free in the live SLAM map. At the warehouse spawn the aisle ahead returns no LiDAR echo
    (Gazebo diagnostic G11_diag_ahead: 17 of 40 beams within +-20 deg are inf) and SLAM traces no free
    space along such beams, nor adds scans while the leader stands still, so every change was refused.
    A wall 10.5 m ahead gives the beams an echo; the column then drives 2.5 m so SLAM integrates scans.
    The corridor check itself is unchanged."""
    ok = bool(n.spawn_box('far_wall', *FAR_WALL, sx=0.3, sy=4.0, h=1.0)[0])
    ok = start_driving(n, (2.5, 0.0, 0.0), 0.0) and ok
    ok = ok and n.wait_for(lambda: n.gt['leader'][0] > 2.0 and n.speed('leader') < 0.02, 150, 'leader stopped at 2.5 m')
    n.spin(8.0)                                  # SLAM map update + followers settle
    return ok


class Formations:
    def __init__(self, n):
        self.n, self.status, self.log = n, None, []
        n.create_subscription(FormationStatus, '/langrobot/formation_status', self._on, LATCHED)
        self.cli = n.create_client(SetFormation, '/langrobot/set_formation')

    def _on(self, m):
        if not self.log or self.log[-1][1] != m.state:
            self.log.append((round(self.n.now(), 1), m.state, m.reason))
        self.status = m

    def command(self, number, **kw):
        wall = time.time()
        while not self.cli.service_is_ready() and time.time() - wall < 30:
            self.n.spin(0.1)
        fut = self.cli.call_async(SetFormation.Request(formation_id=number, **kw))
        while not fut.done() and time.time() - wall < 60:
            self.n.spin(0.05)
        r = fut.result()
        return {'accepted': r.accepted, 'reason': r.reason, 'id': r.request_id}

    def wait(self, states_, timeout):
        end = self.n.now() + timeout
        while self.n.now() < end:
            self.n.spin(0.1)
            if self.status is not None and self.status.state in states_:
                return self.status.state
        return None if self.status is None else self.status.state


def gaps(n):
    return [round(math.hypot(n.gt[a][0] - n.gt[b][0], n.gt[a][1] - n.gt[b][1]), 3) for a, b in zip(ROBOTS, ROBOTS[1:], strict=False)]


def transition(n, f, number, expect, already=None, **kw):
    t0, w0, x0 = n.now(), time.time(), n.gt['leader'][0]
    o = {'formation': number, 'command': already or f.command(number, **kw)}
    if not o['command']['accepted']:
        o['pass'] = False
        return o
    o['end_state'] = f.wait(('FORMATION_ACTIVE', 'TRANSITION_FAILED', 'SAFE_STOP'), 150)
    n.spin(1.0)
    o.update(transition_sim_s=round(n.now() - t0, 1), wall_s=round(time.time() - w0, 1),
             leader_travel_m=round(n.gt['leader'][0] - x0, 2), gaps_ground_truth_m=gaps(n),
             max_gap_error_m=round(max(abs(g - e) for g, e in zip(gaps(n), expect, strict=False)), 3),
             max_heading_error_rad=round(max(abs(n.gt[r][2] - n.gt['leader'][2]) for r in FOLLOWERS), 3),
             min_pair_centre_m=round(n.min_pair, 3), swarm=n.fleet.get('swarm'),
             formation_integrity=(n.fleet.get('formation') or {}).get('state'),
             safety_stops=sum(1 for t, _, s, _ in n.safety_log if t >= t0 and s == 3))
    o['pass'] = o['end_state'] == 'FORMATION_ACTIVE' and o['max_gap_error_m'] < 0.2 and not n.collisions \
        and o['swarm'] == 'RUN'
    print(o, flush=True)
    return o


COLUMN = [0.8] * 6
TEAMS = [0.8, 0.8, 1.6, 0.8, 0.8, 0.8]


def sc_form_basic(n, args):
    """Invalid and unsupported commands, dry run, then column -> two teams -> column -> spacing 1.0."""
    res = {'ready': ready_observed(n)}
    f = Formations(n)
    res['invalid_number'] = f.command(9)
    res['invalid_parameter'] = f.command(0, spacing=0.3)
    res['unsupported_lanes'] = f.command(4)
    res['dry_run_only'] = {k: f.command(k, dry_run=True) for k in (1, 2, 4)}
    res['dry_run_circle'] = res['dry_run_only'][2]
    res['dry_run_grid_3x3'] = f.command(1, rows=3, cols=3, dry_run=True)
    res['dry_run_invalid_grid_4_cols'] = f.command(1, rows=2, cols=4, dry_run=True)
    res['no_motion_after_rejections'] = watch_motion(n, 3.0)
    first = f.command(3)
    res['command_during_planning'] = f.command(0)          # sent immediately after an accepted one
    res['duplicate_command'] = f.command(3)
    res['to_two_teams'] = transition(n, f, 3, TEAMS, already=first)
    res['back_to_column'] = transition(n, f, 0, COLUMN)
    res['column_1.0'] = transition(n, f, 0, [1.0] * 6, spacing=1.0)
    res['states'] = f.log
    res['dry_run_is_not_motion'] = 'dry-run results only validate geometry; nothing moved for 1, 2, 4'
    res['pass'] = (not res['command_during_planning']['accepted'] and not res['duplicate_command']['accepted']
                   and all(v['accepted'] for v in res['dry_run_only'].values())
                   and res['dry_run_grid_3x3']['accepted'] and not res['dry_run_invalid_grid_4_cols']['accepted']
                   and not res['invalid_number']['accepted'] and not res['invalid_parameter']['accepted']
                   and not res['unsupported_lanes']['accepted'] and res['dry_run_circle']['accepted']
                   and res['no_motion_after_rejections']['all_still']
                   and all(res[k]['pass'] for k in ('to_two_teams', 'back_to_column', 'column_1.0')))
    return res


def _interrupted(n, inject, restore, label):
    res = {'ready': ready_observed(n)}
    f = Formations(n)
    res['command'] = f.command(3)
    f.wait(('TRANSITIONING', 'ALIGNING'), 30)
    n.spin(2.0)
    inject()
    n.spin(5.0)
    res['formation_state'] = f.status.state
    res['swarm'] = n.fleet.get('swarm')
    res['states'] = states(n)
    res['held'] = watch_motion(n, 5.0)
    res['command_while_stopped'] = f.command(3)
    if restore:
        restore()
        n.spin(5.0)
    res['recovered'] = n.recover()
    res['no_motion_after_resume'] = watch_motion(n, 4.0)
    f.wait(('TRANSITION_FAILED', 'FORMATION_ACTIVE'), 10)
    n.spin(4.0)
    res['retry'] = transition(n, f, 3, TEAMS)
    res['log'] = f.log
    res['pass'] = (res['command']['accepted'] and res['formation_state'] in ('SAFE_STOP', 'TRANSITION_FAILED')
                   and res['swarm'] in ('HELD', 'ESTOP') and res['held']['all_still']
                   and not res['command_while_stopped']['accepted'] and res['recovered']
                   and res['no_motion_after_resume']['all_still'] and res['retry']['pass'] and not n.collisions)
    print(label, res['pass'], flush=True)
    return res


def sc_form_estop(n, args):
    return _interrupted(n, n.estop, None, 'estop')


def sc_form_comm(n, args):
    return _interrupted(n, lambda: _radio(n, ['follower_4'], 1.0), lambda: _radio(n, ['follower_4'], 0.0), 'comm')


def sc_form_blocked(n, args):
    """A follower is blocked during a transition; the obstacle is removed after the swarm is held."""
    res = {'ready': ready_observed(n)}
    f = Formations(n)
    res['command'] = f.command(0, spacing=1.0)
    res['complete_open'] = f.wait(('FORMATION_ACTIVE',), 120)
    x, y, yaw = n.ahead('follower_3', 0.12)
    res['command_close'] = f.command(0)
    n.spawn_box('blk', x, y, 0.08, 0.2, yaw=yaw)
    res['end_state'] = f.wait(('TRANSITION_FAILED', 'SAFE_STOP', 'FORMATION_ACTIVE'), 100)
    n.spin(3.0)
    res['swarm'] = n.fleet.get('swarm')
    res['held'] = watch_motion(n, 4.0)
    res['contact'] = bool(n.contacts)
    n.remove('blk')
    n.spin(2.0)
    res['recovered'] = n.recover()
    n.spin(15.0)
    res['retry'] = transition(n, f, 0, COLUMN)
    res['log'] = f.log
    res['pass'] = (res['complete_open'] == 'FORMATION_ACTIVE' and res['end_state'] != 'FORMATION_ACTIVE'
                   and res['swarm'] == 'HELD' and res['held']['all_still'] and not res['contact']
                   and res['recovered'] and res['retry']['pass'] and not n.collisions)
    return res


SCENARIOS = {'form_basic': sc_form_basic, 'form_estop': sc_form_estop, 'form_comm': sc_form_comm,
             'form_blocked': sc_form_blocked}
