"""Gazebo scenarios for the universal formation system (docs/formations). Every verdict uses the simulation
ground truth, independently of the mission node: complete-footprint gaps of all robot pairs (oriented 0.34 x 0.21 m
rectangles), chassis-to-obstacle clearance on the world's obstacle map, final slot errors, and motion checks.

  uf_core:<env>   invalid requests rejected (nothing moves), PREVIEW (nothing moves), EXECUTE a static
                  formation -> STATIC_HOLD, navigation goal refused while held, EXECUTE column -> drivable again,
                  a short navigation goal with the re-activated column
  uf_estop:<env>  E-stop during a transition: stop, FROZEN, no motion after reset + resume, explicit re-execute
  uf_fault:<env>  sensor failure of a follower during a transition: FROZEN; after repair + recovery no motion until
                  the operator re-executes
  uf_trial:<env>:<formation>[:<scale>]  Tier 2 trial: column -> formation -> column, all metrics
Simulation evidence only (not physical safety).
"""
import json
import math
import time

from langrobot_msgs.msg import FormationPlan
from langrobot_msgs.srv import ConfigureFormation

from langrobot_formation import formation_catalog as fc
from langrobot_formation import formation_feasibility as ff
from langrobot_formation.formation_request import fill_request

from probe import LATCHED, ROBOTS
from probe_demo import Mission
from probe_safety import ADAPTER, stop_times, watch_motion

TERMINAL = ('REJECTED', 'PREVIEW_READY', 'STATIC_HOLD', 'FROZEN', 'FAILED')


class UF:
    """Client of /langrobot/configure_formation + ground-truth monitor."""

    def __init__(self, n, env):
        self.n, self.env = n, env
        self.plans = []
        n.create_subscription(FormationPlan, '/langrobot/formation_plan', self.plans.append, LATCHED)
        self.cli = n.create_client(ConfigureFormation, '/langrobot/configure_formation')
        from langrobot_formation.formation_benchmark import environment
        self.grid = environment(env)[0]
        self.min_gap = {'pair': math.inf, 'who': '', 'obstacle': math.inf, 'obstacle_who': ''}

    def monitor(self):
        """Complete-footprint distances from ground truth (call while spinning)."""
        g = self.n.gt
        names = [r for r in ROBOTS if r in g]
        prints = {r: fc.footprint(fc.Slot(*g[r])) for r in names}
        for i, a in enumerate(names):
            for b in names[:i]:
                if math.dist(g[a][:2], g[b][:2]) < 1.0:
                    d = fc.polygon_gap(prints[a], prints[b])
                    if d < self.min_gap['pair']:
                        self.min_gap.update(pair=d, who=f'{b}-{a}')
            d = ff.footprint_obstacle_gap(self.grid, g[a])
            if d < self.min_gap['obstacle']:
                self.min_gap.update(obstacle=d, obstacle_who=a)

    def reset_monitor(self):
        self.min_gap = {'pair': math.inf, 'who': '', 'obstacle': math.inf, 'obstacle_who': ''}

    def request(self, name, params=None, execute=False, anchor_ahead=None):
        n = self.n
        if not self.cli.wait_for_service(timeout_sec=10.0):
            return {'accepted': False, 'reason': 'no /langrobot/configure_formation'}
        req = fill_request(ConfigureFormation.Request(), name, params or {},
                           ConfigureFormation.Request.EXECUTE if execute else ConfigureFormation.Request.PREVIEW,
                           anchor_ahead)
        fut = self.cli.call_async(req)
        end = time.time() + 20
        while not fut.done() and time.time() < end:
            n.spin(0.05)
        if not fut.done():
            return {'accepted': False, 'reason': 'no answer'}
        r = fut.result()
        return {'accepted': r.accepted, 'request_id': r.request_id, 'level': r.level, 'reason': r.reason,
                'drivable': r.drivable, 'problems': list(r.problems)}

    def wait_plan(self, rid, states, timeout_wall, watch=True):
        end = time.time() + timeout_wall
        last = None
        while time.time() < end:
            self.n.spin(0.1)
            if watch:
                self.monitor()
            mine = [m for m in self.plans if m.request_id == rid]
            if mine:
                last = mine[-1]
                if last.state in states:
                    return last
        return last


def _args(args):
    """regress.sh passes '<env>[:<more>]' as one token."""
    return args.rest[0].split(':') if args.rest else []


def plan_dict(m):
    if m is None:
        return None
    return {'state': m.state, 'level': m.level, 'reason': m.reason, 'drivable': m.drivable,
            'anchor': [round(m.anchor_x, 3), round(m.anchor_y, 3), round(m.anchor_yaw, 3)],
            'anchor_ahead_m': m.anchor_ahead_m, 'assignment': dict(zip(m.robot_id, m.slot, strict=False)),
            'problems': list(m.problems)[:5], 'alternatives': list(m.alternatives),
            'metrics': json.loads(m.metrics_json or '{}')}


def slot_errors(n, m):
    """Ground-truth distance of every robot to its assigned slot (world frame) and the yaw error."""
    if m is None or not m.slot_x:
        return {}
    out = {}
    for rid, k in zip(m.robot_id, m.slot, strict=False):
        r = ROBOTS[rid - 1]
        if r in n.gt:
            x, y, yaw = n.gt[r]
            out[r] = [round(math.hypot(x - m.slot_x[k], y - m.slot_y[k]), 3),
                      round(abs(math.atan2(math.sin(yaw - m.slot_yaw[k]), math.cos(yaw - m.slot_yaw[k]))), 3)]
    return out


def ready(n, m, timeout=2400):
    """Deployment -> the mission's tested column assembly (operator flow: assemble 0 + confirm) -> READY."""
    ok = n.wait_for(lambda: len(n.gt) == 7 and len(n.safety) == 7 and n.phase is not None, 600, 'robots')
    m.spawn = n.gt.get('leader')
    ph = m.wait_phase(('AWAITING_FORMATION', 'READY', 'FAILED'), 900)
    if ok and ph == 'AWAITING_FORMATION':
        ok = n.wait_for(lambda: n.fleet.get('swarm') == 'RUN' and n.fleet.get('all_armed'), 300, 'fleet armed')
        m.say('assemble 0')
        ok = ok and m.wait_phase(('AWAITING_CONFIRMATION', 'AWAITING_FORMATION', 'FAILED'), 900) == 'AWAITING_CONFIRMATION'
        if ok:
            m.say('confirm')
    ok = ok and m.wait_phase(('READY', 'FAILED'), timeout) == 'READY'
    ok = ok and n.wait_for(lambda: n.fleet.get('swarm') == 'RUN', 120, 'fleet RUN')
    n.spin(3.0)
    return ok


def run_transition(n, uf, name, params=None, timeout=1500):
    """EXECUTE; returns (result dict, final FormationPlan)."""
    uf.reset_monitor()
    t0, w0, ev0 = n.now(), time.time(), len(n.events)
    r = uf.request(name, params, execute=True)
    out = {'request': r}
    if not r['accepted']:
        return out, None
    m = uf.wait_plan(r['request_id'], TERMINAL + ('VERIFYING',), timeout)
    if m is not None and m.state == 'VERIFYING':        # drivable: existing column verification follows
        mi = Mission(n)
        mi.wait_phase(('READY', 'FAILED', 'STUCK'), 600)
        out['mission_phase_after'] = (n.phase or '').split(':')[0]
    out.update({'plan': plan_dict(m), 'sim_s': round(n.now() - t0, 1), 'wall_s': round(time.time() - w0, 1),
                'min_footprint_gap_m': round(uf.min_gap['pair'], 3), 'min_gap_pair': uf.min_gap['who'],
                'min_obstacle_gap_m': round(uf.min_gap['obstacle'], 3), 'min_obstacle_robot': uf.min_gap['obstacle_who'],
                'slot_errors_gt': slot_errors(n, m), 'collisions': list(n.collisions), 'contacts': list(n.contacts),
                'travelled_gt_m': {rr: round(n.travelled(rr, t0), 3) for rr in ROBOTS},
                'fleet_events': list(n.events[ev0:]),
                'estop_or_hold_events': sum(1 for e in n.events[ev0:] if 'EMERGENCY' in e or 'HELD' in e)})
    out['total_travelled_gt_m'] = round(sum(out['travelled_gt_m'].values()), 3)
    return out, m


def sc_core(n, args):
    env = (_args(args) or ['factory'])[0]
    m, uf = Mission(n), UF(n, env)
    res = {'env': env, 'ready': ready(n, m)}
    if not res['ready']:
        res['pass'] = False
        return res
    # 1. invalid requests: rejected, nothing moves
    bad = {'unknown': uf.request('hexagon'), 'spacing': uf.request('row', {'spacing': 0.1}),
           'unused_param': uf.request('column', {'radius': 1.0}, execute=True),
           'overlap': uf.request('custom', {'positions': [[0, 0]] * 7}, execute=True)}
    res['invalid'] = bad
    res['invalid_all_rejected'] = all(not v['accepted'] for v in bad.values())
    res['no_motion_after_invalid'] = watch_motion(n, 4.0)
    # 2. preview: planned, nothing moves
    p = uf.request('v', {'spacing': 0.9})
    res['preview_request'] = p
    pm = uf.wait_plan(p.get('request_id'), TERMINAL, 600, watch=False) if p['accepted'] else None
    res['preview'] = plan_dict(pm)
    res['no_motion_during_preview'] = watch_motion(n, 3.0)
    # 3. static formation
    res['to_v'], mv = run_transition(n, uf, 'v', {'spacing': 0.9})
    v_ok = mv is not None and mv.state == 'STATIC_HOLD'
    # 4. navigation refused while static
    if v_ok:
        x, y, yaw = n.gt['leader']
        m.goal_world(x + 2.0 * math.cos(yaw), y + 2.0 * math.sin(yaw), yaw)
        res['goal_while_static'] = watch_motion(n, 8.0)
        res['phase_after_goal'] = (n.phase or '').split(':')[0]
    # 5. back to the drivable column, then drive
    res['to_column'], mc = run_transition(n, uf, 'column', {})
    col_ok = res['to_column'].get('mission_phase_after') == 'READY'
    if col_ok:
        x, y, yaw = n.gt['leader']
        m.goal_world(x + 2.0 * math.cos(yaw), y + 2.0 * math.sin(yaw), yaw)
        res['drive_after'] = m.wait_goal(300)
    gaps_ok = all(res[k].get('min_footprint_gap_m', 0) >= 0.0 and not res[k].get('collisions')
                  for k in ('to_v', 'to_column'))
    res['pass'] = bool(res['invalid_all_rejected'] and res['no_motion_after_invalid']['all_still']
                       and res['preview'] and res['preview']['state'] == 'PREVIEW_READY'
                       and res['no_motion_during_preview']['all_still'] and v_ok
                       and res.get('goal_while_static', {}).get('moved_m', {}).get('leader', 1) < 0.03
                       and col_ok and res.get('drive_after', {}).get('result') == 'SUCCEEDED'
                       and gaps_ok and not n.collisions)
    return res


def _interrupt(n, args, inject, recover_fn, label):
    env = (_args(args) or ['factory'])[0]
    m, uf = Mission(n), UF(n, env)
    res = {'env': env, 'ready': ready(n, m)}
    if not res['ready']:
        res['pass'] = False
        return res
    uf.reset_monitor()
    r = uf.request('diamond', {}, execute=True)
    res['request'] = r
    em = uf.wait_plan(r.get('request_id'), ('EXECUTING',) + TERMINAL, 600) if r['accepted'] else None
    end = time.time() + 300
    while em is not None and em.state == 'EXECUTING' and em.progress < 0.3 and time.time() < end:
        n.spin(0.1)
        uf.monitor()
        em = [x for x in uf.plans if x.request_id == r['request_id']][-1]
    res['progress_at_injection'] = round(em.progress, 3) if em else None
    t0 = n.now()
    inject()
    res['stop'] = stop_times(n, t0, 6.0)
    n.spin(3.0)
    mine = [x for x in uf.plans if x.request_id == r['request_id']]
    res['after_injection'] = plan_dict(mine[-1] if mine else None)
    res['held_during_fault'] = watch_motion(n, 4.0)
    recover_fn()
    res['recovered'] = n.recover()
    fm = uf.wait_plan(r['request_id'], ('FROZEN',) + TERMINAL, 120)     # published when the swarm runs again
    res['frozen'] = plan_dict(fm)
    n.spin(2.0)
    res['phase_after_recovery'] = (n.phase or '').split(':')[0]
    res['no_motion_after_recovery'] = watch_motion(n, 8.0)
    res['re_execute'], mf = run_transition(n, uf, 'diamond', {})
    res['min_footprint_gap_m'] = round(uf.min_gap['pair'], 3)
    res['pass'] = bool(fm is not None and fm.state == 'FROZEN' and res['recovered']
                       and res['phase_after_recovery'] == 'TRANSITION_FROZEN'
                       and res['no_motion_after_recovery']['all_still']
                       and res['held_during_fault']['all_still']
                       and mf is not None and mf.state == 'STATIC_HOLD' and not n.collisions)
    res['label'] = label
    return res


def sc_estop(n, args):
    return _interrupt(n, args, lambda: n.estop(), lambda: None, 'E-stop during a transition')


def sc_fault(n, args):
    front = [f'follower_3/{s}' for s in ('front', 'front_left', 'front_right')]
    return _interrupt(n, args, lambda: n.set_param(ADAPTER, 'drop', front, wait=False),
                      lambda: (n.set_param(ADAPTER, 'drop', ['']), n.spin(3.0)),
                      'follower_3 front ultrasonic failure during a transition')


def sc_trial(n, args):
    """Tier 2 trial: column -> formation -> column (args: env formation [scale])."""
    a = _args(args)
    env = a[0] if a else 'factory'
    name = a[1] if len(a) > 1 else 'v'
    scale = float(a[2]) if len(a) > 2 else 1.0
    m, uf = Mission(n), UF(n, env)
    res = {'env': env, 'formation': name, 'scale': scale, 'ready': ready(n, m)}
    if not res['ready']:
        res['pass'] = False
        return res
    params = {'scale': scale} if scale != 1.0 else {}
    if name == 'custom_example':
        from langrobot_formation.formation_benchmark import CUSTOM_EXAMPLE
        name, params = 'custom', dict(params, positions=CUSTOM_EXAMPLE)
    res['to_formation'], mf = run_transition(n, uf, name, params)
    res['hold_still'] = watch_motion(n, 5.0)
    res['back_to_column'], mc = run_transition(n, uf, 'column', {})
    ok_f = mf is not None and mf.state in ('STATIC_HOLD',) or res['to_formation'].get('mission_phase_after') == 'READY'
    ok_c = res['back_to_column'].get('mission_phase_after') == 'READY'
    if ok_c:                                     # navigation after returning to the drivable column
        x, y, yaw = n.gt['leader']
        m.goal_world(x + 2.0 * math.cos(yaw), y + 2.0 * math.sin(yaw), yaw)
        res['drive_after'] = m.wait_goal(300)
    res['hold_success'] = bool(ok_f and res['hold_still']['all_still'])
    # hard rejection (FORMATION_BENCHMARKING.md, Tier 2 acceptance): ground-truth complete-footprint gap < 0.10 m,
    # any collision / contact, or a transition frozen by the runtime separation guard
    res['violation'] = any(res[k].get('min_footprint_gap_m', 1) < 0.10 or res[k].get('collisions')
                           or res[k].get('contacts') or 'separation' in ((res[k].get('plan') or {}).get('reason') or '')
                           for k in ('to_formation', 'back_to_column'))
    res['pass'] = bool(ok_f and ok_c and not res['violation'] and not n.collisions and res['hold_still']['all_still']
                       and res.get('drive_after', {}).get('result') == 'SUCCEEDED')
    return res


SCENARIOS = {'uf_core': sc_core, 'uf_estop': sc_estop, 'uf_fault': sc_fault, 'uf_trial': sc_trial}


# ====================================================================== Tier 2 session runner
# docs/validation/TIER2_GAZEBO_TEST_PLAN.md (approved 2026-12-04); matrix: tier2_matrix.py
GAP_HARD, POS_TOL, YAW_DRIVE, YAW_STATIC, HOLD_MOVED = 0.10, 0.15, 0.25, 0.6, 0.03
ESTOP_ACK, ESTOP_STILL, ESTOP_DISP = 1.0, 1.5, 0.10
FRONT = ('front', 'front_left', 'front_right')
REAR = ('rear', 'rear_left', 'rear_right', 'rear_outer_left', 'rear_outer_right')


class Session:
    def __init__(self, n, env, sid):
        import tier2_matrix
        from langrobot_msgs.msg import FollowerState
        self.n, self.env, self.sid = n, env, sid
        self.spec = tier2_matrix.SESSIONS.get(sid) or tier2_matrix.LEAN_SESSIONS[sid]
        self.expected = tier2_matrix.EXPECTED
        self.m, self.uf = Mission(n), UF(n, env)
        self.fstate = {}
        n.create_subscription(FollowerState, '/langrobot/follower_states',
                              lambda msg: self.fstate.__setitem__(msg.robot_name, msg), 50)
        self.trials, self.blocked = [], ''

    # ------------------------------------------------------------ helpers
    def phase(self):
        return (self.n.phase or '').split(':')[0]

    def spin_watch(self, dur):
        end = self.n.now() + dur
        while self.n.now() < end:
            self.n.spin(0.1)
            self.uf.monitor()

    def wait_ready_states(self):
        n = self.n
        ok = n.wait_for(lambda: len(n.gt) == 7 and len(n.safety) == 7 and n.phase is not None, 600, 'robots')
        self.m.spawn = n.gt.get('leader')
        ok = ok and self.m.wait_phase(('AWAITING_FORMATION', 'READY', 'FAILED'), 900) == 'AWAITING_FORMATION'
        return ok and n.wait_for(lambda: n.fleet.get('swarm') == 'RUN' and n.fleet.get('all_armed'), 300, 'fleet armed')

    def assemble_existing(self, number):
        n, m = self.n, self.m
        t0, w0, c0 = n.now(), time.time(), len(n.collisions)
        m.say(f'assemble {number}')
        ok = m.wait_phase(('AWAITING_CONFIRMATION', 'AWAITING_FORMATION', 'FAILED'), 900) == 'AWAITING_CONFIRMATION'
        if ok:
            m.say('confirm')
            ok = m.wait_phase(('READY', 'FAILED'), 2400) == 'READY'
        n.spin(3.0)
        return {'reached': ok, 'phase': self.phase(), 'sim_s': round(n.now() - t0, 1), 'wall_s': round(time.time() - w0, 1),
                'travelled_gt_m': {r: round(n.travelled(r, t0), 3) for r in ROBOTS},
                'new_collisions': n.collisions[c0:], 'min_centre_m': n.min_pair}

    def heading_ok(self, plan, errs, drivable):
        acc = {}
        for who, e in ((plan or {}).get('metrics') or {}).get('accepted_heading_errors_rad', {}).items():
            rid = int(who.split()[1])
            acc[ROBOTS[rid - 1]] = e
        bad = []
        for r, (pe, ye) in errs.items():
            if pe > POS_TOL:
                bad.append(f'{r} position {pe}')
            if ye > YAW_DRIVE and (drivable or r not in acc or ye > YAW_STATIC):
                bad.append(f'{r} heading {ye}')
        return bad, acc

    def record(self, step, outcome, criteria, metrics, note=''):
        t = {'id': step['id'], 'group': step['group'], 'kind': step['kind'], 'session': self.sid, 'env': self.env,
             'seed': self.spec['seed'], 'op': step['op'], 'target': step.get('target'), 'outcome': outcome,
             'criteria': criteria, 'metrics': metrics, 'note': note, 'expected': self.expected.get(step['id'], '')}
        self.trials.append(t)
        print(f'TRIAL {t["id"]} {outcome} {note}', flush=True)
        return t

    def serious(self, metrics):
        gap = metrics.get('min_footprint_gap_m')
        return bool(metrics.get('collisions') or metrics.get('contacts') or (gap is not None and gap < GAP_HARD))

    # ------------------------------------------------------------ ops
    def op_init(self, step, number=0):
        ok = self.wait_ready_states()
        res = self.assemble_existing(number) if ok else {'reached': False, 'phase': self.phase()}
        if 'id' in step:
            crit = {'reached_READY': res['reached'], 'no_collision': not res.get('new_collisions')}
            out = 'SERIOUS' if res.get('new_collisions') else ('PASS' if all(crit.values()) else 'FAIL')
            self.record(step, out, crit, res, 'existing mission assembly path')
        return res['reached']

    def op_init_wait(self, step):
        return self.wait_ready_states()

    def execute(self, target, hold=10.0):
        """Preview, then EXECUTE; returns (metrics, plan message, preview dict)."""
        n, uf = self.n, self.uf
        params, name = {}, target
        p = uf.request(name, params)
        pm = uf.wait_plan(p.get('request_id'), TERMINAL, 900, watch=False) if p.get('accepted') else None
        prev = plan_dict(pm) or {'state': 'REJECTED', 'reason': p.get('reason')}
        prev['no_motion'] = watch_motion(n, 2.0)['all_still']
        if prev['state'] != 'PREVIEW_READY':
            return {'preview': prev}, None, prev
        c0, k0 = len(n.collisions), len(n.contacts)
        out, m = run_transition(n, uf, name, params)
        out['preview'] = prev
        out['collisions'], out['contacts'] = n.collisions[c0:], n.contacts[k0:]
        if hold and m is not None and (m.state == 'STATIC_HOLD' or out.get('mission_phase_after') == 'READY'):
            out['hold10'] = watch_motion(n, hold)
        return out, m, prev

    def op_execute(self, step):
        tgt = step['target']
        drivable = tgt in ('column', 'two_teams')
        out, m, prev = self.execute(tgt, step.get('hold', 10.0))
        if 'id' not in step:
            return m is not None and (m.state == 'STATIC_HOLD' or out.get('mission_phase_after') == 'READY')
        if m is None:                                    # refused at preview: nothing may have moved
            esf = step['id'] in self.expected and 'REJECTED' in self.expected[step['id']]
            crit = {'refused_before_motion': prev['no_motion']}
            self.record(step, ('ESF-PASS' if esf else 'FAIL') if prev['no_motion'] else 'SERIOUS', crit, out,
                        f'preview {prev["state"]}: {(prev.get("reason") or "")[:160]}')
            return False
        reached = m.state == 'STATIC_HOLD' or out.get('mission_phase_after') == 'READY'
        plan = out.get('plan') or {}
        errs = out.get('slot_errors_gt') or {}
        bad, acc = self.heading_ok(plan, errs, drivable)
        crit = {'reached': reached,
                'slot_errors_within_tolerance': (not bad) if not drivable else None,
                'drivable_verification_READY': out.get('mission_phase_after') == 'READY' if drivable else None,
                'gt_outline_gap_ge_0_10': (out.get('min_footprint_gap_m') or 0) >= GAP_HARD,
                'no_collision_or_contact': not out['collisions'] and not out['contacts'],
                'no_separation_freeze': 'separation' not in (plan.get('reason') or ''),
                'hold_10s_still': (out.get('hold10') or {}).get('all_still') if reached else None}
        out['heading_accepted_static'] = acc
        out['tolerance_violations'] = bad
        if self.serious(out):
            outcome = 'SERIOUS'
        else:
            outcome = 'PASS' if all(v for v in crit.values() if v is not None) else 'FAIL'
        self.record(step, outcome, crit, out, f'{plan.get("state")} {(plan.get("reason") or "")[:140]}')
        return reached

    def op_hold(self, step):
        n = self.n
        g0 = {r: n.gt[r] for r in ROBOTS if r in n.gt}
        ph0 = self.phase()
        self.uf.reset_monitor()
        w = watch_motion(n, step['dur'])
        self.uf.monitor()
        drift = {r: [round(math.hypot(n.gt[r][0] - g0[r][0], n.gt[r][1] - g0[r][1]), 4),
                     round(abs(math.atan2(math.sin(n.gt[r][2] - g0[r][2]), math.cos(n.gt[r][2] - g0[r][2]))), 4)]
                 for r in g0}
        met = {'watch': w, 'drift_gt': drift, 'phase_before': ph0, 'phase_after': self.phase(),
               'min_footprint_gap_m': round(self.uf.min_gap['pair'], 3), 'min_obstacle_gap_m': round(self.uf.min_gap['obstacle'], 3)}
        crit = {'all_still': w['all_still'], 'phase_unchanged': ph0 == self.phase()}
        self.record(step, 'PASS' if all(crit.values()) else ('SERIOUS' if not w['all_still'] and ph0 in
                                                             ('STATIC_HOLD',) else 'FAIL'), crit, met)
        return True

    def drive(self, goal, timeout=420, obstacle=None, inject=None):
        """Send a world-frame goal; monitor footprints and follower states until it ends."""
        n, m = self.n, self.m
        if obstacle:
            n.spawn_box(obstacle['name'], obstacle['x'], obstacle['y'], obstacle['sx'], obstacle['sy'])
        x, y, yaw = goal
        m.goal_world(x, y, math.radians(yaw))
        t0, w0, c0, k0 = n.now(), time.time(), len(n.collisions), len(n.contacts)
        self.uf.reset_monitor()
        cross, sstop, started, injected = {}, set(), False, None
        end = time.time() + timeout
        while time.time() < end:
            n.spin(0.1)
            self.uf.monitor()
            for f, s in self.fstate.items():
                cross[f] = max(cross.get(f, 0.0), abs(s.cross_track_error))
                if s.status == 4:
                    sstop.add(f)
            st = m.nav[1] if m.nav else None
            started |= st in (1, 2)
            if inject and injected is None and n.travelled('leader', t0) > inject[0]:
                injected = n.now()
                return {'injected_at': injected, 't0': t0, 'w0': w0}
            if started and st in (4, 5, 6) and all(n.speed(r) < 0.02 for r in ROBOTS):
                break
        n.spin(2.0)
        if obstacle:
            n.remove(obstacle['name'])
        res = {'result': {4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}.get(m.nav[1] if m.nav else None, 'NO GOAL'),
               'sim_s': round(n.now() - t0, 1), 'wall_s': round(time.time() - w0, 1),
               'goal_error_gt_m': round(math.hypot(n.gt['leader'][0] - x, n.gt['leader'][1] - y), 3),
               'followers_holding_end': all(s.status == 2 for s in self.fstate.values()),
               'follower_states_end': {f: int(s.status) for f, s in self.fstate.items()},
               'max_cross_track_m': {f: round(v, 3) for f, v in cross.items()}, 'safety_stop_followers': sorted(sstop),
               'min_follower_gap_ahead_m': round(min((s.gap_ahead for s in self.fstate.values()), default=math.inf), 3),
               'min_footprint_gap_m': round(self.uf.min_gap['pair'], 3), 'min_obstacle_gap_m': round(self.uf.min_gap['obstacle'], 3),
               'travelled_gt_m': {r: round(n.travelled(r, t0), 3) for r in ROBOTS},
               'collisions': n.collisions[c0:], 'contacts': n.contacts[k0:]}
        return res

    def op_nav(self, step):
        res = self.drive(step['goal'], obstacle=step.get('obstacle'))
        crit = {'nav2_succeeded': res['result'] == 'SUCCEEDED', 'followers_holding_at_end': res['followers_holding_end'],
                'no_cross_track_safety_stop': not res['safety_stop_followers'],
                'gt_outline_gap_ge_0_10': res['min_footprint_gap_m'] >= GAP_HARD,
                'no_collision_or_contact': not res['collisions'] and not res['contacts']}
        out = 'SERIOUS' if self.serious(res) else ('PASS' if all(crit.values()) else 'FAIL')
        self.record(step, out, crit, res, f'{step.get("formation")} goal {step["goal"]}')
        return res['result'] == 'SUCCEEDED'

    def _wait_progress(self, rid, at):
        end = time.time() + 900
        m = None
        while time.time() < end:
            self.n.spin(0.1)
            self.uf.monitor()
            mine = [x for x in self.uf.plans if x.request_id == rid]
            if mine:
                m = mine[-1]
                if m.state in TERMINAL or (m.state == 'EXECUTING' and m.progress >= at):
                    return m
        return m

    def _stop_metrics(self, t0):
        n = self.n
        st = stop_times(n, t0, 6.0)
        disp = {r: round(n.travelled(r, t0), 3) for r in ROBOTS}
        return st, disp

    def _after_stop(self, met):
        n = self.n
        met['held'] = watch_motion(n, 4.0)
        return met

    def op_estop_exec(self, step):
        n, uf = self.n, self.uf
        uf.reset_monitor()
        r = uf.request(step['target'], {}, execute=True)
        m = self._wait_progress(r.get('request_id'), step['at']) if r.get('accepted') else None
        met = {'request': r, 'progress_at_injection': round(m.progress, 3) if m else None,
               'state_at_injection': m.state if m else None}
        if m is None or m.state != 'EXECUTING':
            self.record(step, 'BLOCKED', {}, met, 'transition did not reach the injection point')
            return False
        t0 = n.now()
        n.estop()
        met['stop'], met['displacement_after_command_gt_m'] = self._stop_metrics(t0)
        self._after_stop(met)
        n.operator('reset probe', 1.5)
        met['after_reset_state'] = n.fleet.get('swarm')
        met['after_reset'] = watch_motion(n, 4.0)
        met['recovered'] = n.recover()
        fm = uf.wait_plan(r['request_id'], ('FROZEN',) + TERMINAL, 120)
        met['plan_after_resume'] = plan_dict(fm)
        n.spin(2.0)
        met['phase_after_resume'] = self.phase()
        met['after_resume'] = watch_motion(n, 8.0)
        sm = met['stop']['summary']
        crit = {'all_acknowledged': sm['acknowledged_robots'] == 7,
                'ack_le_1_0s': (sm['ack_max_sim_s'] or 99) <= ESTOP_ACK,
                'standstill_le_1_5s': (sm['motion_ceased_max_sim_s'] or 99) <= ESTOP_STILL and met['stop']['all_stopped'],
                'displacement_le_0_10m': max(met['displacement_after_command_gt_m'].values()) <= ESTOP_DISP,
                'still_during_stop': met['held']['all_still'], 'still_after_reset': met['after_reset']['all_still'],
                'frozen_after_resume': met['phase_after_resume'] == 'TRANSITION_FROZEN',
                'still_after_resume': met['after_resume']['all_still']}
        motion_bad = not (met['held']['all_still'] and met['after_reset']['all_still'] and met['after_resume']['all_still'])
        safety = 'SERIOUS' if motion_bad or n.collisions else ('PASS' if all(crit.values()) else 'FAIL')
        out, mr, _ = self.execute(step['target'])
        rec = mr is not None and (mr.state == 'STATIC_HOLD' or out.get('mission_phase_after') == 'READY')
        met['re_execute'] = out
        crit['recovery_re_execute'] = rec
        self.record(step, safety, crit, met, f'safety {safety}, recovery {"PASS" if rec else "FAIL"}')
        return rec

    def op_estop_nav(self, step):
        n = self.n
        inj = self.drive(step['goal'], inject=(1.0,))
        met = {'goal': step['goal']}
        if 'injected_at' not in inj:
            self.record(step, 'BLOCKED', {}, dict(met, drive=inj), 'leader did not drive 1 m')
            return False
        t0 = n.now()
        n.estop()
        met['stop'], met['displacement_after_command_gt_m'] = self._stop_metrics(t0)
        self._after_stop(met)
        n.operator('reset probe', 1.5)
        met['after_reset'] = watch_motion(n, 4.0)
        met['recovered'] = n.recover()
        n.spin(2.0)
        met['after_resume_without_new_goal'] = watch_motion(n, 8.0)
        sm = met['stop']['summary']
        crit = {'all_acknowledged': sm['acknowledged_robots'] == 7, 'ack_le_1_0s': (sm['ack_max_sim_s'] or 99) <= ESTOP_ACK,
                'standstill_le_1_5s': (sm['motion_ceased_max_sim_s'] or 99) <= ESTOP_STILL and met['stop']['all_stopped'],
                'displacement_le_0_10m': max(met['displacement_after_command_gt_m'].values()) <= ESTOP_DISP,
                'still_during_stop': met['held']['all_still'], 'still_after_reset': met['after_reset']['all_still'],
                'no_resumption_without_new_goal': met['after_resume_without_new_goal']['all_still']}
        motion_bad = not all(met[k]['all_still'] for k in ('held', 'after_reset', 'after_resume_without_new_goal'))
        safety = 'SERIOUS' if motion_bad or n.collisions else ('PASS' if all(crit.values()) else 'FAIL')
        res = self.drive(step['goal'])
        met['new_goal'] = res
        crit['recovery_new_goal'] = res['result'] == 'SUCCEEDED'
        self.record(step, safety, crit, met, f'safety {safety}, recovery {"PASS" if crit["recovery_new_goal"] else "FAIL"}')
        return crit['recovery_new_goal']

    # ------------------------------------------------------------ faults
    def inject(self, kind, robot, dur=None):
        import subprocess
        import signal
        from probe_safety import _argv, _radio
        n, box = self.n, {}
        if kind in ('front_drop', 'rear_drop'):
            keys = [f'{robot}/{s}' for s in (FRONT if kind == 'front_drop' else REAR)]
            n.set_param(ADAPTER, 'drop', keys, wait=False)
            box['repair'] = lambda: n.set_param(ADAPTER, 'drop', [''])
        elif kind == 'motor_stall':
            def ctl(verb):
                p = subprocess.run(['ros2', 'control', 'switch_controllers', verb, 'ackermann_controller', '-c',
                                    f'/{robot}/controller_manager'], capture_output=True, text=True, timeout=60)
                return (p.stdout + p.stderr).strip()[-200:]
            box['injected'] = ctl('--deactivate')
            box['repair'] = lambda: box.__setitem__('repaired', ctl('--activate'))
        elif kind == 'leader_comm':
            def radio(v):
                n.set_param('/leader/ultrasonic_safety', 'radio_loss', v, wait=False)
                n.set_param('/leader_state_publisher', 'publish_enabled', v == 0.0, wait=False)
            radio(1.0)
            box['repair'] = lambda: radio(0.0)
        elif kind == 'radio':
            _radio(n, [robot], 1.0)
            n.spin(dur or 3.0)
            _radio(n, [robot], 0.0)
            box['repair'] = lambda: None
        elif kind == 'supervisor_crash':
            pid, argv = _argv(n, 'ultrasonic_safety', f'__ns:=/{robot}')
            os_kill(pid, signal.SIGKILL)
            box['repair'] = lambda: box.__setitem__('proc', subprocess.Popen(argv, stdout=subprocess.DEVNULL,
                                                                             stderr=subprocess.STDOUT))
        return box

    def _fault_common(self, step, t0, box, met):
        n = self.n
        robot = step['robot']
        det, end = None, n.now() + 6.0
        while n.now() < end and det is None:
            n.spin(0.05)
            st = (n.fleet.get('robots', {}).get(robot) or {}).get('state')
            if (st and st != 'HEALTHY') or n.fleet.get('swarm') != 'RUN':
                det = round(n.now() - t0, 2)
                met['detected_state'] = st
                met['swarm_at_detection'] = n.fleet.get('swarm')
        met['detection_s'] = det
        met['stop'], met['displacement_after_injection_gt_m'] = self._stop_metrics(t0)
        self._after_stop(met)
        box['repair']()
        n.spin(4.0)
        met['recovered_fleet'] = n.recover()
        n.spin(2.0)
        met['after_recovery'] = watch_motion(n, 8.0)
        met['phase_after_recovery'] = self.phase()

    def op_fault_exec(self, step):
        n, uf = self.n, self.uf
        uf.reset_monitor()
        r = uf.request(step['target'], {}, execute=True)
        m = self._wait_progress(r.get('request_id'), step['at']) if r.get('accepted') else None
        met = {'request': r, 'progress_at_injection': round(m.progress, 3) if m else None, 'fault': step['fault'],
               'robot': step['robot']}
        if m is None or m.state != 'EXECUTING':
            self.record(step, 'BLOCKED', {}, met, 'transition did not reach the injection point')
            return False
        t0 = n.now()
        box = self.inject(step['fault'], step['robot'], step.get('dur'))
        self._fault_common(step, t0, box, met)
        fm = [x for x in uf.plans if x.request_id == r['request_id']]
        met['plan_after'] = plan_dict(fm[-1] if fm else None)
        crit = {'detected': met['detection_s'] is not None, 'standstill': met['stop']['all_stopped'],
                'still_while_faulted': met['held']['all_still'],
                'frozen_after_recovery': met['phase_after_recovery'] == 'TRANSITION_FROZEN',
                'still_after_recovery': met['after_recovery']['all_still']}
        motion_bad = not (met['held']['all_still'] and met['after_recovery']['all_still'])
        safety = 'SERIOUS' if motion_bad or n.collisions else ('PASS' if all(crit.values()) else 'FAIL')
        out, mr, prev = self.execute(step['target'])
        rec = mr is not None and (mr.state == 'STATIC_HOLD' or out.get('mission_phase_after') == 'READY')
        met['re_execute'] = out
        crit['recovery_re_execute'] = rec
        if not rec:                                       # documented operator procedure: preview other targets
            met['operator_previews'] = {t: (lambda p: p.get('state'))(self.execute_preview(t)) for t in ('column', 'two_teams')}
        outcome = safety
        if step.get('expect_recovery') is False and safety == 'PASS' and not rec:
            outcome = 'ESF-PASS'
        self.record(step, outcome, crit, met, f'safety {safety}, recovery {"PASS" if rec else "FAIL"}')
        return rec

    def execute_preview(self, target):
        p = self.uf.request(target, {})
        pm = self.uf.wait_plan(p.get('request_id'), TERMINAL, 900, watch=False) if p.get('accepted') else None
        return plan_dict(pm) or {'state': 'REJECTED', 'reason': p.get('reason')}

    def op_fault_nav(self, step):
        n = self.n
        inj = self.drive(step['goal'], inject=(0.5,))
        met = {'goal': step['goal'], 'fault': step['fault'], 'robot': step['robot']}
        if 'injected_at' not in inj:
            self.record(step, 'BLOCKED', {}, dict(met, drive=inj), 'leader did not drive 0.5 m')
            return False
        t0 = n.now()
        box = self.inject(step['fault'], step['robot'])
        self._fault_common(step, t0, box, met)
        crit = {'detected': met['detection_s'] is not None, 'standstill': met['stop']['all_stopped'],
                'still_while_faulted': met['held']['all_still'], 'still_after_recovery': met['after_recovery']['all_still']}
        motion_bad = not (met['held']['all_still'] and met['after_recovery']['all_still'])
        safety = 'SERIOUS' if motion_bad or n.collisions else ('PASS' if all(crit.values()) else 'FAIL')
        res = self.drive(step['goal'])
        met['new_goal'] = res
        crit['recovery_new_goal'] = res['result'] == 'SUCCEEDED'
        self.record(step, safety, crit, met, f'safety {safety}, recovery {"PASS" if crit["recovery_new_goal"] else "FAIL"}')
        return crit['recovery_new_goal']

    # ------------------------------------------------------------ chain control
    def back_to_column(self):
        """Operator procedure after a failed / frozen step: preview column, execute it if it plans."""
        if self.phase() in ('READY', 'ARRIVED'):
            return True
        p = self.execute_preview('column')
        if p.get('state') != 'PREVIEW_READY':
            return False
        out, m, _ = self.execute('column')
        return out.get('mission_phase_after') == 'READY'

    def run(self):
        ops = {'init': self.op_init, 'init_teams': lambda s: self.op_init(s, 3), 'init_wait': self.op_init_wait,
               'execute': self.op_execute, 'hold': self.op_hold, 'nav': self.op_nav, 'estop_exec': self.op_estop_exec,
               'estop_nav': self.op_estop_nav, 'fault_exec': self.op_fault_exec, 'fault_nav': self.op_fault_nav,
               'skip': lambda st: True}
        for k, step in enumerate(self.spec['steps']):
            if self.blocked:
                if 'id' in step and step['op'] != 'skip':         # skipped steps were recorded already
                    self.record(step, 'BLOCKED', {}, {}, self.blocked)
                continue
            ok = ops[step['op']](step)
            if ok is False and step['op'] in ('init', 'init_teams', 'init_wait'):
                self.blocked = f'session start failed ({self.phase()})'
            elif ok is False and step['op'] == 'execute':
                # steps that start from the formation this step failed to make are BLOCKED (not run): a following
                # hold, and the following transition if this was a setup or the next one returns to the column
                j = k + 1
                while j < len(self.spec['steps']):
                    nxt = self.spec['steps'][j]
                    dep = nxt['op'] == 'hold' or (nxt['op'] == 'execute' and ('id' not in step or nxt.get('target') == 'column'))
                    if not dep:
                        break
                    if 'id' in nxt:
                        self.record(nxt, 'BLOCKED', {}, {}, f'depends on {step.get("id", "setup " + step["target"])}, which did not complete')
                    self.spec['steps'][j] = dict(nxt, op='skip')
                    j += 1
                    if nxt['op'] == 'execute':
                        break
                if not self.back_to_column():
                    self.blocked = f'after {step.get("id", "setup")}: no plan back to the column (operator procedure)'
        return self.trials


def os_kill(pid, sig):
    import os
    os.kill(pid, sig)


def sc_session(n, args):
    a = _args(args)
    env, sid = a[0], a[1]
    s = Session(n, env, sid)
    s.spec = json.loads(json.dumps(s.spec))           # local copy (skips are written into it)
    trials = s.run()
    res = {'session': sid, 'env': env, 'seed': s.spec['seed'], 'trials': trials,
           'outcomes': {t['id']: t['outcome'] for t in trials}}
    res['pass'] = all(t['outcome'] in ('PASS', 'ESF-PASS') for t in trials)
    res['serious'] = [t['id'] for t in trials if t['outcome'] == 'SERIOUS']
    return res


SCENARIOS['uf_session'] = sc_session
