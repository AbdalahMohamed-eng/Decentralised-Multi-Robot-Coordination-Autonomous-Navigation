"""Integrated demonstration scenarios (swarm_sim.launch.py, operator_flow:=true), driven through the
SAME operator interfaces a person uses: /langrobot/mission_command (mission_cli / exploration_cli),
/leader/goal_pose (RViz 2D Goal Pose), /langrobot/estop and /langrobot/operator_command (fleet_cli).
Verdicts use Gazebo ground truth. Ground truth is NEVER fed to the robots."""
import json
import math
import os
import signal
import time

from action_msgs.msg import GoalStatusArray
from action_msgs.srv import CancelGoal
from std_msgs.msg import String

from probe import FOLLOWERS, LATCHED, OUT, ROBOTS
from probe_faults import send_goal
from probe_safety import ADAPTER, stop_times, states, watch_motion

GOAL_STATUS = {1: 'ACCEPTED', 2: 'EXECUTING', 3: 'CANCELING', 4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}


class Mission:
    def __init__(self, n):
        self.n = n
        self.status, self.preview, self.replies, self.nav = None, None, [], None
        self.pub = n.create_publisher(String, '/langrobot/mission_command', 10)
        n.create_subscription(String, '/langrobot/assembly_preview', lambda m: setattr(self, 'preview', json.loads(m.data)),
                              LATCHED)
        n.create_subscription(String, '/langrobot/exploration_status', self._on_status, 10)
        n.create_subscription(GoalStatusArray, '/leader/navigate_to_pose/_action/status', self._on_nav, 10)
        self.cancel = n.create_client(CancelGoal, '/leader/navigate_to_pose/_action/cancel_goal')
        self.spawn = None

    def _on_status(self, m):
        d = json.loads(m.data)
        (self.replies.append(d) if 'reply' in d else setattr(self, 'status', d))

    def _on_nav(self, m):
        if m.status_list:
            s = max(m.status_list, key=lambda s: (s.goal_info.stamp.sec, s.goal_info.stamp.nanosec))
            self.nav = (bytes(s.goal_info.goal_id.uuid), s.status)

    @property
    def phase(self):
        return (self.n.phase or '').split(':')[0]

    def say(self, text, settle=1.5):
        k = len(self.replies)
        self.pub.publish(String(data=text))
        end = time.time() + 30
        while len(self.replies) == k and time.time() < end:
            self.n.spin(0.1)
        self.n.spin(settle)
        return self.replies[k] if len(self.replies) > k else {'accepted': None, 'reply': 'no reply'}

    def wait_phase(self, phases, timeout_wall):
        end = time.time() + timeout_wall
        while time.time() < end:
            self.n.spin(0.2)
            if self.phase in phases:
                return self.phase
        return self.phase

    def to_map(self, x, y, yaw):
        sx, sy, syaw = self.spawn
        c, s = math.cos(-syaw), math.sin(-syaw)
        return c * (x - sx) - s * (y - sy), s * (x - sx) + c * (y - sy), yaw - syaw

    def goal_world(self, x, y, yaw):
        send_goal(self.n, *self.to_map(x, y, yaw))

    def wait_goal(self, timeout_wall=400, settle_still=True):
        """Until the newest NavigateToPose goal ends and the column stands still."""
        n, t0, w0 = self.n, self.n.now(), time.time()
        end, started = time.time() + timeout_wall, False
        while time.time() < end:
            n.spin(0.2)
            st = self.nav[1] if self.nav else None
            started |= st in (1, 2)
            if started and st in (4, 5, 6) and (not settle_still or all(n.speed(r) < 0.02 for r in ROBOTS)):
                break
        n.spin(1.0)
        return {'result': GOAL_STATUS.get(self.nav[1] if self.nav else None, 'NO GOAL'), 'started': started,
                'sim_s': round(n.now() - t0, 1), 'wall_s': round(time.time() - w0, 1)}


def wait_ready(n, m, timeout=600):
    ok = n.wait_for(lambda: len(n.gt) == len(ROBOTS) == len(n.safety) and n.phase is not None,
                    timeout, 'robots')
    m.spawn = n.gt.get('leader')                 # the map frame is the leader's spawn pose
    ok = ok and m.wait_phase(('AWAITING_FORMATION', 'FAILED'), timeout) == 'AWAITING_FORMATION'
    ok = ok and n.wait_for(lambda: n.fleet.get('swarm') == 'RUN' and n.fleet.get('all_armed'), 300, 'fleet armed')
    return ok


def startup_report(n, m):
    """System health at the operator's formation-selection step."""
    pubs = {r: sorted(i.node_name for i in n.get_publishers_info_by_topic(f'/{r}/cmd_vel_stamped')) for r in ROBOTS}
    nodes = sorted(f'{ns.rstrip("/")}/{nm}' for nm, ns in n.get_node_names_and_namespaces())
    return {'robot_ids': {r: v['id'] for r, v in n.fleet.get('robots', {}).items()},
            'fleet_states': states(n), 'swarm': n.fleet.get('swarm'),
            'final_command_publishers': pubs, 'single_supervisor_each': all(p == ['ultrasonic_safety'] for p in pubs.values()),
            'supervisors': sum(1 for x in nodes if x.endswith('/ultrasonic_safety')),
            'nav2_bt_navigator': '/leader/bt_navigator' in nodes, 'slam': '/slam_toolbox' in nodes,
            'formation_manager': '/formation_manager' in nodes, 'fleet_monitor': '/fleet_monitor' in nodes,
            'phase': n.phase}


def assemble(n, m, number, params=''):
    """Select -> preview (nothing may move) -> confirm -> READY. Returns measurements."""
    o = {'formation': number}
    p0 = {r: n.gt[r] for r in ROBOTS}
    w0, t0 = time.time(), n.now()
    o['select'] = m.say(f'assemble {number} {params}'.strip())
    o['preview_phase'] = m.wait_phase(('AWAITING_CONFIRMATION', 'AWAITING_FORMATION'), 600)
    o['preview'] = m.preview
    o['preview_wall_s'] = round(time.time() - w0, 1)
    o['moved_before_confirm_m'] = max(math.hypot(n.gt[r][0] - p0[r][0], n.gt[r][1] - p0[r][1]) for r in ROBOTS)
    if o['preview_phase'] != 'AWAITING_CONFIRMATION':
        o['pass'] = False
        return o
    stops0 = len([e for e in n.safety_log if e[2] == 3])
    w1, t1 = time.time(), n.now()
    o['confirm'] = m.say('confirm', 0.5)
    o['end_phase'] = m.wait_phase(('READY', 'FAILED', 'STUCK'), 2400)
    o['assembly_sim_s'], o['assembly_wall_s'] = round(n.now() - t1, 1), round(time.time() - w1, 1)
    n.spin(2.0)
    rep = sorted(os.listdir(os.path.expanduser('~/.ros/langrobot_missions')))[-1]
    path = os.path.join(os.path.expanduser('~/.ros/langrobot_missions'), rep, 'assembly.json')
    o['assembly_report'] = json.load(open(path)) if os.path.exists(path) else None
    o['safety_emergency_stops'] = len([e for e in n.safety_log if e[2] == 3]) - stops0
    o['ground_truth_gaps_m'] = [round(math.hypot(n.gt[a][0] - n.gt[b][0], n.gt[a][1] - n.gt[b][1]), 3)
                                for a, b in zip(ROBOTS, ROBOTS[1:])]
    o['min_pair_centre_m'], o['collisions'] = round(n.min_pair, 3), list(n.collisions)
    o['formation_status'] = n.fleet.get('formation')
    o['pass'] = (o['end_phase'] == 'READY' and o['moved_before_confirm_m'] < 0.03 and not n.collisions)
    print('ASSEMBLY', number, o['pass'], o['assembly_sim_s'], o['assembly_wall_s'], flush=True)
    return o


def sc_demo_assembly(n, args):
    """Assembly comparison: same world, seed, spawn poses and settings; argument = formation number."""
    m = Mission(n)
    number = int(args.rest[0]) if args.rest else 0
    res = {'ready': wait_ready(n, m)}
    res['startup'] = startup_report(n, m)
    res['spawn_ground_truth'] = {r: [round(v, 3) for v in n.gt[r]] for r in ROBOTS}
    res['unsupported_rejected'] = {k: m.say(f'assemble {k}') for k in (1, 2, 4)}
    res['assembly'] = assemble(n, m, number)
    res['pass'] = res['ready'] and res['startup']['single_supervisor_each'] and res['assembly']['pass'] and \
        not any(v['accepted'] for v in res['unsupported_rejected'].values())
    return res


def _goal(n, m, label, xyz, timeout=400):
    t0 = n.now()
    m.goal_world(*xyz)
    o = m.wait_goal(timeout)
    lx, ly, lyaw = n.gt['leader']
    o.update(goal_world=list(xyz), leader_final=[round(lx, 2), round(ly, 2), round(lyaw, 2)],
             position_error_m=round(math.hypot(lx - xyz[0], ly - xyz[1]), 3),
             max_cross_m=round(max(abs(s.along_track_error * 0 + s.cross_track_error) for s, _ in n.fstate.values()), 3),
             collisions=[c for c in n.collisions if c[0] >= t0], contacts=[c for c in n.contacts if c[0] >= t0],
             swarm=n.fleet.get('swarm'), formation=(n.fleet.get('formation') or {}).get('state'),
             min_pair_centre_m=round(n.min_pair, 3))
    print(label, o, flush=True)
    return o


def sc_demo_nav(n, args):
    """Assemble the column, then the navigation goal matrix (warehouse world coordinates)."""
    m = Mission(n)
    res = {'ready': wait_ready(n, m)}
    res['assembly'] = assemble(n, m, int(args.rest[0]) if args.rest else 0)
    g = {}
    g['N1_straight'] = _goal(n, m, 'N1', (4.0, 0.0, 0.0))
    g['N2_left_turn'] = _goal(n, m, 'N2', (5.0, 3.0, math.pi / 2))
    n.spawn_box('route_box', 1.5, 3.5, 0.5, 0.5)
    g['N3_obstacle_on_route_curved'] = _goal(n, m, 'N3', (-2.5, 3.5, math.pi))
    g['N3_obstacle_on_route_curved']['box_clearance_m'] = {
        r: round(n.min_clear.get((r, 'route_box'), math.inf), 3) for r in ROBOTS}
    n.remove('route_box')
    g['N4_right_turn'] = _goal(n, m, 'N4', (-4.0, 6.5, math.pi / 2))
    # unreachable goal: outside the depot walls
    g['N5_unreachable'] = _goal(n, m, 'N5', (40.0, 40.0, 0.0), timeout=300)
    # cancellation: goal, then cancel after 6 s of sim time
    m.goal_world(1.0, 6.5, -0.3)
    n.wait_for(lambda: n.speed('leader') > 0.1, 60, 'moving')
    n.spin(6.0)
    t0 = n.now()
    m.cancel.call_async(CancelGoal.Request())
    g['N6_cancel'] = stop_times(n, t0, 6.0)
    g['N6_cancel']['nav_result'] = GOAL_STATUS.get(m.nav[1] if m.nav else None)
    # goal while E-stop is active, then reset: the goal must not run afterwards
    n.estop()
    n.spin(2.0)
    m.goal_world(4.0, 6.5, 0.0)
    g['N7_goal_during_estop'] = watch_motion(n, 6.0)
    n.recover()
    g['N7_after_reset_no_new_goal'] = watch_motion(n, 6.0)
    g['N7_new_goal_after_reset'] = _goal(n, m, 'N7b', (4.0, 6.5, 0.0))
    # goal during a robot fault (front sensor of follower_4 lost -> swarm held)
    n.set_param(ADAPTER, 'drop', ['follower_4/front'])
    n.spin(4.0)
    m.goal_world(1.0, 6.5, math.pi)
    g['N8_goal_during_fault'] = watch_motion(n, 6.0)
    g['N8_swarm'] = n.fleet.get('swarm')
    g['N8_states'] = states(n)
    n.set_param(ADAPTER, 'drop', [''])
    n.spin(5.0)
    g['N8_recovered'] = n.recover()
    g['N8_new_goal_after_repair'] = _goal(n, m, 'N8b', (1.0, 6.5, math.pi))
    g['N9_formation_change_while_stopped'] = None
    n.estop()
    n.spin(1.0)
    from langrobot_msgs.srv import SetFormation
    cli = n.create_client(SetFormation, '/langrobot/set_formation')
    if cli.wait_for_service(timeout_sec=10.0):
        fut = cli.call_async(SetFormation.Request(formation_id=3))
        while not fut.done():
            n.spin(0.05)
        g['N9_formation_change_while_stopped'] = {'accepted': fut.result().accepted, 'reason': fut.result().reason}
    g['N9_motion'] = watch_motion(n, 4.0)
    g['N9_recovered'] = n.recover()
    res['goals'] = g
    ok = lambda o: o['result'] == 'SUCCEEDED' and not o['collisions'] and not o['contacts']   # noqa: E731
    res['pass'] = bool(res['assembly']['pass'] and all(ok(g[k]) for k in (
        'N1_straight', 'N2_left_turn', 'N3_obstacle_on_route_curved', 'N4_right_turn', 'N7_new_goal_after_reset',
        'N8_new_goal_after_repair'))
        and g['N5_unreachable']['result'] == 'ABORTED' and g['N6_cancel']['all_stopped']
        and g['N7_goal_during_estop']['all_still'] and g['N7_after_reset_no_new_goal']['all_still']
        and g['N8_goal_during_fault']['all_still'] and g['N8_swarm'] == 'HELD'
        and g['N9_formation_change_while_stopped'] and not g['N9_formation_change_while_stopped']['accepted']
        and g['N9_motion']['all_still'] and not n.collisions)
    return res


def sc_demo_explore(n, args):
    """Assemble, explore from an empty map until completion (or the wall-time budget), pause/resume,
    E-stop during exploration, map saved, E-stop + authorised reset + new goal at the end."""
    m = Mission(n)
    budget = float(os.environ.get('EXPLORE_WALL', 4200))
    res = {'ready': wait_ready(n, m)}
    res['startup'] = startup_report(n, m)
    res['map_at_start'] = dict(m.status or {})
    res['assembly'] = assemble(n, m, 0)
    if not res['assembly']['pass']:
        res['pass'] = False
        return res
    res['map_after_assembly'] = {k: (m.status or {}).get(k) for k in ('mapped_area_m2', 'free_area_m2')}
    res['explore_start'] = m.say('explore start')
    w0, t0 = time.time(), n.now()
    timeline, did_pause, did_estop = [], False, False
    while time.time() - w0 < budget:
        n.spin(2.0)
        s = m.status or {}
        if not timeline or n.now() - timeline[-1]['t'] >= 30:
            timeline.append({'t': round(n.now(), 1), 'phase': m.phase, **{k: s.get(k) for k in (
                'mapped_area_m2', 'free_area_m2', 'frontiers', 'reachable_frontiers', 'goals_sent',
                'goals_succeeded', 'leader_distance_m')}})
            print(timeline[-1], flush=True)
        if m.phase in ('COMPLETED', 'STUCK', 'FAILED', 'EXPLORATION_STOPPED'):
            break
        if not did_pause and s.get('goals_succeeded', 0) >= 1 and m.phase == 'EXPLORING':
            did_pause = True
            r = {'pause': m.say('explore pause')}
            r['phase'] = m.phase
            r['still_while_paused'] = watch_motion(n, 10.0)
            r['resume'] = m.say('explore resume')
            res['P1_pause_resume'] = r
        if not did_estop and s.get('goals_succeeded', 0) >= 2 and m.phase == 'EXPLORING' and n.speed('leader') > 0.1:
            did_estop = True
            te = n.now()
            n.estop()
            r = {'stop': stop_times(n, te, 4.0)}
            r['held'] = watch_motion(n, 6.0)
            r['explore_resume_while_stopped'] = m.say('explore resume')
            r['recovered'] = n.recover()
            r['phase_after_reset'] = m.phase
            r['no_motion_after_reset'] = watch_motion(n, 8.0)
            r['explore_resume'] = m.say('explore resume')
            res['E1_estop_during_exploration'] = r
    if m.phase not in ('COMPLETED', 'STUCK', 'FAILED', 'EXPLORATION_STOPPED'):
        res['budget_exhausted'] = True
        res['explore_stop'] = m.say('explore stop', 5.0)
        m.wait_phase(('EXPLORATION_STOPPED',), 60)
    res['exploration_timeline'] = timeline
    res['final_phase'], res['final_status'] = m.phase, m.status
    res['exploration_wall_s'], res['exploration_sim_s'] = round(time.time() - w0, 1), round(n.now() - t0, 1)
    rep = sorted(os.listdir(os.path.expanduser('~/.ros/langrobot_missions')))[-1]
    path = os.path.join(os.path.expanduser('~/.ros/langrobot_missions'), rep, 'mission.json')
    res['mission_report'] = json.load(open(path)) if os.path.exists(path) else None
    # final E-stop, authorised reset, controlled recovery with a new goal
    n.spin(3.0)
    te = n.now()
    n.estop()
    res['F1_final_estop'] = stop_times(n, te, 4.0)
    res['F1_held'] = watch_motion(n, 6.0)
    res['F1_recovered'] = n.recover()
    res['F1_no_motion_after_reset'] = watch_motion(n, 6.0)
    lx, ly, lyaw = n.gt['leader']
    res['F1_new_goal'] = _goal(n, m, 'F1', (lx + 1.2 * math.cos(lyaw), ly + 1.2 * math.sin(lyaw), lyaw), 300)
    res['collisions'], res['contacts'] = n.collisions, n.contacts
    res['pass'] = bool(res['assembly']['pass'] and res['final_phase'] in ('COMPLETED', 'EXPLORATION_STOPPED', 'STUCK')
                       and res['mission_report'] and res['mission_report'].get('map_yaml')
                       and res['F1_final_estop']['all_stopped'] and res['F1_held']['all_still']
                       and res['F1_no_motion_after_reset']['all_still'] and not n.collisions)
    res['completed'] = res['final_phase'] == 'COMPLETED'
    return res


def sc_demo_gui(n, args):
    """GUI run: screenshots of RViz and Gazebo after assembly and during exploration."""
    import subprocess
    m = Mission(n)
    res = {'ready': wait_ready(n, m)}
    shots = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'screenshot.py')

    def shot(tag):
        d = os.path.join(OUT, tag)
        os.makedirs(d, exist_ok=True)
        p = subprocess.run(['python3', shots, d, 'RViz', 'Gazebo'], capture_output=True, text=True)
        return p.stdout.strip()
    res['shot_start'] = shot('1_start')
    res['assembly'] = assemble(n, m, 0)
    res['shot_assembled'] = shot('2_assembled')
    res['explore_start'] = m.say('explore start')
    w0 = time.time()
    while time.time() - w0 < float(os.environ.get('GUI_WALL', 900)):
        n.spin(5.0)
    res['shot_exploring'] = shot('3_exploring')
    res['status'] = m.status
    m.say('explore stop', 5.0)
    res['pass'] = res['assembly']['pass']
    return res


SCENARIOS = {'demo_assembly': sc_demo_assembly, 'demo_nav': sc_demo_nav, 'demo_explore': sc_demo_explore,
             'demo_gui': sc_demo_gui}
