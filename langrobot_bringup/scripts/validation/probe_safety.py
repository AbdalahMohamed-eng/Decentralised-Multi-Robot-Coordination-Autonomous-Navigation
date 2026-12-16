"""Safety regression scenarios (used through probe.py): reverse protection, software E-stop, silent
robots, leadership. Verdicts are taken from the FINAL motor commands (/<ns>/cmd_vel_stamped) and
Gazebo ground-truth motion, not only from status messages."""
import json
import math
import os
import signal
import subprocess
import time

from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from probe import FOLLOWERS, LEN, OUT, ROBOTS, SENSORS, _isolate, _stop_all, ready_formation
from probe_faults import count_topic, send_goal, start_driving

REAR = ['rear', 'rear_left', 'rear_right', 'rear_outer_left', 'rear_outer_right']
ADAPTER = '/ultrasonic_sim_adapter'
GOAL = (7.0, 0.0, 0.0)


# ---------------------------------------------------------------- helpers
def watch_motion(n, dur):
    """Over ``dur`` s: largest final command and ground-truth motion of every robot."""
    peak = {r: 0.0 for r in ROBOTS}
    t0, end = n.now(), n.now() + dur
    n.spin(0.2)
    while n.now() < end:
        n.spin(0.05)
        for r in ROBOTS:
            c = n.cmd.get(r)
            if c and n.now() - c[2] < 0.3:
                peak[r] = max(peak[r], abs(c[0]))
    moved = {r: round(n.travelled(r, t0), 3) for r in ROBOTS}
    return {'max_final_cmd_mps': {r: round(v, 3) for r, v in peak.items()}, 'moved_m': moved,
            'all_still': all(v < 1e-3 for v in peak.values()) and all(m < 0.03 for m in moved.values())}


def stop_times(n, t0, dur=4.0):
    """After an E-stop at t0: acknowledgement, zero final command and end of simulated motion.
    Resolution: status / command messages at 20 Hz, ground truth at 20 Hz (0.05 s sim)."""
    w0 = getattr(n, 'estop_wall', None) if getattr(n, 'estop_wall', None) and time.time() - n.estop_wall < 2.0 \
        else n.wall_at(t0)                       # wall time of the request, not of this call
    last_cmd, still = {r: 0.0 for r in ROBOTS}, {}
    end = n.now() + dur
    while n.now() < end:
        n.spin(0.02)
        for r in ROBOTS:
            c = n.cmd.get(r)
            if c and c[2] >= t0 and abs(c[0]) > 1e-3:
                last_cmd[r] = round(c[2] - t0, 3)
            if n.speed(r) < 0.02:
                still.setdefault(r, round(n.now() - t0, 2))
            else:
                still.pop(r, None)
    first_zero, ceased = {}, {}
    for r in ROBOTS:
        first_zero[r] = next((round(t - t0, 3) for t, v in n.cmd_hist.get(r, []) if t >= t0 and abs(v) < 1e-3), None)
        # motion ceased: last ground-truth sample interval after t0 with speed above 2 cm/s
        h = [s for s in n.gt_hist[r] if s[0] >= t0 - 0.2]
        moving = [b[0] for a, b in zip(h, h[1:])
                  if math.hypot(b[1] - a[1], b[2] - a[2]) / max(b[0] - a[0], 1e-6) > 0.02 and b[0] > t0]
        ceased[r] = round(max(moving) - t0, 3) if moving else 0.0
    ack, ack_wall = {}, {}
    for r in ROBOTS:
        hit = next((h for h in n.ack_hist.get(r, []) if h[0] >= t0 and h[2]), None)
        ack[r] = None if hit is None else round(hit[0] - t0, 3)
        ack_wall[r] = None if hit is None else round(hit[1] - w0, 3)
    zero_wall = {r: None if v is None else round(n.wall_at(t0 + v) - w0, 3) for r, v in first_zero.items()}
    ceased_wall = {r: round(n.wall_at(t0 + v) - w0, 3) if v else 0.0 for r, v in ceased.items()}
    worst = lambda d: max((v for v in d.values() if v is not None), default=None)      # noqa: E731
    summary = {'ack_max_sim_s': worst(ack), 'ack_max_wall_s': worst(ack_wall),
               'zero_cmd_max_sim_s': worst(first_zero), 'zero_cmd_max_wall_s': worst(zero_wall),
               'motion_ceased_max_sim_s': worst(ceased), 'motion_ceased_max_wall_s': worst(ceased_wall),
               'acknowledged_robots': sum(v is not None for v in ack.values())}
    return {'summary': summary, 'ack_after_s': ack, 'ack_after_wall_s': ack_wall,
            'first_zero_final_cmd_after_wall_s': zero_wall, 'motion_ceased_after_wall_s': ceased_wall,
            'first_zero_final_cmd_after_s': first_zero, 'motion_ceased_after_s': ceased,
            'last_nonzero_final_cmd_after_s': last_cmd, 'standstill_after_s': still,
            'distance_after_m': {r: round(n.travelled(r, t0), 3) for r in ROBOTS},
            'all_stopped': len(still) == 7}


def acks(n):
    return {r: v['stop_acknowledged'] for r, v in n.fleet.get('robots', {}).items()}


def states(n):
    return {r: v['state'] for r, v in n.fleet.get('robots', {}).items()}


# ---------------------------------------------------------------- reverse protection (bench)
def _reverse(n, r, boxes=(), v=-0.2, w=0.0, dur=6.0, inject=None, inject_at=1.5):
    t0 = n.now()
    placed = []
    for name, dist, lat, sx, sy in boxes:
        x, y, yaw = n.behind(r, dist + sx / 2, lat)
        n.spawn_box(name, x, y, sx, sy, yaw=yaw)
        placed.append(name)
    start = n.gt[r]
    n.nominal = {r: (v, w)}
    t_inj = None
    if inject:
        n.spin(inject_at)
        v_before = n.speed(r)
        inject()
        t_inj = n.now()
    end = n.now() + dur
    while n.now() < end:
        n.spin(0.1)
    s = n.safety[r][0]
    out = {'robot': r, 'command': [v, w], 'moved_m': round(math.hypot(n.gt[r][0] - start[0], n.gt[r][1] - start[1]), 3),
           'final_speed': round(n.speed(r), 3), 'final_cmd': round(n.cmd.get(r, (0,))[0], 3), 'status': int(s.status),
           'detail': s.detail, 'rear_ranges': [None if not math.isfinite(x) else round(x, 3) for x in s.ranges[3:]],
           'min_clearance_m': {p: round(n.min_clear.get((r, p), math.inf), 3) for p in placed},
           'contact': any(c[1] == r and c[2] in placed for c in n.contacts)}
    if t_inj is not None:
        out.update(speed_before_injection=round(v_before, 3), distance_after_injection_m=round(n.travelled(r, t_inj), 3))
    return out, placed


def sc_reverse(n, args):
    res = {'ready': _isolate(n), 'cases': {}}

    def case(name, r, boxes=(), expect='stop', **kw):
        out, placed = _reverse(n, r, boxes, **kw)
        if expect == 'stop':
            out['pass'] = not out['contact'] and out['final_speed'] < 0.02
        elif expect == 'no_motion':
            out['pass'] = out['moved_m'] < 0.03 and out['final_cmd'] == 0.0
        elif expect == 'stops_after_injection':
            out['pass'] = out['final_speed'] < 0.02 and out['distance_after_injection_m'] < 0.2 and \
                out['speed_before_injection'] > 0.1
        elif expect == 'moves':
            out['pass'] = out['moved_m'] > 0.3 and not out['contact']
        out['expect'] = expect
        res['cases'][name] = out
        print(name, out, flush=True)
        _stop_all(n)
        for p in placed:
            n.remove(p)
        n.set_param(ADAPTER, 'drop', [''])
        n.set_param(ADAPTER, 'invalid', [''])
        n.spin(1.5)

    def keys(r, names=REAR):
        return [f'{r}/{s}' for s in names]

    case('R00_clear_reverse_allowed', 'follower_6', expect='moves', dur=3.0)
    # stationary obstacles, 0.8 m behind
    case('R01_stationary_straight', 'follower_6', [('r1', 0.8, 0.0, 0.2, 0.2)])
    case('R02_offset_left_9cm', 'follower_5', [('r2', 0.8, 0.12, 0.1, 0.1)])
    case('R03_offset_right_9cm', 'follower_4', [('r3', 0.8, -0.12, 0.1, 0.1)])
    case('R04_thin_post_centre', 'follower_3', [('r4', 0.8, 0.0, 0.03, 0.03)])
    case('R05_thin_post_offset_5cm', 'follower_2', [('r5', 0.8, 0.05, 0.03, 0.03)])
    case('R06_thin_post_offset_9cm', 'follower_1', [('r6', 0.8, -0.09, 0.03, 0.03)])
    # reversing on an arc into an obstacle on each side
    case('R07_arc_towards_left', 'leader', [('r7', 0.6, 0.30, 0.25, 0.25)], w=-0.2 / 0.8)
    case('R08_arc_towards_right', 'follower_6', [('r8', 0.6, -0.30, 0.25, 0.25)], w=0.2 / 0.8)
    case('R09_fast_reverse_request_0.45', 'follower_5', [('r9', 1.0, 0.0, 0.2, 0.2)], v=-0.45)
    case('R10_obstacle_already_close', 'follower_4', [('r10', 0.06, 0.0, 0.2, 0.2)], expect='stop', dur=3.0)
    # rear sensing unavailable before the command
    n.set_param(ADAPTER, 'drop', keys('follower_3'))
    n.spin(1.0)
    case('R11_rear_unavailable', 'follower_3', expect='no_motion', dur=3.0)
    n.set_param(ADAPTER, 'drop', keys('follower_2', ['rear_left']))
    n.spin(1.0)
    case('R12_one_rear_sensor_missing', 'follower_2', expect='no_motion', dur=3.0)
    n.set_param(ADAPTER, 'invalid', keys('follower_1', ['rear']))
    n.spin(1.0)
    case('R13_rear_reports_invalid', 'follower_1', expect='no_motion', dur=3.0)
    # failures during reverse
    case('R14_disconnect_during_reverse', 'follower_6', expect='stops_after_injection', dur=4.0,
         inject=lambda: n.set_param(ADAPTER, 'drop', keys('follower_6'), wait=False))
    case('R15_garbage_during_reverse', 'follower_5', expect='stops_after_injection', dur=4.0,
         inject=lambda: n.set_param(ADAPTER, 'invalid', keys('follower_5'), wait=False))
    # sensor recovery: resumes only once healthy again, still protected
    n.set_param(ADAPTER, 'drop', keys('follower_4'))
    x, y, yaw = n.behind('follower_4', 1.1)
    n.spawn_box('rec', x, y, 0.2, 0.2, yaw=yaw)
    n.nominal = {'follower_4': (-0.2, 0.0)}
    p0 = n.gt['follower_4']
    n.spin(3.0)
    held = math.hypot(n.gt['follower_4'][0] - p0[0], n.gt['follower_4'][1] - p0[1])
    n.set_param(ADAPTER, 'drop', [''])
    n.spin(8.0)
    moved = math.hypot(n.gt['follower_4'][0] - p0[0], n.gt['follower_4'][1] - p0[1])
    res['cases']['R16_sensor_recovery'] = {
        'moved_while_failed_m': round(held, 3), 'moved_after_recovery_m': round(moved, 3),
        'min_clearance_m': round(n.min_clear.get(('follower_4', 'rec'), math.inf), 3),
        'contact': any(c[2] == 'rec' for c in n.contacts), 'final_speed': round(n.speed('follower_4'), 3)}
    c = res['cases']['R16_sensor_recovery']
    c['pass'] = held < 0.03 and moved > 0.3 and not c['contact'] and c['final_speed'] < 0.02
    print('R16', c, flush=True)
    _stop_all(n)
    n.remove('rec')
    # navigation / recovery path: a Twist from the Nav2 side of the leader (twist_stamper -> supervisor)
    pub = n.create_publisher(Twist, '/leader/cmd_vel', 10)
    for name, box, drop in (('R17_nav_recovery_backup_into_obstacle', True, False),
                            ('R18_nav_recovery_backup_rear_unavailable', False, True)):
        if drop:
            n.set_param(ADAPTER, 'drop', keys('leader'))
        if box:
            x, y, yaw = n.behind('leader', 0.7)
            n.spawn_box('nb', x, y, 0.2, 0.2, yaw=yaw)
        n.spin(1.0)
        p0, t_end = n.gt['leader'], n.now() + 6.0
        while n.now() < t_end:
            m = Twist()
            m.linear.x = -0.2
            pub.publish(m)
            n.spin(0.05)
        moved = math.hypot(n.gt['leader'][0] - p0[0], n.gt['leader'][1] - p0[1])
        o = {'moved_m': round(moved, 3), 'contact': any(c[2] == 'nb' for c in n.contacts),
             'min_clearance_m': round(n.min_clear.get(('leader', 'nb'), math.inf), 3) if box else None,
             'status': n.status('leader'), 'final_speed': round(n.speed('leader'), 3)}
        o['pass'] = (not o['contact'] and o['final_speed'] < 0.02) and (moved < 0.03 if drop else moved > 0.2)
        res['cases'][name] = o
        print(name, o, flush=True)
        n.spin(1.0)
        if box:
            n.remove('nb')
        n.set_param(ADAPTER, 'drop', [''])
        n.spin(1.5)
    res['robot_collisions'] = n.collisions
    res['pass'] = all(c['pass'] for c in res['cases'].values()) and not n.collisions
    return res


# ---------------------------------------------------------------- software E-stop
def _estop_cycle(n, label, resume_goal=None):
    """E-stop now; verify stop, latching, refusal paths, two-step recovery."""
    t0 = n.now()
    n.estop()
    out = {'stop': stop_times(n, t0)}
    out['acknowledged'] = acks(n)
    out['states'] = states(n)
    out['after_estop_topic_silent'] = watch_motion(n, 5.0)               # message gone: must stay stopped
    n.operator('resume probe 0000')
    out['resume_without_reset_state'] = n.fleet.get('swarm')
    n.operator('reset')
    out['anonymous_reset_state'] = n.fleet.get('swarm')
    n.spin(1.5)
    out['reset_blockers'] = n.fleet.get('blockers')
    n.operator('reset probe', 1.5)
    out['after_reset_state'] = n.fleet.get('swarm')
    out['after_reset'] = watch_motion(n, 4.0)                            # reset alone: no motion
    n.operator('resume probe ffff!', 1.0)
    out['wrong_code_state'] = n.fleet.get('swarm')
    out['resumed'] = n.recover()
    out['after_resume_without_new_goal'] = watch_motion(n, 4.0)
    if resume_goal:
        send_goal(n, *resume_goal)
        out['moves_after_new_goal'] = n.wait_for(lambda: n.speed('leader') > 0.1, 60, 'leader moving again')
    out['pass'] = (out['stop']['all_stopped'] and all(out['acknowledged'].values()) and len(out['acknowledged']) == 7
                   and out['after_estop_topic_silent']['all_still'] and out['resume_without_reset_state'] == 'ESTOP'
                   and out['anonymous_reset_state'] == 'ESTOP' and out['after_reset_state'] == 'HELD'
                   and out['after_reset']['all_still'] and out['wrong_code_state'] == 'HELD' and out['resumed']
                   and out.get('moves_after_new_goal', True) and not n.collisions)
    print(label, 'pass', out['pass'], json.dumps(out)[:900], flush=True)
    return out


def sc_estop_nav(n, args):
    """E-stop during leader navigation and follower tracking, then during obstacle avoidance."""
    res = {'driving': start_driving(n, GOAL, 5.0)}
    res['moving_at_estop'] = {r: round(n.speed(r), 3) for r in ROBOTS}
    res['E1_navigation_and_tracking'] = _estop_cycle(n, 'E1', GOAL)
    n.spin(3.0)
    x, y, yaw = n.ahead('leader', 0.9)
    n.spawn_box('avoid', x, y + 0.1, 0.25, 0.25, yaw=yaw)
    n.spin(1.5)
    res['E2_during_obstacle_avoidance'] = _estop_cycle(n, 'E2')
    res['obstacle_contact'] = any(c[2] == 'avoid' for c in n.contacts)
    res['pass'] = res['E1_navigation_and_tracking']['pass'] and res['E2_during_obstacle_avoidance']['pass'] \
        and not res['obstacle_contact']
    return res


def sc_estop_fault(n, args):
    """E-stop while a robot is already faulted; reset refused while a safety sensor is unhealthy;
    motion attempts while latched; and a publisher that bypasses the supervisor (known gap)."""
    res = {'driving': start_driving(n, GOAL, 4.0)}
    n.set_param(ADAPTER, 'drop', ['follower_2/front'])
    n.spin(3.0)
    res['fault_before_estop'] = {'swarm': n.fleet.get('swarm'), 'follower_2': states(n).get('follower_2')}
    t0 = n.now()
    n.estop()
    res['stop'] = stop_times(n, t0, 3.0)
    res['swarm'] = n.fleet.get('swarm')
    # attempted motion on every nominal input while latched (what Nav2 / assembly / followers would do)
    n.nominal = {r: (0.3, 0.1) for r in ROBOTS}
    res['forward_attempt'] = watch_motion(n, 3.0)
    n.nominal = {r: (-0.2, 0.0) for r in ROBOTS}
    res['reverse_attempt'] = watch_motion(n, 3.0)
    n.nominal = {}
    send_goal(n, *GOAL)
    res['nav_goal_attempt'] = watch_motion(n, 4.0)
    n.operator('reset probe', 2.0)
    res['reset_with_failed_sensor'] = {'swarm': n.fleet.get('swarm'), 'blockers': n.fleet.get('blockers')}
    n.set_param(ADAPTER, 'drop', ['follower_2/rear'])
    n.spin(4.0)
    n.operator('reset probe', 2.0)
    res['reset_with_failed_rear_sensor'] = {'swarm': n.fleet.get('swarm'), 'blockers': n.fleet.get('blockers')}
    n.set_param(ADAPTER, 'drop', [''])
    n.spin(4.0)
    res['recovered'] = n.recover()
    res['after_recovery'] = watch_motion(n, 4.0)
    # GAP DOCUMENTATION: a node that publishes the controller reference directly is not stopped
    pub = n.create_publisher(TwistStamped, '/follower_6/cmd_vel_stamped', 10)
    n.estop()
    n.spin(2.0)
    p0, end = n.gt['follower_6'], n.now() + 2.0
    while n.now() < end:
        m = TwistStamped()
        m.header.stamp = n.get_clock().now().to_msg()
        m.twist.linear.x = -0.1
        pub.publish(m)
        n.spin(0.03)
    res['bypass_publisher_moved_m_during_estop'] = round(math.hypot(n.gt['follower_6'][0] - p0[0],
                                                                  n.gt['follower_6'][1] - p0[1]), 3)
    res['bypass_detected_events'] = [e for e in n.events if 'publisher' in e]
    res['pass'] = (res['stop']['all_stopped'] and res['swarm'] == 'ESTOP' and res['forward_attempt']['all_still']
                   and res['reverse_attempt']['all_still'] and res['nav_goal_attempt']['all_still']
                   and res['reset_with_failed_sensor']['swarm'] == 'ESTOP'
                   and res['reset_with_failed_rear_sensor']['swarm'] == 'ESTOP' and res['recovered']
                   and res['after_recovery']['all_still'] and not n.collisions)
    return res


def sc_estop_bench(n, args):
    """E-stop on a robot driving forward and one reversing (bench, no fleet monitor: direct topic only)."""
    res = {'ready': _isolate(n)}
    n.nominal = {'leader': (0.35, 0.0), 'follower_6': (-0.25, 0.0)}
    n.spin(3.0)
    res['speed_before'] = {r: round(n.speed(r), 3) for r in ('leader', 'follower_6')}
    t0 = n.now()
    n.estop()
    res['stop'] = stop_times(n, t0, 3.0)
    res['commands_continue_after_estop'] = watch_motion(n, 4.0)
    res['pass'] = (min(res['speed_before'].values()) > 0.15 and res['stop']['all_stopped']
                   and res['commands_continue_after_estop']['all_still'])
    n.nominal = {}
    return res


def sc_reverse_faults(n, args):
    """Plausible-but-wrong rear readings and frozen measurement times (bench)."""
    res = {'ready': _isolate(n), 'cases': {}}

    def keys(r, names):
        return [f'{r}/{s}' for s in names]

    def case(name, r, setup, expect, **kw):
        setup()
        n.spin(0.5)
        out, placed = _reverse(n, r, [(name, 0.8, 0.0, 0.2, 0.2)], **kw)
        out['expect'] = expect
        out['pass'] = (not out['contact'] and out['final_speed'] < 0.02) if expect == 'stop' else out['contact']
        res['cases'][name] = out
        print(name, out, flush=True)
        _stop_all(n)
        for q in placed:
            n.remove(q)
        for hook in ('stuck_clear', 'frozen'):
            n.set_param(ADAPTER, hook, [''])
        n.spin(2.0)

    case('X1_one_rear_stuck_reporting_clear', 'follower_6',
         lambda: n.set_param(ADAPTER, 'stuck_clear', keys('follower_6', ['rear'])), 'stop')
    case('X2_all_rear_stuck_reporting_clear_KNOWN_LIMIT', 'follower_5',
         lambda: n.set_param(ADAPTER, 'stuck_clear', keys('follower_5', REAR)), 'contact (undetectable)')
    case('X3_timestamps_frozen_during_reverse', 'follower_4', lambda: None, 'stop',
         inject=lambda: n.set_param(ADAPTER, 'frozen', keys('follower_4', ['rear']), wait=False))
    res['pass'] = all(c['pass'] for c in res['cases'].values())
    res['unresolved'] = 'X2: all rear sensors reporting plausible-but-wrong clear readings is not detectable'
    return res


def sc_estop_network(n, args):
    """E-stop with a degraded network, and with one robot cut off from the network entirely."""
    res = {'driving': start_driving(n, GOAL, 4.0)}
    # N1: one robot's radio is down: it cannot receive the stop; its own heartbeat watchdog must act.
    t0 = n.now()
    n.set_param('/follower_3/ultrasonic_safety', 'radio_loss', 1.0, wait=False)
    n.wait_for(lambda: n.cmd.get('follower_3', (1,))[0] == 0.0 and n.speed('follower_3') < 0.02, 20, 'f3 stop')
    res['N1_cut_off_robot_stops_by_itself_s'] = round(n.now() - t0, 2)
    n.estop()
    n.spin(3.0)
    res['N1_all'] = watch_motion(n, 4.0)
    n.set_param('/follower_3/ultrasonic_safety', 'radio_loss', 0.0)
    res['N1_after_reconnect'] = watch_motion(n, 4.0)
    res['N1_recovered'] = n.recover()
    send_goal(n, *GOAL)
    res['moving_again'] = n.wait_for(lambda: n.speed('leader') > 0.1, 60, 'leader moving')
    n.spin(2.0)
    # N2: 50 % loss of every inter-robot message on every supervisor, then E-stop
    for r in ROBOTS:
        n.set_param(f'/{r}/ultrasonic_safety', 'radio_loss', 0.5, wait=False)
    n.spin(1.0)
    t0 = n.now()
    n.estop(1)                      # a single, possibly lost, direct message: the heartbeat state must carry it
    res['N2_lossy'] = stop_times(n, t0)
    res['N2_lossy_hold'] = watch_motion(n, 4.0)
    for r in ROBOTS:
        n.set_param(f'/{r}/ultrasonic_safety', 'radio_loss', 0.0)
    res['N2_recovered'] = n.recover()
    send_goal(n, *GOAL)
    n.wait_for(lambda: n.speed('leader') > 0.1, 60, 'leader moving')
    n.spin(2.0)
    # N3: total network loss (every robot)
    t0 = n.now()
    for r in ROBOTS:
        n.set_param(f'/{r}/ultrasonic_safety', 'radio_loss', 1.0, wait=False)
    res['N3_total_loss'] = stop_times(n, t0, 5.0)
    for r in ROBOTS:
        n.set_param(f'/{r}/ultrasonic_safety', 'radio_loss', 0.0)
    res['N3_after_restore_without_operator'] = watch_motion(n, 5.0)
    res['N3_recovered'] = n.recover()
    res['pass'] = (res['N1_all']['all_still'] and res['N1_after_reconnect']['all_still'] and res['N1_recovered']
                   and res['N2_lossy']['all_stopped'] and res['N2_lossy_hold']['all_still']
                   and res['N3_total_loss']['all_stopped'] and res['N3_after_restore_without_operator']['all_still']
                   and res['N3_recovered'] and not n.collisions)
    return res


def _argv(n, *needles):
    pid = n.pids(*needles)[0]
    return pid, [a.decode() for a in open(f'/proc/{pid}/cmdline', 'rb').read().split(b'\0')[:-1]]


def sc_estop_restart(n, args):
    """A safety supervisor is killed and restarted during an E-stop, and again while running."""
    res = {'driving': start_driving(n, GOAL, 4.0)}
    n.estop()
    n.spin(2.0)
    pid, argv = _argv(n, 'ultrasonic_safety', '__ns:=/follower_2')
    os.kill(pid, signal.SIGKILL)
    n.spin(2.0)
    p = subprocess.Popen(argv, stdout=open(os.path.join(OUT, 'restart.log'), 'w'), stderr=subprocess.STDOUT)
    res['S1_restart_during_estop'] = watch_motion(n, 6.0)
    res['S1_ack'] = acks(n)
    n.operator('reset probe', 3.0)
    res['S1_recovered'] = n.recover()
    send_goal(n, *GOAL)
    n.wait_for(lambda: n.speed('leader') > 0.1, 60, 'leader moving')
    n.spin(3.0)
    pid, argv = _argv(n, 'ultrasonic_safety', '__ns:=/follower_4')
    os.kill(pid, signal.SIGKILL)
    n.spin(2.5)
    p2 = subprocess.Popen(argv, stdout=open(os.path.join(OUT, 'restart2.log'), 'w'), stderr=subprocess.STDOUT)
    n.spin(3.0)
    res['S2_swarm_after_running_restart'] = n.fleet.get('swarm')
    res['S2_motion_without_operator'] = watch_motion(n, 5.0)
    res['S2_recovered'] = n.recover()
    res['pass'] = (res['S1_restart_during_estop']['all_still'] and res['S1_recovered']
                   and res['S2_swarm_after_running_restart'] == 'HELD'
                   and res['S2_motion_without_operator']['all_still'] and res['S2_recovered'] and not n.collisions)
    p.kill()
    p2.kill()
    return res


# ---------------------------------------------------------------- silent robots
def _slam_watch(n, dur=6.0):
    stamps = []
    sub = n.create_subscription(OccupancyGrid, '/map', lambda m: stamps.append(m.header.stamp.sec),
                                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    hz = count_topic(n, '/leader/scan_filtered', LaserScan, dur)
    n.destroy_subscription(sub)
    return {'scan_filtered_hz': hz, 'map_messages': len(stamps)}


def _silent(n, res, inject, restore, victims, label, expect_state, narrow=False):
    res['driving'] = start_driving(n, GOAL, 4.0)
    res['slam_before'] = _slam_watch(n, 4.0)
    if narrow:
        v = victims[0]
        x, y, yaw = n.gt[v]
        for k, side in enumerate((0.24, -0.24)):
            n.spawn_box(f'wall{k}', x - side * math.sin(yaw), y + side * math.cos(yaw), 0.4, 0.08, yaw=yaw)
    t0 = n.now()
    inject()
    n.spin(5.0)
    res['fleet_after'] = n.fleet.get('swarm')
    res['states_after'] = states(n)
    res['victim_report'] = {v: n.fleet['robots'][v] for v in victims}
    res['held'] = watch_motion(n, 5.0)
    res['slam_during'] = _slam_watch(n, 6.0)
    n.operator(f"resume probe {n.fleet.get('resume_code')}")
    res['resume_refused_while_silent'] = n.fleet.get('swarm') == 'HELD'
    res['blockers_while_silent'] = n.fleet.get('blockers')
    res['detection_s'] = None
    for e in n.events:
        if 'FAULT' in e and float(e.split()[0]) >= t0:
            res['detection_s'] = round(float(e.split()[0]) - t0, 2)
            break
    if restore:
        restore()
        n.spin(6.0)
        res['states_after_return'] = states(n)
        res['no_motion_after_return'] = watch_motion(n, 4.0)
        res['recovered'] = n.recover()
        send_goal(n, *GOAL)
        res['moves_again'] = n.wait_for(lambda: n.speed('leader') > 0.1, 60, 'leader moving')
        n.spin(25.0)
        res['rejoin'] = {r: {'along': round(m.along_track_error, 2), 'status': int(m.status)}
                         for r, (m, _) in sorted(n.fstate.items())}
    res['obstacle_contacts'] = n.contacts
    res['slam_ok'] = res['slam_during']['scan_filtered_hz'] > 0.8 * res['slam_before']['scan_filtered_hz']
    res['pass'] = (res['driving'] and res['fleet_after'] == 'HELD' and res['held']['all_still']
                   and res['resume_refused_while_silent'] and res['slam_ok'] and not n.collisions and not n.contacts
                   and all(res['states_after'][v] == expect_state and res['victim_report'][v]['pose'] is not None
                           and res['victim_report'][v]['pose_stale'] for v in victims)
                   and (not restore or (res['no_motion_after_return']['all_still'] and res['recovered']
                                        and res['moves_again'])))
    print(label, 'pass', res['pass'], flush=True)
    return res


def _radio(n, victims, value, nodes=('controller', 'supervisor')):
    for v in victims:
        if 'controller' in nodes:
            n.set_param(f'/{v}_controller', 'radio_loss', value, wait=False)
        if 'supervisor' in nodes:
            n.set_param(f'/{v}/ultrasonic_safety', 'radio_loss', value, wait=False)


def sc_silent_heartbeat(n, args):
    """Follower state heartbeat stops (controller messages lost), then returns."""
    v = ['follower_2']
    return _silent(n, {}, lambda: _radio(n, v, 1.0, ('controller',)), lambda: _radio(n, v, 0.0, ('controller',)),
                   v, 'heartbeat', 'COMMUNICATION_LOST')


def sc_silent_crash(n, args):
    """Follower controller process crashes, then is restarted."""
    box = {}

    def inject():
        pid, box['argv'] = _argv(n, '__node:=follower_2_controller')
        os.kill(pid, signal.SIGKILL)

    def restore():
        box['p'] = subprocess.Popen(box['argv'], stdout=open(os.path.join(OUT, 'restart.log'), 'w'),
                                    stderr=subprocess.STDOUT)
    return _silent(n, {}, inject, restore, ['follower_2'], 'crash', 'COMMUNICATION_LOST')


def sc_silent_wifi(n, args):
    """Follower radio link down (state, supervisor status and all inbound messages), then restored."""
    v = ['follower_3']
    return _silent(n, {}, lambda: _radio(n, v, 1.0), lambda: _radio(n, v, 0.0), v, 'wifi', 'COMMUNICATION_LOST')


def sc_silent_multi(n, args):
    v = ['follower_2', 'follower_5']
    return _silent(n, {}, lambda: _radio(n, v, 1.0), lambda: _radio(n, v, 0.0), v, 'multi', 'COMMUNICATION_LOST')


def sc_silent_narrow(n, args):
    """A follower goes silent between two walls: nobody may drive through it."""
    v = ['follower_2']
    return _silent(n, {}, lambda: _radio(n, v, 1.0), None, v, 'narrow', 'COMMUNICATION_LOST', narrow=True)


def sc_silent_localisation(n, args):
    """Follower loses its position source (sim_positioning restarted without it), then regains it."""
    import yaml
    here = os.path.dirname(os.path.abspath(__file__))
    form = yaml.safe_load(open(os.path.join(here, '..', '..', 'config', 'formation.yaml'))).get('sim_positioning', {})
    box = {}

    def positioning(robots, log):
        a = ['ros2', 'run', 'langrobot_formation', 'sim_positioning', '--ros-args', '-p', 'use_sim_time:=true',
             '-p', 'robots:=[' + ','.join(robots) + ']', '-p', 'leader_spawn:=[0.0,0.0,0.0]']
        for k, val in form.items():
            a += ['-p', f'{k}:={val}']
        return subprocess.Popen(a, stdout=open(os.path.join(OUT, log), 'w'), stderr=subprocess.STDOUT)

    def inject():
        n.kill(signal.SIGKILL, 'sim_positioning', '--ros-args')
        box['p'] = positioning([f for f in FOLLOWERS if f != 'follower_3'], 'pos1.log')

    def restore():
        box['p'].kill()
        n.kill(signal.SIGKILL, 'sim_positioning', '--ros-args')
        box['p2'] = positioning(FOLLOWERS, 'pos2.log')
    return _silent(n, {}, inject, restore, ['follower_3'], 'localisation', 'LOCALISATION_INVALID')


# ---------------------------------------------------------------- leadership
def _impostor(n, dur):
    """Publish a fabricated leader (robot id 3) with a trajectory leading away; nobody may move."""
    from langrobot_msgs.msg import LeaderState, LeaderTrajectory
    sp = n.create_publisher(LeaderState, '/langrobot/leader_state', 10)
    tp = n.create_publisher(LeaderTrajectory, '/langrobot/leader_trajectory', 10)
    x0 = n.gt['leader'][0]
    t0, end = n.now(), n.now() + dur
    k = 0
    while n.now() < end:
        k += 1
        s = LeaderState()
        s.header.stamp = n.get_clock().now().to_msg()
        s.header.frame_id = 'map'
        s.seq, s.robot_id, s.linear_velocity = 100000 + k, 3, 0.3
        s.pose.position.x, s.distance_travelled = x0 + 2.0, 100.0
        tr = LeaderTrajectory()
        tr.header, tr.robot_id = s.header, 3
        tr.s = [i * 0.5 for i in range(180, 205)]
        tr.x = [x0 + 2.0 + (v - 100.0) for v in tr.s]
        tr.y = [0.5] * len(tr.s)
        sp.publish(s)
        tp.publish(tr)
        n.spin(0.05)
    n.destroy_publisher(sp)
    n.destroy_publisher(tp)
    moved = {r: round(n.travelled(r, t0), 3) for r in ROBOTS}
    return {'moved_m': moved, 'all_still': all(m < 0.03 for m in moved.values())}


def _leader_fault(n, inject, restore, label, goal_after=True):
    res = {'driving': start_driving(n, GOAL, 4.0)}
    res['leadership_before'] = n.fleet.get('leadership')
    t0 = n.now()
    inject()
    res['response'] = stop_times(n, t0, 6.0)
    n.spin(3.0)
    res['swarm'] = n.fleet.get('swarm')
    res['leadership_after'] = n.fleet.get('leadership')
    res['states'] = states(n)
    res['held'] = watch_motion(n, 5.0)
    n.operator(f"resume probe {n.fleet.get('resume_code')}", 3.0)
    res['resume_while_leader_failed'] = n.fleet.get('swarm')
    res['leadership_events'] = [e for e in n.events if 'LEADERSHIP' in e]
    if restore:
        restore()
        n.spin(6.0)
        res['no_motion_after_leader_returns'] = watch_motion(n, 4.0)
        res['leader_returned_no_takeover'] = n.fleet.get('leadership')
        res['recovered'] = n.recover(timeout=60)
        res['leadership_final'] = n.fleet.get('leadership')
        res['no_motion_after_resume_without_command'] = watch_motion(n, 3.0)
        # with the swarm running and standing still, a fabricated leader must not move anybody
        res['impostor_leader'] = _impostor(n, 4.0)
        if goal_after:
            # 'regoal' requires an intact formation (operator precondition): wait for it, as an operator would
            res['formation_before_regoal'] = n.wait_for(
                lambda: (n.fleet.get('formation') or {}).get('state') == 'INTACT', 30, 'formation INTACT')
            n.operator('regoal probe')
            res['moves_again'] = n.wait_for(lambda: n.speed('leader') > 0.1, 60, 'leader moving')
    res['preserved_goal'] = n.fleet.get('preserved_goal')
    lead = res['leadership_after'] or {}
    res['pass'] = (res['driving'] and res['response']['all_stopped'] and res['held']['all_still']
                   and res['swarm'] in ('HELD', 'ESTOP') and lead.get('leader_id') is None
                   and lead.get('state') in ('SAFE_STOP', 'NO_LEADER') and res['resume_while_leader_failed'] != 'RUN'
                   and not n.collisions and res.get('impostor_leader', {'all_still': True})['all_still']
                   and (not restore or (res['no_motion_after_resume_without_command']['all_still'] and res['no_motion_after_leader_returns']['all_still'] and res['recovered']
                                        and res.get('moves_again', True) and res['leadership_final']['leader_id'] == 1)))
    print(label, 'pass', res['pass'], flush=True)
    return res


def sc_leader_crash(n, args):
    """Leader state process crashes and is restarted."""
    box = {}

    def inject():
        pid, box['argv'] = _argv(n, 'leader_state_publisher', '--ros-args')
        os.kill(pid, signal.SIGKILL)

    def restore():
        subprocess.Popen(box['argv'], stdout=open(os.path.join(OUT, 'restart.log'), 'w'), stderr=subprocess.STDOUT)
    return _leader_fault(n, inject, restore, 'leader_crash')


LEADER_PROCS = ('__ns:=/leader', 'leader_state_publisher', 'teammate_scan_filter', 'slam_toolbox')


def sc_leader_computer(n, args):
    def sig(s):
        for needle in LEADER_PROCS:
            n.kill(s, needle)
    return _leader_fault(n, lambda: sig(signal.SIGSTOP), lambda: sig(signal.SIGCONT), 'leader_computer')


def sc_leader_lidar(n, args):
    import re
    import yaml
    box = {}

    def bridge(drop_scan, log):
        d = re.search(r'generated params in (\S+)', open(os.path.join(OUT, 'launch.log')).read()).group(1)
        cfg = yaml.safe_load(open(os.path.join(d, 'bridge.yaml')))
        if drop_scan:
            cfg = [e for e in cfg if e['ros_topic_name'] != '/leader/scan']
        path = os.path.join(OUT, f'{log}.yaml')
        yaml.safe_dump(cfg, open(path, 'w'))
        return subprocess.Popen(['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge', '--ros-args', '-r',
                                 f'__node:={log}', '-p', f'config_file:={path}', '-p', 'use_sim_time:=true'],
                                stdout=open(os.path.join(OUT, f'{log}.log'), 'w'), stderr=subprocess.STDOUT)

    def inject():
        n.kill(signal.SIGKILL, 'parameter_bridge', 'langrobot_bridge')
        box['p'] = bridge(True, 'bridge_noscan')

    def restore():
        n.kill(signal.SIGKILL, 'parameter_bridge', 'bridge_noscan')
        box['p2'] = bridge(False, 'bridge_full')
    return _leader_fault(n, inject, restore, 'leader_lidar')


def sc_leader_localisation(n, args):
    return _leader_fault(n, lambda: n.kill(signal.SIGSTOP, 'async_slam_toolbox_node'),
                         lambda: n.kill(signal.SIGCONT, 'async_slam_toolbox_node'), 'leader_localisation')


def sc_leader_motor(n, args):
    def switch(flag):
        p = subprocess.Popen(['ros2', 'control', 'switch_controllers', flag, 'ackermann_controller',
                              '-c', '/leader/controller_manager'], stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        while p.poll() is None:
            n.spin(0.05)

    def restore():
        switch('--activate')
        n.spin(2.0)
        n.operator('clear leader', 1.0)
    return _leader_fault(n, lambda: switch('--deactivate'), restore, 'leader_motor')


def sc_leader_wifi(n, args):
    def radio(v):
        n.set_param('/leader/ultrasonic_safety', 'radio_loss', v, wait=False)
        n.set_param('/leader_state_publisher', 'publish_enabled', v == 0.0, wait=False)
    return _leader_fault(n, lambda: radio(1.0), lambda: radio(0.0), 'leader_wifi')


def sc_coordinator_loss(n, args):
    """The fleet monitor (coordinator) crashes, restarts; then a second one appears (split brain)."""
    res = {'driving': start_driving(n, GOAL, 4.0)}
    pid, argv = _argv(n, 'fleet_monitor', '--ros-args')
    t0 = n.now()
    os.kill(pid, signal.SIGKILL)
    res['C1_loss'] = stop_times(n, t0, 6.0)
    res['C1_held'] = watch_motion(n, 4.0)
    p = subprocess.Popen(argv, stdout=open(os.path.join(OUT, 'monitor2.log'), 'w'), stderr=subprocess.STDOUT)
    n.spin(8.0)
    res['C2_no_motion_after_restart'] = watch_motion(n, 5.0)
    res['C2_recovered'] = n.recover()
    send_goal(n, *GOAL)
    res['C2_moves_again'] = n.wait_for(lambda: n.speed('leader') > 0.1, 60, 'leader moving')
    n.spin(3.0)
    t0 = n.now()
    p2 = subprocess.Popen(argv, stdout=open(os.path.join(OUT, 'monitor3.log'), 'w'), stderr=subprocess.STDOUT)
    n.spin(10.0)
    res['C3_two_authorities'] = watch_motion(n, 6.0)
    p2.kill()
    n.spin(3.0)
    res['C3_no_motion_after_duplicate_gone'] = watch_motion(n, 4.0)
    res['C3_recovered'] = n.recover()
    res['pass'] = (res['C1_loss']['all_stopped'] and res['C1_held']['all_still']
                   and res['C2_no_motion_after_restart']['all_still'] and res['C2_recovered'] and res['C2_moves_again']
                   and res['C3_two_authorities']['all_still'] and res['C3_no_motion_after_duplicate_gone']['all_still']
                   and res['C3_recovered'] and not n.collisions)
    p.kill()
    return res


# ---------------------------------------------------------------- curved navigation
def sc_nav_curves(n, args):
    """Chain of goals with left/right turns (same goals as config/test_scenarios.yaml)."""
    res = {'ready': ready_formation(n, 3.0), 'goals': []}
    n.wait_for(lambda: n.count_subscribers('/leader/goal_pose') >= 1, 180, 'bt_navigator')
    status = {}
    from action_msgs.msg import GoalStatusArray
    n.create_subscription(GoalStatusArray, '/leader/navigate_to_pose/_action/status',
                          lambda m: status.update(s=m.status_list[-1].status if m.status_list else None), 10)
    for g in ((4.0, 0.0, 0.0), (5.0, 3.0, 1.5708), (1.5, 3.5, 3.1416), (-3.5, 6.5, 1.5708)):
        status.clear()
        t0, w0 = n.now(), time.time()
        send_goal(n, *g)
        n.spin(3.0)
        n.wait_for(lambda: status.get('s') in (4, 5, 6) and all(n.speed(r) < 0.02 for r in ROBOTS)
                   or n.fleet.get('swarm') != 'RUN', 300, f'goal {g}')
        n.spin(2.0)
        o = {'goal': g, 'nav_status': status.get('s'), 'sim_s': round(n.now() - t0, 1),
             'wall_s': round(time.time() - w0, 1),
             'position_error_m': round(math.hypot(n.gt['leader'][0] - g[0], n.gt['leader'][1] - g[1]), 3),
             'heading_error_rad': round(abs(math.atan2(math.sin(n.gt['leader'][2] - g[2]),
                                                       math.cos(n.gt['leader'][2] - g[2]))), 3),
             'max_cross_m': round(max(abs(m.cross_track_error) for m, _ in n.fstate.values()), 3),
             'max_along_m': round(max(abs(m.along_track_error) for m, _ in n.fstate.values()), 3),
             'swarm': n.fleet.get('swarm'), 'min_pair_m': round(n.min_pair, 3)}
        res['goals'].append(o)
        print(o, flush=True)
    res['pass'] = all(o['nav_status'] == 4 and o['swarm'] == 'RUN' for o in res['goals']) and not n.collisions
    return res


# ---------------------------------------------------------------- swarm assembly
def sc_assembly(n, args):
    """Swarm mode: wait for assembly to finish (args: [estop|rearloss])."""
    mode = args.rest[0] if args.rest else ''
    res = {'ready': n.wait_for(lambda: len(n.gt) == 7 and len(n.safety) == 7 and n.phase is not None, 300, 'robots')}
    reverse_seen = {}
    injected = False
    wall = time.time()
    while time.time() - wall < float(os.environ.get('ASSEMBLY_WALL', 1500)):
        n.spin(0.2)
        phase = (n.phase or '').split(':')[0]
        rev = [r for r, c in n.cmd.items() if c[0] < -0.05 and n.now() - c[2] < 0.3]
        for r in rev:
            reverse_seen[r] = reverse_seen.get(r, 0) + 1
        if mode == 'estop' and not injected and phase in ('ASSEMBLY_EXECUTION', 'ASSEMBLING') and rev:
            injected = True
            res['reverse_robots_at_estop'] = rev
            res['estop_during_assembly_and_reverse'] = _estop_cycle(n, 'E3')
        if mode == 'rearloss' and not injected and phase in ('ASSEMBLY_EXECUTION', 'ASSEMBLING') and rev:
            injected = True
            r = rev[0]
            t0 = n.now()
            n.set_param(ADAPTER, 'drop', [f'{r}/{s}' for s in REAR], wait=False)
            backwards = []
            n.spin(0.8)
            end = n.now() + 8.0
            while n.now() < end:
                n.spin(0.05)
                c = n.cmd.get(r)
                if c and c[0] < -1e-3:
                    backwards.append(round(n.now() - t0, 2))
            res['rear_loss_during_assembly'] = {'robot': r, 'reverse_commands_after_0.8s': len(backwards),
                                                'speed_after': round(n.speed(r), 3), 'pass': not backwards}
            n.set_param(ADAPTER, 'drop', [''])
        if phase in ('READY', 'FAILED', 'STUCK', 'COMPLETED', 'EXPLORING'):
            break
    res['final_phase'] = n.phase
    res['assembly_done_sim_s'] = next((t for t, p in n.phase_log if p.startswith('READY')), None)
    res['reverse_command_samples'] = reverse_seen
    reports = sorted(os.listdir(os.path.expanduser('~/.ros/langrobot_missions')))
    path = os.path.join(os.path.expanduser('~/.ros/langrobot_missions'), reports[-1], 'assembly.json')
    if os.path.exists(path):
        res['assembly_report'] = json.load(open(path))
    inj = res.get('estop_during_assembly_and_reverse') or res.get('rear_loss_during_assembly')
    res['injected'] = injected
    res['pass'] = (n.phase or '').startswith('READY') and not n.collisions and (not mode or bool(inj and inj['pass']))
    return res


SCENARIOS = {'estop_fault': sc_estop_fault, 'estop_bench': sc_estop_bench, 'reverse_faults': sc_reverse_faults,
             'reverse': sc_reverse, 'estop_nav': sc_estop_nav, 'estop_network': sc_estop_network,
             'estop_restart': sc_estop_restart, 'silent_heartbeat': sc_silent_heartbeat,
             'silent_crash': sc_silent_crash, 'silent_wifi': sc_silent_wifi, 'silent_multi': sc_silent_multi,
             'silent_narrow': sc_silent_narrow, 'silent_localisation': sc_silent_localisation,
             'leader_crash': sc_leader_crash, 'leader_computer': sc_leader_computer,
             'leader_lidar': sc_leader_lidar, 'leader_localisation': sc_leader_localisation,
             'leader_motor': sc_leader_motor, 'leader_wifi': sc_leader_wifi,
             'coordinator_loss': sc_coordinator_loss, 'nav_curves': sc_nav_curves, 'assembly': sc_assembly}
