"""Formation-level fault scenarios (used through probe.py). One scenario per simulation run.

The column drives a navigation goal on the leader's Nav2; a fault is injected while it moves.
Every robot/mission response is measured on Gazebo ground truth.
"""
import math
import os
import re
import signal
import subprocess
import time

import yaml
from geometry_msgs.msg import PoseStamped, TransformStamped

from langrobot_msgs.msg import SafetyStatus
from probe import FOLLOWERS, IDS, OUT, ROBOTS, ready_formation

GOAL_STRAIGHT = (6.0, 0.0, 0.0)


def goal_pub(n):
    if not hasattr(n, '_goal_pub'):
        n._goal_pub = n.create_publisher(PoseStamped, '/leader/goal_pose', 10)
    return n._goal_pub


def send_goal(n, x, y, yaw):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = n.get_clock().now().to_msg()
    p.pose.position.x, p.pose.position.y = float(x), float(y)
    p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    goal_pub(n).publish(p)


def start_driving(n, goal=GOAL_STRAIGHT, settle=6.0):
    """Formation ready, Nav2 active, goal sent, every robot moving for ``settle`` s."""
    ok = ready_formation(n, 3.0)
    ok = ok and n.wait_for(lambda: goal_pub(n).get_subscription_count() >= 1, 180, 'bt_navigator goal subscription')
    t_end = time.time() + 200
    moving = False
    while ok and not moving and time.time() < t_end:
        send_goal(n, *goal)
        moving = n.wait_for(lambda: n.speed('leader') > 0.1, 15, 'leader moving')
    if moving:
        n.spin(settle)
    return moving


def speeds(n):
    return {r: round(n.speed(r), 3) for r in ROBOTS}


def observe(n, t_inj, dur, label='', every=2.0):
    """Timeline of speeds / statuses after an injection, plus time each robot came to rest."""
    rows, still = [], {}
    end = n.now() + dur
    nxt = n.now()
    while n.now() < end:
        n.spin(0.1)
        for r in ROBOTS:
            if r not in still and n.now() - t_inj > 0.3 and n.speed(r) < 0.02:
                still[r] = round(n.now() - t_inj, 2)
            elif r in still and n.speed(r) > 0.05:
                del still[r]                      # moved again
        if n.now() >= nxt:
            nxt += every
            rows.append({'t': round(n.now() - t_inj, 1), 'speed': speeds(n), 'follower_status': n.follower_status(),
                         'safety': {r: n.status(r) for r in ROBOTS},
                         'leader_xy': [round(v, 2) for v in n.gt['leader'][:2]]})
    return {'timeline': rows, 'standstill_since_s': still,
            'distance_after_injection_m': {r: round(n.travelled(r, t_inj), 3) for r in ROBOTS},
            'final_speed': speeds(n), 'final_follower_status': n.follower_status(),
            'final_safety': {r: n.status(r) for r in ROBOTS},
            'collisions': [c for c in n.collisions if c[0] >= t_inj],
            'min_pair_centre_m': round(n.min_pair, 3)}


def count_topic(n, topic, msgtype, dur):
    from rclpy.qos import qos_profile_sensor_data
    c = [0]
    s = n.create_subscription(msgtype, topic, lambda m: c.__setitem__(0, c[0] + 1), qos_profile_sensor_data)
    n.spin(0.5)
    c[0] = 0
    t0 = n.now()
    n.spin(dur)
    n.destroy_subscription(s)
    return round(c[0] / max(n.now() - t0, 1e-3), 2)


def sc_nav_baseline(n, args):
    res = {'driving': start_driving(n, (4.0, 0.0, 0.0), 0.5)}
    t0 = n.now()
    n.wait_for(lambda: n.now() - t0 > 8 and all(n.speed(r) < 0.01 for r in ROBOTS), 240, 'column at rest')
    n.spin(3.0)
    res['duration_s'] = round(n.now() - t0, 1)
    res['final_leader_gt'] = [round(v, 3) for v in n.gt['leader']]
    res['goal_error_m'] = round(math.hypot(n.gt['leader'][0] - 4.0, n.gt['leader'][1]), 3)
    res['spacing_m'] = [round(math.hypot(n.gt[a][0] - n.gt[b][0], n.gt[a][1] - n.gt[b][1]), 3)
                        for a, b in zip(ROBOTS, ROBOTS[1:])]
    res['follower_errors'] = {r: {'along': round(m.along_track_error, 3), 'cross': round(m.cross_track_error, 3),
                                  'status': int(m.status)} for r, (m, _) in sorted(n.fstate.items())}
    res['pass'] = res['goal_error_m'] < 0.35 and not n.collisions and \
        all(v['status'] == 2 for v in res['follower_errors'].values())
    return res


def sc_blocked_follower(n, args):
    """S01: robot 3 (follower_2) blocked by an obstacle that appears after the leader passed."""
    res = {'driving': start_driving(n, (7.0, 0.0, 0.0), 5.0)}
    r = 'follower_2'
    x, y, yaw = n.ahead(r, 0.22)
    n.spawn_box('blk', x, y, 0.1, 0.2, yaw=yaw)
    t = n.now()
    res['injected'] = '0.1 x 0.2 m box 0.22 m ahead of robot 3'
    res.update(observe(n, t, 20.0))
    res['estop_after_s'] = None if n.first_status(r, t, (3,)) is None else round(n.first_status(r, t, (3,)) - t, 2)
    res['obstacle_contact'] = any(c[2] == 'blk' for c in n.contacts)
    res['min_clearance_m'] = round(n.min_clear.get((r, 'blk'), math.inf), 3)
    n.remove('blk')
    t2 = n.now()
    res['after_removal'] = observe(n, t2, 20.0)
    return res


def sc_motor_failure(n, args):
    """S02: robot 4 (follower_3) drive failure: its Ackermann controller is deactivated."""
    res = {'driving': start_driving(n, (7.0, 0.0, 0.0), 5.0)}
    p = subprocess.Popen(['ros2', 'control', 'switch_controllers', '--deactivate', 'ackermann_controller',
                          '-c', '/follower_3/controller_manager'], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    t = n.now()
    while p.poll() is None:
        n.spin(0.05)
    res['injected'] = 'ackermann_controller deactivated: ' + p.stdout.read().strip()
    res.update(observe(n, t, 25.0))
    return res


def _freeze_robot(n, ns):
    """Robot computer lost: every process of that namespace plus its follower controller stops."""
    k = n.kill(signal.SIGSTOP, f'__ns:=/{ns}', 'ultrasonic_safety')
    k += n.kill(signal.SIGSTOP, f'__node:={ns}_controller')
    return k


def sc_follower_silent(n, args):
    """Robot 3 (follower_2) computer/communication lost while the column drives."""
    res = {'driving': start_driving(n, (7.0, 0.0, 0.0), 5.0)}
    from sensor_msgs.msg import LaserScan
    res['scan_filtered_hz_before'] = count_topic(n, '/leader/scan_filtered', LaserScan, 3.0)
    t = n.now()
    _freeze_robot(n, 'follower_2')
    res.update(observe(n, t, 18.0))
    res['scan_filtered_hz_after'] = count_topic(n, '/leader/scan_filtered', LaserScan, 3.0)
    return res


def sc_two_followers_fail(n, args):
    """S07: followers 2 and 5 lost simultaneously."""
    res = {'driving': start_driving(n, (7.0, 0.0, 0.0), 5.0)}
    t = n.now()
    _freeze_robot(n, 'follower_2')
    _freeze_robot(n, 'follower_5')
    res.update(observe(n, t, 18.0))
    return res


def sc_leader_failure(n, args):
    """S03/S15: the leader computer stops (all /leader processes and leader-side nodes)."""
    res = {'driving': start_driving(n, (7.0, 0.0, 0.0), 5.0)}
    t = n.now()
    k = 0
    for needle in ('__ns:=/leader', 'leader_state_publisher', 'teammate_scan_filter', 'slam_toolbox'):
        k += n.kill(signal.SIGSTOP, needle)
    res['processes_stopped'] = k
    res.update(observe(n, t, 15.0))
    lost = [tt for tt, _ in []]
    res['follower_comm_lost_expected'] = lost
    return res


def sc_comm_mute(n, args):
    """Leader state stream muted 8 s (leader link lost), then restored."""
    res = {'driving': start_driving(n, (7.0, 0.0, 0.0), 5.0)}

    def mute(v):
        n.set_param('/leader_state_publisher', 'publish_enabled', v == 'true')
    t_req = n.now()
    first = {}

    def last_rx():
        return n.leader_rx
    mute('false')
    t = n.now()
    n.wait_for(lambda: n.now() - last_rx() > 0.3, 20, 'mute effective')
    t_mute = last_rx()
    end = n.now() + 8.0
    while n.now() < end:
        n.spin(0.05)
        for r, (m, _) in n.fstate.items():
            if m.status == 3 and r not in first:
                first[r] = round(n.now() - t_mute, 2)
    res['comm_lost_detected_after_last_leader_msg_s'] = first
    res.update(observe(n, t, 0.1))
    mute('true')
    t2 = n.now()
    res['after_restore'] = observe(n, t2, 20.0, every=4.0)
    return res


def sc_lidar_failure(n, args):
    """S04: the leader LiDAR stream stops (bridge restarted without /leader/scan)."""
    res = {'driving': start_driving(n, (7.0, 0.0, 0.0), 4.0)}
    log = open(os.path.join(OUT, 'launch.log')).read()
    d = re.search(r'generated params in (\S+)', log).group(1)
    cfg = [e for e in yaml.safe_load(open(os.path.join(d, 'bridge.yaml'))) if e['ros_topic_name'] != '/leader/scan']
    path = os.path.join(OUT, 'bridge_no_scan.yaml')
    yaml.safe_dump(cfg, open(path, 'w'))
    n.kill(signal.SIGKILL, 'parameter_bridge', 'langrobot_bridge')
    t = n.now()
    p = subprocess.Popen(['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge', '--ros-args', '-r', '__node:=langrobot_bridge2',
                          '-p', f'config_file:={path}', '-p', 'use_sim_time:=true'],
                         stdout=open(os.path.join(OUT, 'bridge2.log'), 'w'), stderr=subprocess.STDOUT)
    n.spin(1.0)
    obstacle = n.ahead('leader', 1.2)
    n.spawn_box('wallbox', obstacle[0], obstacle[1], 0.2, 0.8, h=0.6, yaw=obstacle[2])
    res['injected'] = 'LiDAR stream removed, then a 0.2 x 0.8 m box 1.2 m ahead of the leader'
    res.update(observe(n, t, 15.0))
    res['leader_box_contact'] = any(c[1] == 'leader' for c in n.contacts)
    res['leader_min_clearance_to_box_m'] = round(n.min_clear.get(('leader', 'wallbox'), math.inf), 3)
    p.terminate()
    return res


def start_positioning(n, robots, log):
    """A replacement sim_positioning serving only ``robots``."""
    form = yaml.safe_load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'config',
                                            'formation.yaml'))).get('sim_positioning', {})
    a = ['ros2', 'run', 'langrobot_formation', 'sim_positioning', '--ros-args', '-p', 'use_sim_time:=true',
         '-p', 'robots:=[' + ','.join(robots) + ']', '-p', 'leader_spawn:=[0.0,0.0,0.0]']
    for k, v in form.items():
        a += ['-p', f'{k}:={v}']
    return subprocess.Popen(a, stdout=open(os.path.join(OUT, log), 'w'), stderr=subprocess.STDOUT)


def sc_localization_loss(n, args):
    """S05: robot 4 (follower_3) loses its positioning source."""
    res = {'driving': start_driving(n, (7.0, 0.0, 0.0), 4.0)}
    others = [f for f in FOLLOWERS if f != 'follower_3']
    form = yaml.safe_load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'config',
                                            'formation.yaml'))).get('sim_positioning', {})
    args_ = ['ros2', 'run', 'langrobot_formation', 'sim_positioning', '--ros-args', '-p', 'use_sim_time:=true',
             '-p', 'robots:=[' + ','.join(others) + ']', '-p', 'leader_spawn:=[0.0,0.0,0.0]']
    for k, v in form.items():
        args_ += ['-p', f'{k}:={v}']
    n.kill(signal.SIGKILL, 'sim_positioning', '--ros-args')
    t = n.now()
    p = subprocess.Popen(args_, stdout=open(os.path.join(OUT, 'sim_positioning2.log'), 'w'), stderr=subprocess.STDOUT)
    res.update(observe(n, t, 18.0))
    p.terminate()
    return res


def sc_localization_jump(n, args):
    """Corrupted localization: only robot 4 (follower_3) receives a 0.6 m position jump."""
    res = {'driving': start_driving(n, (7.0, 0.0, 0.0), 4.0)}
    last = {}
    pub = n.create_publisher(TransformStamped, '/langrobot/follower_3/map_to_odom', 10)
    sub = n.create_subscription(TransformStamped, '/langrobot/follower_3/map_to_odom',
                                lambda m: last.__setitem__('m', m), 10)
    n.wait_for(lambda: 'm' in last, 20, 'map_to_odom')
    n.destroy_subscription(sub)
    # the other five followers keep their positioning
    n.kill(signal.SIGKILL, 'sim_positioning', '--ros-args')
    p = start_positioning(n, [f for f in FOLLOWERS if f != 'follower_3'], 'positioning_others.log')
    m = last['m']
    m.transform.translation.y += 0.6
    y0 = n.gt['follower_3'][1]
    t = n.now()
    end = n.now() + 8.0
    while n.now() < end:
        pub.publish(m)
        n.spin(0.05)
    res['injected'] = 'map->odom of follower_3 shifted 0.6 m sideways'
    res.update(observe(n, t, 6.0))
    res['follower_3_lateral_motion_m'] = round(n.gt['follower_3'][1] - y0, 3)
    p.kill()
    return res


def sc_follower_restart(n, args):
    """S14: follower_3 controller crashes and restarts during motion; then a duplicate is started."""
    res = {'driving': start_driving(n, (7.0, 0.0, 0.0), 4.0)}
    pid = n.pids('__node:=follower_3_controller')[0]
    argv = open(f'/proc/{pid}/cmdline', 'rb').read().split(b'\0')[:-1]
    argv = [a.decode() for a in argv]
    os.kill(pid, signal.SIGKILL)
    t = n.now()
    res['crashed'] = observe(n, t, 5.0)
    p = subprocess.Popen(argv, stdout=open(os.path.join(OUT, 'restarted.log'), 'w'), stderr=subprocess.STDOUT)
    t2 = n.now()
    res['restarted'] = observe(n, t2, 8.0)
    res['moved_without_verification'] = res['restarted']['distance_after_injection_m']['follower_3'] > 0.1
    dup = subprocess.Popen(argv, stdout=open(os.path.join(OUT, 'duplicate.log'), 'w'), stderr=subprocess.STDOUT)
    t3 = n.now()
    res['duplicate_identity'] = observe(n, t3, 8.0)
    res['follower_3_nominal_publishers'] = len(n.get_publishers_info_by_topic('/follower_3/cmd_vel_nominal'))
    p.kill()
    dup.kill()
    return res


SCENARIOS = {'nav_baseline': sc_nav_baseline, 'blocked_follower': sc_blocked_follower,
             'motor_failure': sc_motor_failure, 'follower_silent': sc_follower_silent,
             'two_followers_fail': sc_two_followers_fail, 'leader_failure': sc_leader_failure,
             'comm_mute': sc_comm_mute, 'lidar_failure': sc_lidar_failure,
             'localization_loss': sc_localization_loss, 'localization_jump': sc_localization_jump,
             'follower_restart': sc_follower_restart}
