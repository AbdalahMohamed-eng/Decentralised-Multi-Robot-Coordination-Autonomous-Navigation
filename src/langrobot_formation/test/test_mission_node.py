"""Node-level tests of the swarm_mission state machine (rclpy, no Gazebo, no Nav2).

A synthetic SLAM map and robot poses are injected directly; Nav2 is not running, so only the
decision paths that do not need it are exercised: completion vs. blocked, and map/status saving.
"""
import json
import os
import threading
import time

import numpy as np
import pytest
import yaml

rclpy = pytest.importorskip('rclpy')

from nav_msgs.msg import OccupancyGrid  # noqa: E402

HERE = os.path.dirname(__file__)
BRINGUP = os.path.join(HERE, '..', '..', 'langrobot_bringup')


@pytest.fixture
def node(tmp_path):
    from rclpy.parameter import Parameter
    from langrobot_formation.swarm_mission import SwarmMission
    cfg = yaml.safe_load(open(os.path.join(BRINGUP, 'config', 'swarm.yaml')))
    cfg['exploration']['map_save_path'] = str(tmp_path / 'maps' / 'explored')
    cfg_file = tmp_path / 'swarm.yaml'
    cfg_file.write_text(yaml.safe_dump(cfg))
    rclpy.init()
    n = SwarmMission(parameter_overrides=[
        Parameter('config_file', value=str(cfg_file)),
        Parameter('world_file', value=os.path.join(BRINGUP, 'worlds', 'langrobot_rooms.sdf')),
        Parameter('report_dir', value=str(tmp_path / 'reports')),
        Parameter('registry_file', value=os.path.join(BRINGUP, 'config', 'robots.yaml'))])
    yield n
    n.destroy_node()
    rclpy.shutdown()


def _map(n, open_east=True):
    """10 m x 6 m room around the map origin, open to the east (a frontier) or closed."""
    w, h, res = 220, 140, 0.05
    a = np.full((h, w), -1, dtype=np.int8)
    a[10:130, 10:210] = 100
    a[12:128, 12:208] = 0
    if open_east:
        a[40:100, 208:212] = 0                    # 3 m wide opening into unknown space
    m = OccupancyGrid()
    m.info.width, m.info.height, m.info.resolution = w, h, res
    m.info.origin.position.x, m.info.origin.position.y = -1.0, -3.5
    m.data = a.ravel().tolist()
    n.map_msg = m


def _poses(n):
    now = n.get_clock().now()
    n.est['leader'] = (5.0, 0.0, 0.0, now)
    for k, f in enumerate(n.followers, start=1):
        n.est[f] = (5.0 - 0.8 * k, 0.0, 0.0, now)
    n.slot_of = {r: i for i, r in enumerate(n.robots)}


def test_A_node_blocked_planning_goes_to_recovering_not_completed(node):
    _map(node, open_east=True)
    _poses(node)
    node._set_phase('EXPLORING', 'test')
    node._set_sub('select')
    for _ in range(node.sup.max_consecutive_failures):
        node.sup.on_plan_rejected((7.0, 0.0, 0.0), 'no Nav2 path')     # Nav2 keeps failing
    node._exploring()
    assert node.phase == 'RECOVERING'
    assert not os.path.exists(os.path.join(node.out_dir, 'mission.json'))   # not a terminal state


def test_B_node_genuine_exhaustion_completes_and_C_saves(node, tmp_path):
    _map(node, open_east=False)                    # closed room: no frontier at all
    _poses(node)
    node._set_phase('EXPLORING', 'test')
    for _ in range(int(node.e['completion_checks'])):
        node._set_sub('select')
        node._exploring()
    assert node.phase == 'COMPLETED'
    rep = json.load(open(os.path.join(node.out_dir, 'mission.json')))
    assert rep['status'] == 'COMPLETED' and os.path.exists(rep['map_yaml'])


def test_C_partial_map_and_status_saved_when_stuck(node):
    _map(node, open_east=True)
    _poses(node)
    node.sup.recovery_enabled = False
    node._set_phase('EXPLORING', 'test')
    node._set_sub('select')
    for _ in range(node.sup.max_consecutive_failures):
        node.sup.on_plan_rejected((7.0, 0.0, 0.0), 'no Nav2 path')
    node._exploring()
    assert node.phase == 'STUCK'
    rep = json.load(open(os.path.join(node.out_dir, 'mission.json')))
    assert rep['status'] == 'STUCK' and 'recovery disabled' in rep['reason']
    assert os.path.exists(rep['map_yaml']) and os.path.exists(rep['map_yaml'][:-5] + '.pgm')
    side = json.load(open(rep['map_yaml'][:-5] + '_mission.json'))   # status next to the map
    assert side['status'] == 'STUCK'
    assert len(side['failed_goals']) == node.sup.max_consecutive_failures
    assert 'coverage_of_reachable_free_space' in side and 'recovery_attempts' in side
    assert any(f['reason'] for f in side['remaining_frontiers'])


def test_goal_during_a_stop_is_cancelled_and_blocks_resume():
    """Gazebo G1_estop_fault regression: a goal sent during the E-stop drove the swarm at resume."""
    from action_msgs.msg import GoalStatus, GoalStatusArray
    from langrobot_formation.fleet_monitor import FleetMonitor
    rclpy.init(args=['--ros-args', '-p', 'registry_file:=' + os.path.join(BRINGUP, 'config', 'robots.yaml')])
    n = FleetMonitor()
    cancels = []
    n._cancel_leader_goals = lambda: cancels.append(1)
    try:
        m = GoalStatusArray()
        m.status_list = [GoalStatus(status=GoalStatus.STATUS_EXECUTING)]
        n._on_goal_status(m)
        assert not cancels                                  # running swarm: goals are normal
        n.auth.estop()
        n._on_goal_status(m)
        assert cancels and any('active navigation goal' in b for b in n._blockers())
        m.status_list = [GoalStatus(status=GoalStatus.STATUS_CANCELED)]
        n._on_goal_status(m)
        assert not any('active navigation goal' in b for b in n._blockers())
    finally:
        n.destroy_node()
        rclpy.shutdown()


def test_scan_filter_startup_with_missing_followers():
    """Gazebo G2 regression: the first scan arriving before all followers reported crashed the filter
    (NameError). It must hold scans, then release them after startup_timeout."""
    from sensor_msgs.msg import LaserScan
    from langrobot_formation.teammate_scan_filter import TeammateScanFilter
    rclpy.init(args=['--ros-args', '-p', 'startup_timeout:=0.2'])
    n = TeammateScanFilter()
    out = []
    n.pub.publish = out.append
    try:
        scan = LaserScan(range_max=8.0)
        n._on_scan(scan)
        assert not out and not n.complete
        time.sleep(0.3)
        n._on_scan(scan)
        assert out and n.complete
    finally:
        n.destroy_node()
        rclpy.shutdown()


@pytest.fixture
def flow(tmp_path, request):
    """SwarmMission in operator flow, robots at a real seeded deployment of the rooms world."""
    from rclpy.parameter import Parameter
    from langrobot_formation.prior_map import deployment
    from langrobot_formation.swarm_mission import SwarmMission
    env = getattr(request, 'param', 'warehouse')
    cfg_name, world = {'rooms': ('swarm.yaml', os.path.join(BRINGUP, 'worlds', 'langrobot_rooms.sdf')),
                       'warehouse': ('swarm_warehouse.yaml', os.path.join(
                           HERE, '..', '..', 'ackermann_simulation', 'worlds', 'warehouse.sdf'))}[env]
    cfg = yaml.safe_load(open(os.path.join(BRINGUP, 'config', cfg_name)))
    cfg['exploration']['map_save_path'] = str(tmp_path / 'maps' / 'explored')
    cfg_file = tmp_path / 'swarm.yaml'
    cfg_file.write_text(yaml.safe_dump(cfg))
    poses, _, _ = deployment(cfg, world, 1)
    rclpy.init()
    n = SwarmMission(parameter_overrides=[
        Parameter('config_file', value=str(cfg_file)), Parameter('world_file', value=world),
        Parameter('report_dir', value=str(tmp_path / 'reports')), Parameter('operator_flow', value=True),
        Parameter('leader_spawn', value=list(poses[0])),
        Parameter('registry_file', value=os.path.join(BRINGUP, 'config', 'robots.yaml'))])
    before = set(threading.enumerate())
    sent = []
    n._cmd = lambda r, v, w: sent.append((r, v))
    replies = []
    n.explore_pub.publish = lambda m: replies.append(json.loads(m.data))

    def refresh():
        now = n.get_clock().now()
        for r, p in zip(n.robots, poses, strict=False):
            x, y, yaw = n.to_map(*p)
            n.est[r] = (x, y, yaw, now)
    n.refresh = refresh
    refresh()
    n._set_phase('AWAITING_FORMATION', 'test')
    yield n, sent, replies
    # an assembly that nobody waits for is still being planned: ROS must not be shut down under it (2026-12-26: this file crashed once, with a planner running)
    for t in set(threading.enumerate()) - before:
        t.join(120)
        assert not t.is_alive(), 'the planner does not come to an end'
    n.destroy_node()
    rclpy.shutdown()


def _command(n, text):
    from std_msgs.msg import String
    n._on_command(String(data=text))


def _plan(n, timeout=120):
    import time as _t
    end = _t.time() + timeout
    while n.phase == 'GLOBAL_ASSEMBLY_PLANNING' and _t.time() < end:
        n.refresh()
        n._tick()
        _t.sleep(0.05)


def test_operator_flow_rejects_unsupported_and_invalid_formations(flow):
    n, sent, replies = flow
    for text, why in (('assemble 4', 'only formations 0'), ('assemble 9', 'unknown formation'),
                      ('assemble 0 spacing=0.3', 'spacing'), ('assemble', 'list index'),
                      ('confirm', 'confirm refused'), ('explore start', 'explore start refused')):
        _command(n, text)
        assert not replies[-1]['accepted'] and why in replies[-1]['reply'], (text, replies[-1])
    assert n.phase == 'AWAITING_FORMATION' and not any(v for _, v in sent)


def test_operator_flow_preview_moves_nothing_until_confirm(flow):
    n, sent, replies = flow
    _command(n, 'assemble 3')
    assert replies[-1]['accepted'] and n.previewing
    _plan(n)
    assert n.phase == 'AWAITING_CONFIRMATION', n.detail
    assert n.offsets[3] - n.offsets[2] == pytest.approx(1.6)            # team gap
    assert not any(v for _, v in sent)                                    # nothing moved
    _command(n, 'cancel')
    assert n.phase == 'AWAITING_FORMATION' and n.preview is None
    _command(n, 'assemble 0')
    _plan(n)
    assert n.phase == 'AWAITING_CONFIRMATION'
    n.swarm_stop = 'ESTOP|x|0|'
    _command(n, 'confirm')
    assert not replies[-1]['accepted'] and n.phase == 'AWAITING_CONFIRMATION'
    n.swarm_stop = ''
    _command(n, 'confirm')
    assert replies[-1]['accepted'] and n.phase == 'ASSEMBLY_EXECUTION'


def test_operator_flow_stop_during_assembly_needs_a_new_confirmation(flow):
    n, sent, replies = flow
    _command(n, 'assemble 0')
    _plan(n)
    _command(n, 'confirm')
    assert n.phase == 'ASSEMBLY_EXECUTION'
    n.swarm_stop = 'ESTOP|x|0|'
    n._tick()
    assert n._paused() and all(v == 0.0 for _, v in sent[-7:])
    n.swarm_stop = ''
    n._tick()                                                             # operator resumed the swarm
    _plan(n)
    assert n.phase == 'AWAITING_CONFIRMATION'                             # not executing by itself


@pytest.mark.parametrize('flow', ['rooms'], indirect=True)
def test_two_teams_is_rejected_where_it_does_not_fit(flow):
    n, sent, replies = flow
    _command(n, 'assemble 3')
    assert not replies[-1]['accepted'] and 'does not fit at the rendezvous' in replies[-1]['reply']
    _command(n, 'assemble 0')
    assert replies[-1]['accepted']


def test_exploration_status_uses_the_slam_map_only(flow):
    n, sent, replies = flow
    _map(n)
    n.explore_bounds = [-1.0, -3.5, 3.0, 3.5]
    n._publish_exploration_status()
    s = replies[-1]
    assert s['mapped_area_m2'] > 0 and s['free_area_m2'] > 0 and 'unknown_inside_boundary_m2' in s
    assert s['goals_sent'] == 0 and s['phase'] == 'AWAITING_FORMATION'


def _at_slots(n, offset_robot=None, dy=0.2, dyaw=0.57):
    now = n.get_clock().now()
    n.slot_of = {r: k for k, r in enumerate(n.robots)}
    for r, k in n.slot_of.items():
        x, y, yaw = n.slots_world[k]
        if r == offset_robot:
            y, yaw = y + dy, yaw + dyaw
        mx, my, myaw = n.to_map(x, y, yaw)
        n.est[r] = (mx, my, myaw, now)


def test_off_slot_robot_between_neighbours_gets_creep_correction_not_failure(flow):
    """Gazebo 2026-12-03 warehouse two-team run: ID 2 ended 0.23 m / 0.57 rad off its slot, no
    correction path between its neighbours -> FAILED. Now: the formation creeps forward instead."""
    import time as _t
    n, sent, replies = flow
    n._select_formation(3, {})
    _at_slots(n, 'follower_2')
    n._set_phase('FORMATION_VERIFICATION', 'test')
    n.fv_queue, n.fv_attempts = ['follower_2'], {}
    n._set_sub('fv_corr_plan')
    n._formation_verification()
    assert n.phase == 'FORMATION_VERIFICATION' and n.sub == 'fv_creep_start', (n.phase, n.detail)
    n._formation_verification()                         # -> reseed
    assert n.sub == 'reseed_fv' and n.fv_creep
    n._formation_verification()                         # reseed published -> activate
    _t.sleep(1.6)
    n._formation_verification()                         # activation -> creep drive
    assert n.sub == 'fv_creep_drive'
    sent.clear()
    for _ in range(5):
        _at_slots(n, 'follower_2')
        n._formation_verification()
    lead = [v for r, v in sent if r == 'leader']
    assert lead and max(lead) > 0.0 and max(lead) <= 0.15 + 1e-9 and min(lead) >= 0.0   # slow, forward only
    assert not [r for r, v in sent if r != 'leader']    # the mission commands only the leader


def test_creep_is_refused_when_errors_are_too_large_or_already_tried(flow):
    n, sent, replies = flow
    n._select_formation(3, {})
    _at_slots(n, 'follower_2', dy=0.6, dyaw=0.2)
    assert 'too far off' in n._creep_check(['follower_2'])
    _at_slots(n, 'follower_2')
    assert n._creep_check(['follower_2']) == ''
    n.fv_creep_tried = True
    assert 'already tried' in n._creep_check(['follower_2'])


def test_goal_interrupted_by_a_stop_is_not_restored_automatically():
    """B-23 (Gazebo G9_leader_crash): after a stop + resume the monitor re-sent the old goal by itself
    when the formation became INTACT again; the swarm drove 0.79 m without a new command."""
    from geometry_msgs.msg import PoseStamped
    from langrobot_formation.fleet_logic import Assessment
    from langrobot_formation.fleet_monitor import FleetMonitor
    rclpy.init(args=['--ros-args', '-p', 'registry_file:=' + os.path.join(BRINGUP, 'config', 'robots.yaml')])
    n = FleetMonitor()
    sent = []
    n.goal_pub.publish = sent.append
    n._cancel_leader_goals = lambda: None
    state = {'formation': 'INTACT'}
    n.health.assess = lambda now, running: Assessment(formation=state['formation'])
    try:
        n._on_goal(PoseStamped())
        n.auth.estop()
        n._tick()                                            # stopped: the goal is held
        n.auth.reset('op')
        n.auth.resume('op', n.auth.code)
        state['formation'] = 'WAITING'
        n._tick()
        state['formation'] = 'INTACT'
        n._tick()                                            # column whole again after the resume
        assert not sent and n.goal_held
        n._regoal('operator')                                # explicit operator command
        assert len(sent) == 1 and not n.goal_held
        # a temporary blockage WITHOUT a stop still restores the goal automatically
        n.goal_lost, state['formation'] = True, 'WAITING'
        n._tick()
        state['formation'] = 'INTACT'
        n._tick()
        assert len(sent) == 2
    finally:
        n.destroy_node()
        rclpy.shutdown()


def test_leader_state_from_another_identity_is_ignored():
    """B-25 (Gazebo G10_leader_crash/lidar/motor): a leader state with a foreign robot id refreshed the
    leader's heartbeat and pose in the fleet monitor; the false pose made the formation WAITING."""
    from langrobot_msgs.msg import LeaderState
    from langrobot_formation.fleet_monitor import FleetMonitor
    rclpy.init(args=['--ros-args', '-p', 'registry_file:=' + os.path.join(BRINGUP, 'config', 'robots.yaml')])
    n = FleetMonitor()
    try:
        v = n.health.robots[n.leader]
        m = LeaderState()
        m.robot_id, m.distance_travelled = 3, 100.0
        m.pose.position.x = 9.0
        n._on_leader(m)
        assert v.pose is None or v.pose[0] != 9.0
        assert n.health.leader_travel != 100.0
        m.robot_id = n.ids[n.leader]
        n._on_leader(m)
        assert v.pose[0] == 9.0 and n.health.leader_travel == 100.0
    finally:
        n.destroy_node()
        rclpy.shutdown()


def test_leader_state_reports_not_localized_when_the_pose_lookup_fails():
    """B-26 (Gazebo G10_leader_localisation): with the map transform unavailable the publisher sent
    nothing, so the monitor reported COMMUNICATION_LOST for a leader that was only unlocalised."""
    from geometry_msgs.msg import TransformStamped
    from langrobot_msgs.msg import LeaderState
    from tf2_ros import TransformException
    from langrobot_formation.leader_state_publisher import LeaderStatePublisher
    rclpy.init(args=['--ros-args', '-p', 'robot_id:=1'])
    n = LeaderStatePublisher()
    out = []
    n.state_pub.publish = out.append
    n.traj_pub.publish = lambda m: None
    n.path_pub.publish = lambda m: None
    ok = {'v': False}

    def lookup(*a):
        if not ok['v']:
            raise TransformException('no transform')
        tf = TransformStamped()
        tf.header.stamp = n.get_clock().now().to_msg()
        tf.transform.translation.x, tf.transform.rotation.w = 2.0, 1.0
        return tf
    n.tf_buffer.lookup_transform = lookup
    try:
        n._on_timer()
        assert out == []                                     # never localised yet: stay silent
        ok['v'] = True
        n._on_timer()
        assert out[-1].status != LeaderState.STATUS_NOT_LOCALIZED
        ok['v'] = False
        n._on_timer()
        assert out[-1].status == LeaderState.STATUS_NOT_LOCALIZED and out[-1].robot_id == 1
        assert out[-1].pose.position.x == 2.0
    finally:
        n.destroy_node()
        rclpy.shutdown()


def _verify(n, seconds, speed=0.0, mover='follower_3', seed=0, silent=()):
    """Run the stand-still step of FORMATION_VERIFICATION on a simulated clock. Followers get sim_positioning's
    noise (sigma 2 cm per fix at 10 Hz, low-pass 0.2), the leader none; `mover` creeps at `speed`.
    Returns the seconds until the step was left, or None."""
    rng = np.random.default_rng(seed)
    _poses(n)
    n.slots_world = [(5.0 - 0.8 * i, 0.0, 0.0) for i in range(len(n.robots))]
    truth = {r: n.est[r][:2] for r in n.robots}
    noise = {f: rng.normal(0.0, 0.02 * (0.2 / 1.8) ** 0.5, 2) for f in n.followers}     # stationary value
    clock = [100.0]
    n.now = lambda: clock[0]
    n.leader_v = speed if mover == n.leader_ns else 0.0
    n._enter_verification()
    for k in range(int(seconds * 10)):
        clock[0] = 100.0 + 0.1 * k
        for r in n.robots:
            if r in silent and k:
                continue                                      # no new estimate: the pose goes stale
            x, y = truth[r]
            x += speed * 0.1 * k if r == mover else 0.0
            if r in noise:
                noise[r] = 0.8 * noise[r] + 0.2 * rng.normal(0.0, 0.02, 2)
                x, y = x + noise[r][0], y + noise[r][1]
            stamp = n.get_clock().now()
            if r in silent:
                stamp = rclpy.time.Time(clock_type=stamp.clock_type)     # old stamp: not fresh
            n.est[r] = (x, y, 0.0, stamp)
        n._update_speeds()
        n._formation_verification()
        if n.sub != 'fv_settle':
            return clock[0] - 100.0
    return None


@pytest.mark.parametrize('seed', range(5))
def test_stand_still_noisy_motionless_column_settles_promptly(node, seed):
    t = _verify(node, 30.0, seed=seed)
    assert t is not None and t < 8.0 and node.sub == 'fv_check'


@pytest.mark.parametrize('mover,speed', [('follower_3', 0.02), ('follower_6', -0.015), ('leader', 0.03)])
def test_stand_still_refuses_a_moving_column(node, mover, speed):
    assert _verify(node, 40.0, speed=speed, mover=mover) is None


def test_stand_still_refuses_a_stale_pose_and_a_commanded_robot(node):
    assert _verify(node, 20.0, silent=('follower_2',)) is None
    node.last_cmd_t = {'follower_1': 1e9}                     # a non-zero final command just now
    assert _verify(node, 20.0) is None
