"""launch/mapscale.launch.py builds what each mode, sensor and start formation needs. Nothing is started. Needs a sourced
ROS 2 workspace with this package built (eval/test_fast.sh); skipped otherwise."""
import importlib.util
import os
import re
import sys
from types import SimpleNamespace

import pytest

pytest.importorskip('launch_ros')
from launch import LaunchContext  # noqa: E402
from launch.actions import DeclareLaunchArgument, RegisterEventHandler, TimerAction  # noqa: E402
from launch_ros.actions import Node  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
SPEC = importlib.util.spec_from_file_location('mapscale_launch', os.path.join(HERE, '..', 'launch', 'mapscale.launch.py'))
sys.path.insert(0, os.path.join(HERE, '..', 'langrobot_mapscale'))
for name in ('dds_numbers', 'interrobot', 'layouts', 'logic', 'usonic'):      # setup() imports them from the installed package, which can be another version
    importlib.import_module(name)


@pytest.fixture(autouse=True)
def same_search_path(monkeypatch):
    """setup() puts the installed package first; left there, test_picture_round.py after this file failed with modules of another folder (2026-12-26)."""
    monkeypatch.setattr(sys, 'path', sys.path[:])


def build(**args):
    m = importlib.util.module_from_spec(SPEC)
    SPEC.loader.exec_module(m)
    ctx = LaunchContext()
    for a in m.generate_launch_description().entities:
        if isinstance(a, DeclareLaunchArgument):
            ctx.launch_configurations[a.name] = ''.join(s.perform(ctx) for s in a.default_value or [])
    unknown = set(args) - set(ctx.launch_configurations)
    assert not unknown, unknown
    ctx.launch_configurations.update({k: str(v) for k, v in args.items()})
    return nodes(m.setup(ctx))


def nodes(actions):
    """Executables of all Node actions, also those behind timers and event handlers."""
    out = []
    for a in actions:
        if isinstance(a, Node):
            ns = a._Node__node_namespace
            name = a._Node__node_executable
            out.append((ns if isinstance(ns, str) else None, name if isinstance(name, str) else str(name)))
        elif isinstance(a, TimerAction):
            out += nodes(a.actions)
        elif isinstance(a, RegisterEventHandler):
            h = a.event_handler
            follow = getattr(h, '_OnActionEventBase__actions_on_event', None) or \
                getattr(h, '_BaseEventHandler__actions_on_event', None) or []
            if not follow and callable(getattr(h, '_OnActionEventBase__on_event', None)):
                follow = h._OnActionEventBase__on_event(SimpleNamespace(returncode=0), None)      # what follows when it went well
            out += nodes(follow)
    return out


TEAM = {'world': 'depot', 'layout': 'assembled_column_08', 'n': 3, 'strategy': 'sector_division', 'planning_map': 'true'}
STATION = {'allocator.py', 'merger.py', 'coordinator.py', 'division_leader.py', 'reservation.py'}
ROBOT = {'twist_stamper.py', 'ultrasonic_safety', 'separation_guard.py', 'team_awareness.py', 'async_slam_toolbox_node',
         'nav_stack', 'explorer.py'}


def names(found):
    return {n for _, n in found}


def test_station_runs_the_team_nodes_and_no_robot():
    got = names(build(mode='station', **TEAM))
    assert STATION <= got and not got & (ROBOT | {'create', 'spawner'})


@pytest.mark.parametrize('robot', ['robot1', 'robot3'])
def test_robot_runs_its_own_stack_with_the_whole_safety_chain(robot):
    got = build(mode='robot', robot=robot, **TEAM)
    assert ROBOT <= names(got) and not names(got) & (STATION | {'create'})
    assert {'ros2_control_node', 'wheel_gyro_odometry.py', 'sllidar_node', 'robot_state_publisher'} <= names(got)
    assert {ns for ns, _ in got if ns} == {robot}


def test_ultrasonic_board_is_started_only_on_a_physical_robot_with_a_port():
    assert 'ultrasonic_serial.py' in names(build(mode='robot', robot='robot1', ultrasonic_port='/dev/ttyUSB1', **TEAM))
    assert 'ultrasonic_serial.py' not in names(build(mode='robot', robot='robot1', **TEAM))
    assert 'ultrasonic_serial.py' not in names(build(mode='sim', ultrasonic_port='/dev/ttyUSB1', **TEAM))


def test_robot_against_a_simulator_starts_no_hardware():
    got = names(build(mode='robot', robot='robot2', hardware='false', use_sim_time='true', **TEAM))
    assert ROBOT <= got and not got & {'ros2_control_node', 'wheel_gyro_odometry.py', 'sllidar_node', 'robot_state_publisher'}


def test_hardware_with_simulated_time_and_a_robot_without_a_name_are_refused():
    with pytest.raises(RuntimeError, match='use_sim_time'):
        build(mode='robot', robot='robot1', use_sim_time='true', **TEAM)
    with pytest.raises(RuntimeError, match='robot:='):
        build(mode='robot', **TEAM)
    with pytest.raises(RuntimeError, match='mode'):
        build(mode='swarm', **TEAM)


def test_depth_camera_replaces_the_lidar():
    assert 'depth_scan.py' in names(build(mode='robot', robot='robot1', sensor='rgbd', **TEAM))
    assert 'sllidar_node' not in names(build(mode='robot', robot='robot1', sensor='rgbd', **TEAM))
    assert 'depth_scan.py' not in names(build(mode='robot', robot='robot1', **TEAM))
    with pytest.raises(KeyError):
        build(mode='station', sensor='sonar', **TEAM)


@pytest.mark.parametrize('mode', ['sim', 'gazebo'])
def test_depth_camera_in_the_simulator(mode):
    """n2_rgbd_c2 2026-12-22: the launch ended with an empty error; only mode robot was tested with the camera."""
    got = names(build(mode=mode, sensor='rgbd', **TEAM))
    assert ('depth_scan.py' in got) == (mode == 'sim') and 'create' in got
    assert ('wheel_gyro_odometry.py' in got) == (mode == 'sim')            # its map is built on wheels + gyro
    assert 'ekf_node' not in got and 'ekf_node' in names(build(mode='sim', sensor='rgbd', odometry='ekf', **TEAM))
    assert 'wheel_gyro_odometry.py' not in names(build(mode='sim', **TEAM))   # LiDAR: unchanged


def test_the_camera_robot_has_a_depth_sensor_and_no_lidar():
    m = importlib.util.module_from_spec(SPEC)
    SPEC.loader.exec_module(m)
    prof = {'pose_in_base': [0.10, 0.0, 0.0], 'height': 0.1194, 'link': 'camera_link', 'image': [320, 200], 'rate_hz': 5, 'fov': 1.5, 'range': [0.3, 6.0]}
    robot = '<robot><link name="camera_link"></link></robot>'
    out = m.add_depth_camera(robot, 'robot1', prof)
    assert out.count('<sensor name="robot1_imu_sensor" type="imu">') == 1 and '"imu_sensor"' not in out   # one name per robot
    assert out.count('type="depth_camera"') == 1 and '/robot1/depth' in out and out.endswith('</robot>')
    with pytest.raises(RuntimeError, match='LiDAR'):
        m.add_depth_camera(robot.replace('</robot>', '<sensor name="lidar" type="gpu_lidar"/></robot>'), 'robot1', prof)
    with pytest.raises(RuntimeError, match='link'):
        m.add_depth_camera('<robot></robot>', 'robot1', prof)


def test_any_formation_can_be_the_start_layout():
    got = build(mode='sim', **dict(TEAM, layout='formation:wedge:0.9@0,0,0', n=5))
    assert STATION <= names(got)


def test_planner_uses_the_maps_resolution_and_a_radius_the_robot_can_drive():
    """Found 2026-12-22: with the costmap's 0.1 m of leader_nav2_params.yaml and a 0.05 m map that arrives later, the planner used half
    its turning radius: curves of 0.40 m for a robot that turns 0.60 m."""
    import yaml
    spec = importlib.util.spec_from_file_location('source_logic', os.path.join(HERE, '..', 'langrobot_mapscale', 'logic.py'))
    logic = importlib.util.module_from_spec(spec)            # the source, not the installed build
    spec.loader.exec_module(logic)
    mod = importlib.util.module_from_spec(SPEC)
    SPEC.loader.exec_module(mod)
    root = os.path.join(HERE, '..', '..')
    with open(os.path.join(root, 'langrobot_bringup', 'config', 'leader_nav2_params.yaml')) as fh:
        cfg = mod.nav_params(yaml.safe_load(fh), 'robot3', team_map=True)
    with open(os.path.join(root, 'ackermann_bringup', 'config', 'slam.yaml')) as fh:
        slam = next(iter(yaml.safe_load(fh).values()))['ros__parameters']
    assert cfg['global_costmap']['global_costmap']['ros__parameters']['resolution'] == slam['resolution']
    assert 0.601 < cfg['planner_server']['ros__parameters']['GridBased']['minimum_turning_radius'] <= 0.8
    assert logic.MATE_START_GAP >= mod.PLANNER_RADIUS_M + 0.2 - 1e-9


@pytest.mark.parametrize('n', [1, 3])
def test_every_team_size_gets_the_planner_with_the_real_turning_radius(monkeypatch, n):
    """n1_rgbd_w1 2026-12-23: 'auto' switched it on only for more than one robot; the single robot circled around its goals."""
    import yaml
    seen = []
    dump = yaml.safe_dump
    monkeypatch.setattr(yaml, 'safe_dump', lambda d, *a, **k: (seen.append(str(d)), dump(d, *a, **k))[1])
    build(mode='sim', **dict(TEAM, layout='formation:column:0.8@0,0,0', n=n))
    nav = [t for t in seen if 'minimum_turning_radius' in t and 'bt_navigator' not in t]      # the generated files, not their source
    assert nav and all("'minimum_turning_radius': 0.7" in t and "/map_nav" in t for t in nav)


@pytest.mark.parametrize('sensor, layers', [('lidar', ['static_layer', 'obstacle_layer', 'inflation_layer']),
                                            ('rgbd', ['static_layer', 'inflation_layer'])])
def test_a_forward_camera_plans_without_the_obstacle_memory(monkeypatch, sensor, layers):
    """n1_rgbd_w2 2026-12-23: marks that a forward camera can never clear closed the only way out of an aisle."""
    import yaml
    seen = []
    dump = yaml.safe_dump
    monkeypatch.setattr(yaml, 'safe_dump', lambda d, *a, **k: (seen.append(d), dump(d, *a, **k))[1])
    build(mode='sim', **dict(TEAM, sensor=sensor))
    nav = [d for d in seen if isinstance(d, dict) and 'global_costmap' in d and 'bt_navigator' not in d]
    assert nav
    for d in nav:
        assert d['global_costmap']['global_costmap']['ros__parameters']['plugins'] == layers
        assert 'scan' in str(d['local_costmap'])                      # the collision check while driving keeps the sensor
        loc = d['local_costmap']['local_costmap']['ros__parameters']
        # n7_rgbd_wedge_w2: teammates that a camera no longer sees stayed as ghosts; they come from a grid drawn anew
        assert ('team_layer' in loc['plugins']) == (sensor == 'rgbd') and ('teammates' in loc['obstacle_layer']) == (sensor == 'lidar')
        # n1_rgbd_w3: crossing the goal at the start of a loop counted as arriving; the finish line ends a camera robot's goal
        assert d['controller_server']['ros__parameters']['general_goal_checker']['xy_goal_tolerance'] == (0.25 if sensor == 'lidar' else 0.05)


@pytest.mark.parametrize('args, backward', [(dict(sensor='lidar'), False), (dict(sensor='rgbd'), True), (dict(sensor='rgbd_mast'), True),
                                             (dict(sensor='rgbd_mast', nav_reverse='false'), False), (dict(sensor='lidar', nav_reverse='true'), True)])
def test_camera_robots_have_a_reverse_gear(monkeypatch, args, backward):
    """n7_pictures_front3 2026-12-23: 63 of 118 goals refused, robots with the nose at a rack. Planner and path follower must agree, and one planner per
    process: SmacPlannerHybrid shares its motion tables between its instances."""
    import yaml
    seen = []
    dump = yaml.safe_dump
    monkeypatch.setattr(yaml, 'safe_dump', lambda d, *a, **k: (seen.append(d), dump(d, *a, **k))[1])
    build(mode='sim', **dict(TEAM, **args))
    nav = [d for d in seen if isinstance(d, dict) and 'global_costmap' in d and 'bt_navigator' not in d]
    assert nav
    for d in nav:
        planner, follower = d['planner_server']['ros__parameters'], d['controller_server']['ros__parameters']['FollowPath']
        assert planner['planner_plugins'] == ['GridBased']
        assert planner['GridBased']['motion_model_for_search'] == ('REEDS_SHEPP' if backward else 'DUBIN')
        assert follower['allow_reversing'] is backward and follower['use_rotate_to_heading'] is False


def test_loop_closures_with_an_uncertain_place_are_refused(monkeypatch):
    """n7_factory_w3 2026-12-22: false loop closure in a long aisle, robot1 0.76 m wrong. Only the strategy sector_division is changed."""
    import yaml
    seen = []
    dump = yaml.safe_dump
    monkeypatch.setattr(yaml, 'safe_dump', lambda d, *a, **k: (seen.append(d), dump(d, *a, **k))[1])
    for strategy in ('sector_division', 'coop'):
        seen.clear()
        build(mode='sim', **dict(TEAM, strategy=strategy))
        text = [str(d) for d in seen if 'loop_match_maximum_variance_coarse' in str(d)]
        assert text and all(("'loop_match_maximum_variance_coarse': 0.3" in t) == (strategy == 'sector_division') for t in text)


def test_every_module_a_node_imports_is_installed():
    """langrobot_mapscale/direction.py was missing in CMakeLists.txt when it was new: every offline test passed, the leader would not have started."""
    import ast
    with open(os.path.join(HERE, '..', 'CMakeLists.txt')) as fh:
        cmake = fh.read()
    own = {f[:-3] for f in os.listdir(os.path.join(HERE, '..', 'langrobot_mapscale')) if f.endswith('.py')}
    todo = [p for p in re.findall(r'\b((?:scripts|langrobot_mapscale)/\w+\.py)', cmake)]
    missing = set()
    for path in todo:
        with open(os.path.join(HERE, '..', path)) as fh:
            tree = ast.parse(fh.read())
        for node in ast.walk(tree):
            names = [a.name for a in node.names] if isinstance(node, ast.Import) else [node.module or ''] if isinstance(node, ast.ImportFrom) else []
            missing |= {n for n in names if n in own and f'langrobot_mapscale/{n}.py' not in cmake}
    assert not missing


def test_pictures_have_their_own_bridge_and_change_nothing_else(monkeypatch):
    """Colour pictures are large: next to the gyro in one bridge they could stop the robots. Off by default."""
    import yaml
    seen, dump = [], yaml.safe_dump
    monkeypatch.setattr(yaml, 'safe_dump', lambda d, *a, **k: (seen.append(d), dump(d, *a, **k))[1])
    plain = build(mode='sim', **dict(TEAM, sensor='rgbd'))
    bridges = [d for d in seen if isinstance(d, list)]
    assert len(bridges) == 1 and not any('color' in b['ros_topic_name'] for b in bridges[0])
    seen.clear()
    got = build(mode='sim', **dict(TEAM, sensor='rgbd', pictures='true'))
    common, own = [d for d in seen if isinstance(d, list)]
    assert not any('color' in b['ros_topic_name'] for b in common)
    assert sorted(b['ros_topic_name'] for b in own) == sorted(
        f'/robot{i}/color_{c}/{t}' for i in (1, 2, 3) for t in ('image', 'depth_image') for c in ('front',))
    extra = [n for _, n in got]
    for _, n in plain:
        extra.remove(n)
    assert sorted(extra) == ['parameter_bridge', 'picture_recorder.py', 'view_planner.py']
    assert 'view_planner.py' not in names(build(mode='sim', **dict(TEAM, sensor='rgbd', pictures='true', view_round='false')))


def test_pictures_need_a_colour_camera():
    with pytest.raises(RuntimeError, match='colour camera'):
        build(mode='sim', **dict(TEAM, pictures='true'))


def test_a_failed_controller_spawner_is_started_again():
    """n7_pictures_check2_nostart1 2026-12-23: one lost answer, and the whole team waited 400 s for a robot without controllers."""
    m = importlib.util.module_from_spec(SPEC)
    SPEC.loader.exec_module(m)
    made, then = [], ['the next robot']

    def make():
        made.append(Node(package='p', executable='spawner'))
        return made[-1]
    handlers, node = m.start_controllers(make, then, 3)
    for k in (1, 2):
        done = handlers[0].event_handler._OnActionEventBase__on_event
        assert done(SimpleNamespace(returncode=0), None) is then
        out = done(SimpleNamespace(returncode=1), None)
        assert len(made) == k + 1 and nodes(out)[-1] == (None, 'spawner')
        handlers = [a for a in out if isinstance(a, RegisterEventHandler)]
    assert handlers[0].event_handler._OnActionEventBase__on_event(SimpleNamespace(returncode=1), None) is then and len(made) == 3


@pytest.mark.parametrize('name, pose', [('rgbd', (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)), ('rgbd_mast', (0.0, 0.0, 0.2306, 0.0, -0.2618, 0.0))])
def test_the_picture_camera_is_the_camera_that_steers(name, pose):
    m = importlib.util.module_from_spec(SPEC)
    SPEC.loader.exec_module(m)
    import layouts
    prof = layouts.sensor_profile(os.path.join(HERE, '..', 'config', 'sensors.yaml'), name)
    bare = '<robot><link name="camera_link"/></robot>'
    plain, both = m.add_depth_camera(bare, 'robot2', prof), m.add_depth_camera(bare, 'robot2', prof, True)
    assert 'rgbd_camera' not in plain and both.count('type="rgbd_camera"') == 1 and '<topic>/robot2/color_front</topic>' in both
    # in the frame of camera_link, 0.12 m high; a negative pitch looks up
    found = [[float(v) for v in p.split()] for p in re.findall(r'<pose>([^<]*)', both)]
    assert len(found) == 2 and all(p == pytest.approx(pose, abs=1e-4) for p in found)


@pytest.mark.parametrize('name, pitch', [('rgbd', 0.0), ('rgbd_mast', -0.2618)])
def test_depth_scan_knows_how_the_camera_looks(monkeypatch, name, pitch):
    seen = []
    real = Node.__init__
    monkeypatch.setattr(Node, '__init__', lambda self, **kw: (seen.append(kw), real(self, **kw))[1])
    build(mode='sim', **dict(TEAM, sensor=name))
    p = [kw['parameters'][0] for kw in seen if kw.get('executable') == 'depth_scan.py']
    assert len(p) == 3 and all(q['pitch'] == pytest.approx(pitch, abs=1e-4) and q['height'] == (0.1194 if name == 'rgbd' else 0.35) for q in p)


def nodes_of(monkeypatch, executable, **kw):
    seen = []
    real = Node.__init__
    monkeypatch.setattr(Node, '__init__', lambda self, **k: (seen.append(k), real(self, **k))[1])
    build(**dict(TEAM, **kw))
    return [k for k in seen if k.get('executable') == executable]


def params_of(monkeypatch, executable, **kw):
    return [k['parameters'][0] for k in nodes_of(monkeypatch, executable, **kw)]


def test_the_topics_of_a_camera_driver_are_used_without_a_relay(monkeypatch):
    kw = dict(mode='robot', robot='robot1', sensor='rgbd_mast', pictures='true', picture_depth='true')
    cam = '/camera/camera/'
    with monkeypatch.context() as m:
        k, = nodes_of(m, 'depth_scan.py', depth_topic=cam + 'depth/image_rect_raw', **kw)
    assert k['remappings'] == [('depth', cam + 'depth/image_rect_raw'), ('camera_info', cam + 'depth/camera_info')]
    with monkeypatch.context() as m:
        k, = nodes_of(m, 'picture_recorder.py', color_topic=cam + 'color/image_raw', color_depth_topic=cam + 'aligned_depth_to_color/image_raw', **kw)
    assert k['remappings'] == [('/robot1/color_front/image', cam + 'color/image_raw'), ('/robot1/color_front/camera_info', cam + 'color/camera_info'),
                               ('/robot1/color_front/depth_image', cam + 'aligned_depth_to_color/image_raw')]
    with monkeypatch.context() as m:
        k, = nodes_of(m, 'depth_scan.py', **kw)
    assert k['remappings'] == []


@pytest.mark.parametrize('kw', [dict(sensor='rgbd_mast'), dict(mode='robot', robot='robot1', sensor='lidar')])
def test_a_driver_topic_where_there_is_no_driver_is_refused(kw):
    with pytest.raises(RuntimeError, match='depth_topic'):
        build(**dict(TEAM, depth_topic='/camera/depth/image', **kw))


def test_a_physical_camera_brings_its_lens_data_and_makes_no_extra_errors(monkeypatch):
    p, = params_of(monkeypatch, 'depth_scan.py', mode='robot', robot='robot1', sensor='rgbd_mast', pictures='true')
    assert p['camera_info'] is True and p['noise_seed'] == -1 and p['min_pixels'] == 2 and p['floor_slack_deg'] == 1.0


def test_pictures_on_a_physical_robot_with_and_without_depth(monkeypatch):
    kw = dict(mode='robot', robot='robot1', sensor='rgbd_mast', pictures='true')
    p, = params_of(monkeypatch, 'picture_recorder.py', **kw)
    assert p['camera_info'] is True and p['save_depth'] is False and p['image'] == [640, 400]
    assert p['save_rule'] == 'all' and p['map_topic'] == params_of(monkeypatch, 'view_planner.py', mode='station', sensor='rgbd_mast',
                                                                      pictures='true')[0]['map_topic']
    assert params_of(monkeypatch, 'picture_recorder.py', picture_rule='needed', **kw)[0]['save_rule'] == 'needed'
    for rule in ('all', 'needed'):                                             # both programs know whether photos taken in passing are kept
        assert params_of(monkeypatch, 'view_planner.py', mode='station', sensor='rgbd_mast', pictures='true', picture_rule=rule)[0]['save_rule'] == rule
    assert p['hold_s'] == 2.0 and params_of(monkeypatch, 'picture_recorder.py', picture_hold_s='0', **kw)[0]['hold_s'] == 0.0
    station = dict(mode='station', sensor='d455_mast', pictures='true')           # what views.tops needs to know how far a robot must stand back
    q, = params_of(monkeypatch, 'view_planner.py', **station)
    assert (q['wall_height_m'], q['camera_z'], q['camera_up_deg'], q['image']) == (5.0, 0.35, 15.0, [640, 400])
    assert params_of(monkeypatch, 'view_planner.py', wall_height_m='0', **station)[0]['wall_height_m'] == 0.0
    p, = params_of(monkeypatch, 'picture_recorder.py', picture_depth='true', **kw)
    assert p['save_depth'] is True


def test_camera_teams_keep_to_their_own_floor_and_the_lidar_campaigns_stay_as_they_were(monkeypatch):
    def cost(**kw):
        with monkeypatch.context() as m:
            p, = nodes_of(m, 'allocator.py', mode='station', **kw)
        return {k: v for q in p['parameters'] if isinstance(q, dict) for k, v in q.items() if 'taken' in k}
    assert cost(sensor='d455_mast') == {'taken_cost': 1.0, 'view_taken_cost': 1.0}
    assert cost(sensor='lidar')['taken_cost'] == 0.0 and cost(sensor='d455_mast', strategy='coop')['taken_cost'] == 0.0
    assert cost(sensor='lidar', taken_cost='0.5')['taken_cost'] == 0.5


def test_camera_noise_is_for_the_simulated_camera_only(monkeypatch):
    p = params_of(monkeypatch, 'depth_scan.py', mode='sim', sensor='rgbd_mast')
    assert all(q['noise_seed'] == -1 and q['camera_info'] is False for q in p)                       # off unless asked for
    p = params_of(monkeypatch, 'depth_scan.py', mode='sim', sensor='rgbd_mast', camera_noise='true')
    assert [q['noise_seed'] for q in p] == [1, 2, 3] and p[0]['noise.bias'] == 0.01                  # every robot errs in its own way
    for bad in (dict(mode='robot', robot='robot1', sensor='rgbd_mast'), dict(mode='sim', sensor='lidar'), dict(mode='sim', sensor='rgbd')):
        with pytest.raises(RuntimeError, match='camera_noise'):
            build(camera_noise='true', **dict(TEAM, **bad))


def test_the_scan_of_the_d455_comes_from_its_left_lens(monkeypatch):
    """It sits 47.5 mm beside the middle of the camera: with the scan in camera_link everything would be drawn 5 cm too far right."""
    for kw in (dict(mode='sim'), dict(mode='robot', robot='robot1')):
        with monkeypatch.context() as m:
            assert {p['scan_frame'] for p in params_of(m, 'depth_scan.py', sensor='d455_mast', **kw)} <= {f'robot{i}/camera_depth' for i in (1, 2, 3)}
        with monkeypatch.context() as m:
            p, = params_of(m, 'static_frames.py', sensor='d455_mast', **kw)
        i = p['children'].index('robot1/camera_depth')
        assert p['parents'][i] == 'robot1/base_footprint' and p['poses'][4 * i:4 * i + 4] == [0.1, 0.0475, pytest.approx(0.2306, abs=0.2), 0.0]
        assert p['children'].count('robot1/map') == 1 and len(p['poses']) == 4 * len(p['parents'])
    with monkeypatch.context() as m:
        assert not [c for c in params_of(m, 'static_frames.py', mode='sim', sensor='rgbd_mast')[0]['children'] if 'camera' in c]


@pytest.mark.parametrize('sensor', ['d455_mast', 'rgbd_mast', 'lidar'])
def test_a_team_of_seven_stays_below_the_limit_of_the_message_library(sensor):
    """Fast DDS takes 100 participants on one computer; above, most programs stop hearing the clock (n7_pictures_ware1_nostart1 and 2, 2026-12-24: 104).
    Room is left for Gazebo, the launch itself, the recorder, RViz, a bag and some ros2 commands."""
    kw = dict(pictures='true') if sensor != 'lidar' else {}
    found = [n for _, n in build(mode='sim', n=7, sensor=sensor, strategy='sector_division', layout='formation:diamond:1@0,0,0', world='depot', **kw)]
    lasting = [n for n in found if n not in ('create', 'spawner')]
    assert len(lasting) <= 88, len(lasting)


def boxes(monkeypatch, **args):
    """[(executable, participant number)] of all programs of a launch."""
    seen, real = [], Node.__init__

    def note(self, **kw):
        real(self, **kw)
        with open(kw['additional_env']['FASTRTPS_DEFAULT_PROFILES_FILE']) as fh:
            seen.append((kw['executable'], int(re.search('<participantID>([0-9]+)<', fh.read())[1])))
    with monkeypatch.context() as m:
        m.setattr(Node, '__init__', note)
        build(**args)
    return seen


def test_no_program_of_a_launch_inherits_the_message_box_of_another(monkeypatch):
    """n7_fact_dc2 2026-12-25: the allocator took the box of the controller spawner that had just ended, heard nothing, and no robot got a job."""
    monkeypatch.setenv('FASTRTPS_DEFAULT_PROFILES_FILE', os.path.join(HERE, '..', 'config', 'dds_one_computer.xml'))
    seen = boxes(monkeypatch, mode='sim', n=7, sensor='d455_mast', strategy='sector_division', layout='formation:double_column:1@4,5,0', world='depot',
                 pictures='true')
    numbers = [n for _, n in seen]
    assert len(set(numbers)) == len(numbers) and {'spawner', 'create', 'allocator.py', 'async_slam_toolbox_node'} <= {e for e, _ in seen}
    assert max(numbers) <= 119 - 5                       # some are left for programs that are started again
    monkeypatch.delenv('FASTRTPS_DEFAULT_PROFILES_FILE')         # a real robot has no message profile
    seen = boxes(monkeypatch, mode='robot', robot='robot2', **TEAM)
    assert len({n for _, n in seen}) == len(seen) > 5


def test_the_simulated_d455_has_its_lenses_beside_each_other():
    m = importlib.util.module_from_spec(SPEC)
    SPEC.loader.exec_module(m)
    import layouts
    prof = layouts.sensor_profile(os.path.join(HERE, '..', 'config', 'sensors.yaml'), 'd455_mast')
    both = m.add_depth_camera('<robot><link name="camera_link"/></robot>', 'robot2', prof, True)
    depth, colour = ([float(v) for v in p.split()] for p in re.findall(r'<pose>([^<]*)', both))
    for got, y in ((depth, 0.0475), (colour, -0.0115)):
        assert got == pytest.approx((0.0, y, 0.2306, 0.0, -0.2618, 0.0), abs=1e-4)


def test_a_camera_beside_camera_link_without_a_frame_is_refused(monkeypatch):
    import layouts
    real = layouts.sensor_profile
    monkeypatch.setattr(layouts, 'sensor_profile', lambda *a: {k: v for k, v in real(*a).items() if k != 'scan_frame'})
    with pytest.raises(RuntimeError, match='scan_frame'):
        build(mode='sim', **dict(TEAM, sensor='d455_mast'))


@pytest.mark.parametrize('given, wanted', [({}, None), ({'div_turn_room_m': 1.6}, 1.6)])
def test_the_room_to_turn_reaches_every_robot(given, wanted):
    """A robot with a larger turning circle needs more room in front of a wall (logic.TURN_ROOM_M is for 0.8 m)."""
    limits = importlib.util.spec_from_file_location('logic', os.path.join(HERE, '..', 'langrobot_mapscale', 'logic.py'))
    logic = importlib.util.module_from_spec(limits)
    limits.loader.exec_module(logic)
    m = importlib.util.module_from_spec(SPEC)
    SPEC.loader.exec_module(m)
    ctx, started, real = LaunchContext(), [], m.Node
    m.Node = lambda **kw: started.append(kw) or real(**kw)
    for a in m.generate_launch_description().entities:
        if isinstance(a, DeclareLaunchArgument):
            ctx.launch_configurations[a.name] = ''.join(s.perform(ctx) for s in a.default_value or [])
    ctx.launch_configurations.update({k: str(v) for k, v in {**TEAM, **given}.items()}, mode='robot', robot='robot2')
    nodes(m.setup(ctx))
    explorer = next(kw for kw in started if kw.get('executable') == 'explorer.py')
    got = {k: v for p in explorer['parameters'] if isinstance(p, dict) for k, v in p.items()}
    assert got['boot_turn_room_m'] == (wanted or logic.TURN_ROOM_M)


def test_the_slam_programs_are_watched_where_they_run(monkeypatch):
    """A SLAM program that comes up deaf is ended by slam_guard.py and started again by the launch file (n7_ware_v2 2026-12-25: robot4 without a map)."""
    for kw, robots in ((dict(mode='sim', n=2), ['robot1', 'robot2']), (dict(mode='robot', robot='robot1'), ['robot1']), (dict(mode='gazebo', n=2), [''])):
        with monkeypatch.context() as m:
            for p in params_of(m, 'static_frames.py', sensor='d455_mast', **kw):
                assert p['guard_robots'] == robots
    with open(os.path.join(HERE, '..', 'launch', 'mapscale.launch.py')) as fh:
        slam = fh.read().split("executable='async_slam_toolbox_node'")[1].split('TimerAction')[0]
    assert 'respawn=True' in slam
