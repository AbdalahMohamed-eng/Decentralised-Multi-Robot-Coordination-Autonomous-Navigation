"""N Ackermann robots mapping an unknown world, one merged map.

  ros2 launch langrobot_mapscale mapscale.launch.py n:=7 [world:=warehouse layout:=spread seed:=3]

world: a name of config/worlds.yaml (factory, warehouse) or the path of a .sdf whose file name is
such a name. layout: a layout of that world in config/start_layouts.yaml (robot k takes pose k). The start poses
are resolved ONCE here (layout + optional seeded jitter) and the same list goes to the spawner, the spawn TF, the
merger and team_awareness. Defaults (factory, row_default, no jitter) reproduce the 1/2/7 campaign.

Per robot robotK: LiDAR, slam_toolbox (own map frame), Nav2, ultrasonic safety supervisor,
team_awareness, explorer. One merger, one coordinator. TF tree (single /tf, prefixed frames):
  map -> robotK/map (static, spawn pose) -> robotK/odom (slam_toolbox)
      -> robotK/base_footprint (ros2_control odometry) -> robotK/base_link (URDF)
The world file goes to Gazebo only; /eval/ground_truth is bridged for the evaluator only."""
import math
import os
import sys
import tempfile

import xacro
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node as RosNode
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml

US_SENSORS = ['front', 'front_left', 'front_right', 'rear', 'rear_left', 'rear_right', 'rear_outer_left',
              'rear_outer_right']
# Environment of every measured run (same for every team size; REPORT.md, "Reduced stack"):
SPAWNER_TRIES = 3
FIRST_ROBOT_S = 15.0       # [s] wall, until robot1 is put into Gazebo: by then the first 25 programs have found each other. At 5 s the answer with its
#                            description was lost in 4 of about 70 starts and Gazebo stood still (eval/rviz_check.sh, lost_answer). NOT PROVEN to be enough
NAV_STAGGER_S = 15.0       # between Nav2 bring-ups of consecutive robots (was 4.0)
BOND_TIMEOUT_S = 120.0     # Nav2 lifecycle manager bond timeout (was 30.0); Humble has no separate service timeout
LIDAR_SAMPLES = 360        # unchanged; 180 was tried and left map gaps wider than the frontier code closes
LIDAR_RATE_HZ = 5          # was 10 Hz
CAMERA_SDF = ('<sdf version="1.8"><model name="overhead_cam"><static>true</static>'
              '<link name="link"><sensor name="cam" type="camera">'
              '<always_on>1</always_on><update_rate>5</update_rate><topic>/overhead/image</topic>'
              '<camera><horizontal_fov>{hfov}</horizontal_fov><image><width>960</width><height>640</height>'
              '<format>R8G8B8</format></image><clip><near>0.5</near><far>60</far></clip></camera>'
              '</sensor></link></model></sdf>')
RVIZ_VIEW_PX = (1050, 820)   # [px] map area of the 1400 x 900 RViz window in rviz/overlap.rviz (panels excluded)
NAV_NODES = ['controller_server', 'planner_server']      # reduced stack: no BT navigator, behaviours, smoothers
# [m/s] highest nav_speed accepted: wheel joint velocity limit 15.38 rad/s x wheel radius
# (ackermann_description/urdf/base.xacro:36) = 0.5 m/s, also separation_guard MAX_SPEED. A higher value needs the
# owner's decision (PROMPT_sector_division.md: "if the controller limit is below the value, stop and ask").
NAV_SPEED_LIMIT = 0.5
# nav_team_map. Routes of planner_server on the true depot map keep 0.34 m or more with this radius (0.30 m with 0.26). It has to cover
# pallets that stick out up to 0.15 m below what the LiDAR (0.214 m high) sees of the crates (n7_rel_r10 2026-12-22: 0.052 m gap).
# 0.35 found the same routes, but a robot that stops closer than the radius gets no plan at all.
PLANNER_RADIUS_M = 0.30
# [m] = map resolution. SmacPlannerHybrid turns its minimum turning radius into cells ONCE, when it is configured, with the costmap's
# resolution of that moment. leader_nav2_params.yaml has 0.1; the static layer switches to the map's 0.05 when the first map
# arrives, after that. Every plan then used HALF the radius: curves of 0.40 m, which the robot (0.60 m) cannot follow.
PLANNER_RESOLUTION_M = 0.05
# slam_toolbox loop_match_maximum_variance_coarse, 3.0 in ackermann_bringup/config/slam.yaml: how uncertain the place of a loop closure may be.
# In a long aisle the scan looks the same everywhere along it; with 3.0 the robot was "recognised" up to 1.8 m away (n7_factory_w3
# 2026-12-22: robot1 0.76 m wrong from one second to the next, to the end). Real slam_toolbox on 11 recorded drives in three worlds (scans
# cast in the true maps): 3.0 jumped in 3 of them, 0.3 in none; one drive became less exact (0.14 -> 0.29 m at most).
LOOP_MATCH_VARIANCE_M2 = 0.3
# PROVISIONAL: a metre backward counts as two, and every change of direction as half a cell more: 73 of 76 refused goals of n7_pictures_front3 get a path
REVERSE_PENALTY, CHANGE_PENALTY = 2.0, 0.5
SETTLE_S, ARRIVAL_S = 3.0, 1.0  # [s] a robot stands at a goal before it asks for the next one: until the map shows what it saw; or, with quick_goals, until
#                                the photo is taken (0.6 s): the allocator leaves out what is in view until the map shows it
CAMERA_GOAL_TOLERANCE_M = 0.05  # [m] forward camera only, see nav_params
PLANNER_TURN_RADIUS_M = 0.70    # [m] the robot turns 0.601 m (wheelbase 0.23529 / tan 0.373302); the rest is for the path follower


RPP = {'plugin': 'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
       'desired_linear_vel': 0.3, 'lookahead_dist': 0.6, 'min_lookahead_dist': 0.3, 'max_lookahead_dist': 0.9,
       'lookahead_time': 1.5, 'transform_tolerance': 0.2, 'use_velocity_scaled_lookahead_dist': False,
       'min_approach_linear_velocity': 0.08, 'approach_velocity_scaling_dist': 0.6,
       'use_collision_detection': True, 'max_allowed_time_to_collision_up_to_carrot': 1.0,
       'use_regulated_linear_velocity_scaling': True, 'use_cost_regulated_linear_velocity_scaling': False,
       'regulated_linear_scaling_min_radius': 0.9, 'regulated_linear_scaling_min_speed': 0.1,
       'use_rotate_to_heading': False, 'allow_reversing': False}


class Node(RosNode):
    """A program with a message box of its own: one that inherits the box of a program that has ended can stay deaf (langrobot_mapscale/dds_numbers.py)."""
    numbers = None             # dds_numbers.Numbers of this launch

    def __init__(self, *, additional_env=None, **kw):
        if Node.numbers:
            own, numbers = Node.numbers.env(), Node.numbers
            additional_env = {**(additional_env or {}), **own}
            if kw.get('respawn') and 'on_exit' not in kw:
                kw['on_exit'] = lambda _event, _context: numbers.renew(*own.values()) and None        # before it is started again
        super().__init__(additional_env=additional_env, **kw)


def nav_params(base, ns, allow_unknown=False, map_topic='/map', nav_speed=RPP['desired_linear_vel'], team_map=False,
               use_sim=True, all_round=True, reverse=False):
    """leader_nav2_params.yaml (unchanged on disk) reduced to what exploration needs, rewritten for one
    mapping robot: its own frames and topics, teammates from /<ns>/teammates_cloud, no planning through
    unknown space. Kept: global + local costmap, Smac Hybrid planner, controller server (Regulated Pure
    Pursuit instead of MPPI: no rotate-in-place, Ackermann-compatible). Dropped sections: bt_navigator,
    smoother_server, behavior_server, waypoint_follower, velocity_smoother."""
    cfg = yaml.safe_load(yaml.safe_dump(base).replace('/leader/', f'/{ns}/').replace('leader/', f'{ns}/'))
    cfg = {k: cfg[k] for k in ('controller_server', 'planner_server', 'local_costmap', 'global_costmap')}
    # allow_unknown: launch argument nav_allow_unknown (default false = every campaign run); diagnosis only
    cfg['planner_server']['ros__parameters']['GridBased']['allow_unknown'] = allow_unknown
    # map_topic: /map (default) or /map_planning (launch argument planning_map), the static layer's map
    cfg['global_costmap']['global_costmap']['ros__parameters']['static_layer']['map_topic'] = map_topic
    if team_map:
        # launch argument nav_team_map: the planner's teammates come from /<ns>/map_nav (team_awareness.py: all of them,
        # at their present place) instead of the obstacle layer (only within 8 m, old marks stay until a ray clears them).
        # The LOCAL costmap, which the controller's collision check uses, keeps the raw scan and the teammate cloud.
        glob = cfg['global_costmap']['global_costmap']['ros__parameters']
        glob['static_layer']['map_topic'] = f'/{ns}/map_nav'
        # the explorer refuses a path closer than 0.28 m to anything (path_clearance); the planner allowed 0.20 m;
        # more than that check, because the robot does not follow the path exactly (PLANNER_RADIUS_M)
        glob['robot_radius'] = PLANNER_RADIUS_M
        glob['resolution'] = PLANNER_RESOLUTION_M
        cfg['planner_server']['ros__parameters']['GridBased']['minimum_turning_radius'] = PLANNER_TURN_RADIUS_M
        glob['obstacle_layer']['observation_sources'] = 'scan'
        glob['obstacle_layer']['scan']['topic'] = f'/{ns}/scan_filtered'
        glob['obstacle_layer'].pop('teammates')
        if not all_round:
            # A forward camera does not see beside and behind itself, so old marks of this layer are never cleared. In n1_rgbd_w2
            # (2026-12-23) marks 5 to 10 cm beside the walls closed the only way out of an aisle. The planner uses the merged map alone;
            # the LOCAL costmap (collision check while driving) keeps the scan. Its teammates come from a grid that is drawn anew 5 times a
            # second: marked by the cloud they stayed as ghosts after they had left the picture (n7_rgbd_wedge_w2: 6 goals aborted in 110 s).
            glob['plugins'] = [p for p in glob['plugins'] if p != 'obstacle_layer']
            glob.pop('obstacle_layer')
            loc = cfg['local_costmap']['local_costmap']['ros__parameters']
            loc['plugins'] = ['team_layer', *loc['plugins']]            # first: it overwrites, the obstacle layer after it takes the maximum
            loc['team_layer'] = {'plugin': 'nav2_costmap_2d::StaticLayer', 'map_topic': f'/{ns}/team_grid', 'map_subscribe_transient_local': True}
            loc['obstacle_layer']['observation_sources'] = 'scan'
            loc['obstacle_layer']['scan']['topic'] = f'/{ns}/scan_filtered'
            loc['obstacle_layer'].pop('teammates')
    cfg['global_costmap']['global_costmap']['ros__parameters']['inflation_layer'].update(
        {'inflation_radius': 0.8, 'cost_scaling_factor': 2.5})
    ctl = cfg['controller_server']['ros__parameters']
    ctl['FollowPath'] = dict(RPP)
    # nav_speed (launch argument, default 0.3 = RPP desired_linear_vel above): the only value it changes
    ctl['FollowPath']['desired_linear_vel'] = nav_speed
    if reverse:
        # Reverse gear (launch argument nav_reverse): a car with the nose at a rack has to back out (legs.py). Backward the ultrasonic supervisor
        # allows 0.25 m/s, and only while all five rear sensors are healthy; the path stays on floor that is known to be free. One planner per
        # process: SmacPlannerHybrid keeps its motion tables in static variables, a second one with another motion model would change the first
        cfg['planner_server']['ros__parameters']['GridBased'].update(motion_model_for_search='REEDS_SHEPP', reverse_penalty=REVERSE_PENALTY,
                                                                     change_penalty=CHANGE_PENALTY)
        ctl['FollowPath']['allow_reversing'] = True
    # RPP cannot rotate in place on an Ackermann base, so an end heading cannot be required
    ctl['general_goal_checker']['yaw_goal_tolerance'] = 3.14
    if team_map and not all_round:
        # The checker only looks at the distance to the last pose: a robot that crosses its goal at the beginning of a loop "arrives" at
        # once, looking the wrong way (4 of 17 goals of n1_rgbd_w3, 56 to 93 deg). The explorer's finish line (arrival.py) ends the goal.
        ctl['general_goal_checker']['xy_goal_tolerance'] = CAMERA_GOAL_TOLERANCE_M
    cfg['lifecycle_manager'] = {'ros__parameters': {
        'use_sim_time': use_sim, 'autostart': True, 'node_names': NAV_NODES, 'bond_timeout': BOND_TIMEOUT_S}}
    return cfg


def nav_stack(ns, params_file, use_sim=True):
    """One process per robot (src/nav_stack.cpp): controller_server, planner_server and their lifecycle manager."""
    params = ParameterFile(RewrittenYaml(
        source_file=params_file, root_key=ns, param_rewrites={'use_sim_time': str(use_sim)}, convert_types=True),
        allow_substs=True)
    return [Node(package='langrobot_mapscale', executable='nav_stack', name=None, namespace=ns, output='screen',
                 parameters=[params])]


def controller_yaml(ns, base, out_dir, use_sim=True, odom_tf=True, imu_sensor='imu_sensor'):
    ack = dict(base['ackermann_controller']['ros__parameters'])
    ack.update({'use_sim_time': use_sim, 'enable_odom_tf': odom_tf, 'odom_frame_id': f'{ns}/odom',
                'base_frame_id': f'{ns}/base_footprint', 'reference_timeout': 0.5})
    cm = dict(base['controller_manager']['ros__parameters'], use_sim_time=use_sim)
    path = os.path.join(out_dir, f'{ns}_controllers.yaml')
    with open(path, 'w') as fh:
        yaml.safe_dump({f'/{ns}/controller_manager': {'ros__parameters': cm},
                        f'/{ns}/ackermann_controller': {'ros__parameters': ack},
                        f'/{ns}/joint_state_broadcaster': {'ros__parameters': {'use_sim_time': use_sim}},
                        **({f'/{ns}/imu_broadcaster': {'ros__parameters': dict(
                            base['imu_broadcaster']['ros__parameters'], frame_id=f'{ns}/imu_link', sensor_name=imu_sensor)}}
                           if 'imu_broadcaster' in base else {})},
                       fh, sort_keys=False)
    return path


def wheel_gyro(ns, prof, use_sim, wall_heading, wall_place, start):
    """Wheel way at the rear axle + gyro -> odom TF (scripts/wheel_gyro_odometry.py, ADR 0004), odometry:=wheel_gyro."""
    wheels, out = (f'/{ns}/odom', f'/{ns}/odom_filtered') if use_sim else (f'/{ns}/ackermann_controller/odometry', f'/{ns}/odom')
    return [Node(package='langrobot_mapscale', executable='wheel_gyro_odometry.py', name='wheel_gyro_odometry', namespace=ns, output='screen',
                 respawn=False,             # after a restart the position would jump back to the start: better no odometry, the robot stops
                 parameters=[{'use_sim_time': use_sim, 'odom_frame': f'{ns}/odom', 'base_frame': f'{ns}/base_footprint',
                              'robot_name': ns, 'start_x': float(start[0]), 'start_y': float(start[1]), 'start_yaw': float(start[2]),
                              'wall_heading': wall_heading and prof['kind'] == 'depth',         # with the LiDAR the scan matcher does it
                              'wall_place': wall_place and prof['kind'] == 'depth',
                              'sensor_in_base': [float(v) for v in prof['pose_in_base']], 'range': [float(v) for v in prof['range']]}],
                 remappings=[('imu', f'/{ns}/imu_broadcaster/imu'), ('wheels', wheels), ('odom_filtered', out), ('scan', f'/{ns}/scan_filtered')])]


def odometry_filter(ns, ack_share, tmp, use_sim):
    """Wheel speed + IMU yaw rate -> odom TF (robot_localization, ackermann_bringup/config/ekf.yaml with this robot's names).
    On physical robots always; in the simulation for depth cameras, whose map is built on the odometry (slam_depth.yaml):
    the wheel odometry alone was 23 deg wrong after some tight curves (run n2_rgbd_c5 2026-12-22). The gyro goes through
    imu_bias.py first: its bias alone turned standing robots by 1 deg in 25 s (n4_rgbd_c7). Returns both nodes."""
    with open(os.path.join(ack_share, 'config', 'ekf.yaml')) as fh:
        ekf = yaml.safe_load(fh)['ekf_filter_node']['ros__parameters']
    # gz_ros2_control publishes the controller's odometry as /<ns>/odom (control.xacro remapping)
    wheels, out = (f'/{ns}/odom', f'/{ns}/odom_filtered') if use_sim else \
        (f'/{ns}/ackermann_controller/odometry', f'/{ns}/odom')
    ekf.update({'use_sim_time': use_sim, 'odom_frame': f'{ns}/odom', 'world_frame': f'{ns}/odom', 'map_frame': f'{ns}/map',
                'base_link_frame': f'{ns}/base_footprint', 'odom0': wheels,
                'imu0': f'/{ns}/imu_corrected', 'publish_tf': True})
    ekf_file = os.path.join(tmp, f'{ns}_ekf.yaml')
    with open(ekf_file, 'w') as fh:
        yaml.safe_dump({f'/{ns}/ekf_filter_node': {'ros__parameters': ekf}}, fh, sort_keys=False)
    return [
        Node(package='langrobot_mapscale', executable='imu_bias.py', name='imu_bias', namespace=ns, output='screen',
             respawn=True, parameters=[{'use_sim_time': use_sim}],
             remappings=[('imu', f'/{ns}/imu_broadcaster/imu'), ('wheels', wheels), ('imu_corrected', f'/{ns}/imu_corrected')]),
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node', namespace=ns, output='screen',
             parameters=[ekf_file], remappings=[('/odometry/filtered', out), ('odometry/filtered', out)])]


def camera_remaps(prefix, depth=None, color=None, color_depth=None):
    """Our topic names -> those of a camera driver. The lens data stand beside the picture under the name camera_info, a ROS convention."""
    beside = lambda t: t.rsplit('/', 1)[0] + '/camera_info'                                       # noqa: E731
    return ([('depth', depth), ('camera_info', beside(depth))] if depth else []) \
        + ([(prefix + 'image', color), (prefix + 'camera_info', beside(color))] if color else []) \
        + ([(prefix + 'depth_image', color_depth)] if color_depth else [])


def hardware_actions(ns, urdf, controllers_file):
    """mode:=robot hardware:=true: this robot's own ros2_control (ackermann_hardware) in its namespace, as
    ackermann_bringup/robot.launch.py does for one robot without a namespace. NOT TESTED ON A ROBOT."""
    return [
        Node(package='controller_manager', executable='ros2_control_node', namespace=ns, output='screen',
             parameters=[{'robot_description': urdf}, controllers_file],
             remappings=[(f'/{ns}/ackermann_controller/reference', f'/{ns}/cmd_vel_stamped')])]


def lidar_driver(ns, prof, port):
    """RPLidar driver of the workspace (src/sllidar_ros2) on the robot's scan topic and frame."""
    return Node(package='sllidar_ros2', executable='sllidar_node', name='sllidar_node', namespace=ns, output='screen',
                parameters=[{'channel_type': 'serial', 'serial_port': port, 'serial_baudrate': 115200,
                             'frame_id': f"{ns}/{prof['link']}", 'inverted': False, 'angle_compensate': True,
                             'use_sim_time': False}])


def reduce_lidar(urdf):
    """Fewer LiDAR rays and a lower update rate (the URDF on disk is unchanged: 360 rays, 10 Hz)."""
    a = urdf.index('type="gpu_lidar"')
    b = urdf.index('</sensor>', a)
    part = urdf[a:b]
    assert '<samples>360</samples>' in part and '<update_rate>10</update_rate>' in part
    part = part.replace('<samples>360</samples>', f'<samples>{LIDAR_SAMPLES}</samples>')
    part = part.replace('<update_rate>10</update_rate>', f'<update_rate>{LIDAR_RATE_HZ}</update_rate>')
    return urdf[:a] + part + urdf[b:]


CAMERA_LINK = (0.10, 0.0, 0.1194)       # [m] camera_link of sensors.xacro in base_footprint; the cameras are placed against it
DEPTH_SDF = ('<gazebo reference="{link}"><sensor name="depth" type="depth_camera"><pose>{pose}</pose><always_on>1</always_on>'
             '<update_rate>{rate}</update_rate><topic>{topic}</topic><gz_frame_id>{frame}</gz_frame_id><camera>'
             '<horizontal_fov>{fov}</horizontal_fov><image><width>{w}</width><height>{h}</height>'
             '<format>R_FLOAT32</format></image><clip><near>{near}</near><far>{far}</far></clip></camera>'
             '</sensor></gazebo>')


# pictures:=true. One sensor for the colour picture and its exact depth: the same pixels and the same time stamp. pose: in the link's frame
COLOR_SDF = ('<gazebo reference="{link}"><sensor name="color_{name}" type="rgbd_camera"><pose>{pose}</pose><always_on>1</always_on>'
             '<update_rate>{rate}</update_rate><topic>{topic}</topic><gz_frame_id>{frame}</gz_frame_id><camera>'
             '<horizontal_fov>{fov}</horizontal_fov><image><width>{w}</width><height>{h}</height>'
             '<format>R8G8B8</format></image><clip><near>0.05</near><far>{far}</far></clip></camera>'
             '</sensor></gazebo>')


# sensors.xacro has the imu_link but no Gazebo sensor on it, so the imu_sensor interfaces of control.xacro did not exist (run
# n4_rgbd_c6 2026-12-22: imu_broadcaster not activated). Noise: PROVISIONAL, order of a low-cost MEMS gyro after calibration.
IMU_SDF = ('<gazebo reference="imu_link"><sensor name="imu_sensor" type="imu"><always_on>1</always_on>'
           '<update_rate>50</update_rate><imu><angular_velocity><z><noise type="gaussian"><mean>0.0</mean>'
           '<stddev>0.005</stddev><bias_mean>0.0005</bias_mean><bias_stddev>0.0005</bias_stddev></noise></z>'
           '</angular_velocity></imu></sensor></gazebo>')


def sim_imu_name(ns):
    """gz_ros2_control (Humble) looks in the whole world for an IMU with the name in <ros2_control>: with 'imu_sensor' in every
    robot all robots read robot1's gyro (run n4_rgbd_c7 2026-12-22: standing robots turned by 124 deg)."""
    return f'{ns}_imu_sensor'


def scan_frame(ns, prof):
    """The frame of the scan for a camera whose lens is not at camera_link of the robot model (sensors.yaml scan_frame). As high as camera_link: a planar
    scan, and the height of the lens is a parameter of depth_scan. Returns parent, child, x, y, z, yaw."""
    x, y, yaw = (float(v) for v in prof['pose_in_base'])
    return f'{ns}/base_footprint', f"{ns}/{prof['scan_frame']}", x, y, float(CAMERA_LINK[2]), yaw


def static_frames(frames, sim_time, guard=(), out_dir=''):
    """All fixed frames of this launch from one process (scripts/static_frames.py says why). guard: robots whose SLAM runs on this computer."""
    return Node(package='langrobot_mapscale', executable='static_frames.py', name='static_frames', output='screen',
                parameters=[dict(sim_time, guard_robots=list(guard) or [''], out_dir=out_dir,
                                 parents=[f[0] for f in frames], children=[f[1] for f in frames], poses=[float(v) for f in frames for v in f[2:]])])


def add_depth_camera(urdf, ns, prof, pictures=False):
    """The robot with a depth camera instead of the LiDAR (sensor:=rgbd): added to the generated URDF, the files of
    ackermann_description are unchanged (call xacro with enable_lidar false). pictures: and the picture cameras (without a body: the mast is not simulated)."""
    if 'name="lidar" type="gpu_lidar"' in urdf:           # (the ultrasonic arrays are gpu_lidar sensors too)
        raise RuntimeError('add_depth_camera: the robot still has its LiDAR sensor (xacro enable_lidar:=false)')
    if f'<link name="{prof["link"]}"' not in urdf:
        raise RuntimeError(f"sensors.yaml link {prof['link']!r} is not in the robot model")
    w, h = prof['image']

    def place(x, y, z, yaw, up):
        """SDF pose in the frame of camera_link; a positive pitch looks down."""
        v = (x - CAMERA_LINK[0], y - CAMERA_LINK[1], z - CAMERA_LINK[2], 0.0, -math.radians(up), math.radians(yaw))
        return ' '.join(f'{k:.5f}' for k in v)
    pose = place(*prof['pose_in_base'][:2], prof['height'], 0.0, prof.get('up', 0.0))
    block = DEPTH_SDF.format(link=prof['link'], pose=pose, rate=prof['rate_hz'], topic=f'/{ns}/depth', frame=f"{ns}/{prof['link']}",
                             fov=prof['fov'], w=w, h=h, near=0.05, far=prof['range'][1] + 2.0)
    if pictures:
        c = prof['color']
        for name, m in c['cameras'].items():
            block += COLOR_SDF.format(link=prof['link'], name=name, pose=place(*(m[k] for k in ('x', 'y', 'z', 'yaw', 'up'))), rate=c['rate_hz'],
                                      topic=f'/{ns}/color_{name}', frame=f'{ns}/color_{name}', fov=c['fov'], w=c['image'][0], h=c['image'][1],
                                      far=c['far'])
    i = urdf.rindex('</robot>')
    imu = '' if 'type="imu"' in urdf else IMU_SDF
    return (urdf[:i] + block + imu + urdf[i:]).replace('"imu_sensor"', f'"{sim_imu_name(ns)}"')


def resolve_world(world, share, bringup):
    """(path, name) of the world argument: a path is used as given; a bare name is share/worlds/<name>.sdf, or the
    langrobot_bringup world of that name (factory)."""
    if world.endswith('.sdf') or os.sep in world:
        path = os.path.expanduser(world)
    else:
        path = next((p for p in (os.path.join(share, 'worlds', f'{world}.sdf'),
                                 os.path.join(bringup, 'worlds', f'{world}.sdf')) if os.path.exists(p)), None)
        if path is None:
            raise RuntimeError(f'world {world!r}: no {world}.sdf in {share}/worlds or {bringup}/worlds')
    if not os.path.exists(path):
        raise RuntimeError(f'world file {path} does not exist')
    return path, os.path.splitext(os.path.basename(path))[0]


def rviz_for_world(share, box, out_dir):
    """rviz/overlap.rviz with the top-down view centred on the world's score box and scaled to show all of it."""
    with open(os.path.join(share, 'rviz', 'overlap.rviz')) as fh:
        text = fh.read()
    old = '      Scale: 25\n      X: 12\n      Y: 10\n'
    if old not in text:
        raise RuntimeError('rviz/overlap.rviz: view block changed; update rviz_for_world')
    scale = min(RVIZ_VIEW_PX[0] / (box[2] - box[0]), RVIZ_VIEW_PX[1] / (box[3] - box[1]))
    cx, cy = (box[0] + box[2]) / 2, (box[1] + box[3]) / 2
    text = text.replace(old, f'      Scale: {scale:.1f}\n      X: {cx}\n      Y: {cy}\n')
    path = os.path.join(out_dir, 'overlap.rviz')
    with open(path, 'w') as fh:
        fh.write(text)
    return path


def start_controllers(make, then, tries=SPAWNER_TRIES):
    """[handler], spawner: `then` (actions) starts after the controllers of one robot run. make() -> a new spawner node. A spawner that failed is
    started again: n7_pictures_check2_nostart1 (2026-12-23) lost the answer to one request, gave up with "already loaded", and the team waited
    for that robot for ever. The second start finds the controller loaded and only has to switch it on."""
    node = make()

    def done(event, _context):
        if event.returncode == 0 or tries <= 1:
            return then                                  # failed for good: the team does not start, and eval/sequence.sh begins again
        handlers, again = start_controllers(make, then, tries - 1)
        return [LogInfo(msg=f'controller spawner failed ({event.returncode}): once more'), *handlers, TimerAction(period=2.0, actions=[again])]
    return [RegisterEventHandler(OnProcessExit(target_action=node, on_exit=done))], node


def setup(context):
    lc = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    mode = lc('mode')
    if mode not in ('sim', 'gazebo', 'robot', 'station'):
        raise RuntimeError(f'mode {mode!r}: sim | gazebo | robot | station')
    with_gazebo = mode in ('sim', 'gazebo')
    use_sim = {'auto': with_gazebo, 'true': True, 'false': False}[lc('use_sim_time')]
    hardware = mode == 'robot' and lc('hardware') == 'true'
    if hardware and use_sim:
        raise RuntimeError('hardware:=true needs use_sim_time:=false')
    sys.path.insert(0, os.path.join(get_package_prefix('langrobot_mapscale'), 'lib', 'langrobot_mapscale'))
    import dds_numbers
    import interrobot
    import layouts
    import logic
    import usonic

    n = int(lc('n'))
    share = get_package_share_directory('langrobot_mapscale')
    guard_on, resv_on = lc('separation_guard') == 'true', lc('reservation') == 'true'
    explore = lc('explorer') == 'true'
    planning = lc('planning_map') == 'true'
    plan_params = {'clear_no_return': lc('clear_no_return') == 'true'}
    diag_canvas = [float(v) for v in lc('diagnostic_fixed_canvas').split(',') if v.strip()] or [0.0]
    if plan_params['clear_no_return'] and not planning:
        raise RuntimeError('clear_no_return:=true needs planning_map:=true')
    map_topic = '/map_planning' if planning else '/map'
    # also for one robot: nav_params(team_map) carries the planner's real turning radius (n1_rgbd_w1 2026-12-23: it planned 0.40 m curves)
    team_map = {'auto': lc('strategy') == 'sector_division', 'true': True, 'false': False}[lc('nav_team_map')]
    nav_speed = float(lc('nav_speed'))
    if not 0.0 < nav_speed <= NAV_SPEED_LIMIT:
        raise RuntimeError(f'nav_speed {nav_speed} m/s outside (0, {NAV_SPEED_LIMIT}]: above the wheel joint velocity '
                           f'limit (base.xacro:36); needs the owner\'s decision, not a launch argument')
    bringup = get_package_share_directory('langrobot_bringup')
    ack = get_package_share_directory('ackermann_bringup')
    desc = get_package_share_directory('ackermann_description')
    out_dir = os.path.expanduser(lc('out_dir'))
    tmp = tempfile.mkdtemp(prefix='langrobot_mapscale_')
    Node.numbers = dds_numbers.Numbers(os.environ.get(dds_numbers.ENV), os.path.join(tmp, 'dds'))
    world, wname = resolve_world(lc('world') or 'factory', share, bringup)
    wcfg = layouts.load(os.path.join(share, 'config', 'worlds.yaml'))
    # a world without an entry can be explored too: only the overhead video camera and the RViz view need the entry
    wcfg = wcfg.get(wname, {'overhead_camera': None, 'score_box': None})
    prof = layouts.sensor_profile(os.path.join(share, 'config', 'sensors.yaml'), lc('sensor'))
    # auto: camera robots. LiDAR robots plan forward only, as in every earlier run
    reverse = {'auto': team_map and float(prof['fov']) < 6.0, 'true': True, 'false': False}[lc('nav_reverse')]
    if prof['kind'] == 'depth' and 'scan_frame' not in prof and tuple(prof['pose_in_base'][:2]) != CAMERA_LINK[:2]:
        raise RuntimeError(f"sensor {lc('sensor')!r} does not sit at camera_link of the robot model: its profile needs a scan_frame")
    sensor = {'sensor_in_base': [float(v) for v in prof['pose_in_base']]}
    sensor_range = float(prof['range'][1])
    fuse_imu = hardware or prof['kind'] == 'depth'
    pictures = lc('pictures') == 'true'
    lens = {'auto': hardware, 'true': True, 'false': False}[lc('camera_info')]                 # a real camera brings its own lens data
    picture_depth = {'auto': not hardware, 'true': True, 'false': False}[lc('picture_depth')]
    noisy = lc('camera_noise') == 'true'
    if noisy and (not with_gazebo or prof['kind'] != 'depth' or 'noise' not in prof):
        raise RuntimeError('camera_noise:=true is for the simulation and a depth camera whose profile in config/sensors.yaml has noise values')
    drivers = {k: lc(k) for k in ('depth_topic', 'color_topic', 'color_depth_topic') if lc(k)}
    if drivers and (mode != 'robot' or prof['kind'] != 'depth' or (len(prof.get('color', {}).get('cameras', {})) != 1 and set(drivers) != {'depth_topic'})):
        raise RuntimeError(f'{", ".join(drivers)}: only for mode:=robot and a profile of config/sensors.yaml with one camera')
    if pictures and 'color' not in prof:
        raise RuntimeError(f'pictures:=true needs a sensor with a colour camera (sensor:=rgbd), not {lc("sensor")!r}')
    if fuse_imu and with_gazebo and 'imu-system' not in open(world).read():
        raise RuntimeError(f'{world}: sensor {lc("sensor")!r} needs the IMU, and this world has no imu-system plugin')
    start = layouts.jitter(layouts.poses(layouts.load(os.path.join(share, 'config', 'start_layouts.yaml')), wname,
                                         lc('layout'), n),
                           int(lc('seed')), float(lc('start_jitter_xy')), float(lc('start_jitter_yaw')))
    with open(os.path.join(ack, 'config', 'controllers.yaml')) as fh:
        base_ctrl = yaml.safe_load(fh)
    with open(os.path.join(bringup, 'config', 'leader_nav2_params.yaml')) as fh:
        base_nav = yaml.safe_load(fh)
    us_cfg = os.path.join(bringup, 'config', 'ultrasonic.yaml')
    with open(us_cfg) as fh:
        us_sensors = yaml.safe_load(fh)['sensors']
    # slam.yaml is keyed 'slam_toolbox', which does not match a namespaced node: rekey it
    with open(os.path.join(ack, 'config', 'slam.yaml')) as fh:
        slam_cfg = yaml.safe_load(fh)['slam_toolbox']
    if lc('slam_profile'):
        # config/slam_<profile>.yaml: overrides of slam.yaml, generated here (the submodule file is not edited)
        with open(os.path.join(share, 'config', f"slam_{lc('slam_profile')}.yaml")) as fh:
            slam_cfg = layouts.merge_ros_params(slam_cfg, yaml.safe_load(fh))
    if lc('strategy') == 'sector_division':
        slam_cfg = layouts.merge_ros_params(slam_cfg, {'loop_match_maximum_variance_coarse': LOOP_MATCH_VARIANCE_M2})
    slam_file = os.path.join(tmp, 'slam.yaml')
    with open(slam_file, 'w') as fh:
        yaml.safe_dump({'/**': slam_cfg}, fh, sort_keys=False)
    if prof['kind'] != 'lidar':
        with open(os.path.join(share, 'config', 'slam_depth.yaml')) as fh:
            slam_cfg = layouts.merge_ros_params(slam_cfg, yaml.safe_load(fh))
        slam_cfg = layouts.merge_ros_params(slam_cfg, {'min_laser_range': float(prof['range'][0]),
                                                       'max_laser_range': logic.FREE_RAY_MAP * sensor_range})
        with open(slam_file, 'w') as fh:
            yaml.safe_dump({'/**': slam_cfg}, fh, sort_keys=False)
    sim_time = {'use_sim_time': use_sim}
    names = layouts.names(n)

    bridge = [('/clock', 'rosgraph_msgs/msg/Clock', 'gz.msgs.Clock', '/clock')]
    for ns in names:
        if prof['kind'] == 'lidar':
            bridge.append((f'/{ns}/scan', 'sensor_msgs/msg/LaserScan', 'gz.msgs.LaserScan', f'/{ns}/scan'))
        else:
            bridge.append((f'/{ns}/depth', 'sensor_msgs/msg/Image', 'gz.msgs.Image', f'/{ns}/depth'))
        bridge += [(f'/{ns}/ultrasonic/{a}/scan', 'sensor_msgs/msg/LaserScan', 'gz.msgs.LaserScan',
                    f'/{ns}/ultrasonic/{a}/scan') for a in ('front_array', 'rear_array')]
        bridge.append(('/eval/ground_truth', 'tf2_msgs/msg/TFMessage', 'gz.msgs.Pose_V',
                       f'/model/{ns}/ground_truth/pose'))
    bridge.append(('/overhead/image', 'sensor_msgs/msg/Image', 'gz.msgs.Image', '/overhead/image'))
    bridge_file = os.path.join(tmp, 'bridge.yaml')
    with open(bridge_file, 'w') as fh:
        yaml.safe_dump([{'ros_topic_name': r, 'gz_topic_name': g, 'ros_type_name': rt, 'gz_type_name': gt,
                         'direction': 'GZ_TO_ROS'} for r, rt, gt, g in bridge], fh, sort_keys=False)

    gui = lc('gui') == 'true'
    actions = [] if not with_gazebo else [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('ros_gz_sim'), 'launch',
                                                       'gz_sim.launch.py')),
            launch_arguments={'gz_args': f" -r {'' if gui else '-s '}-v 1 {world}",
                              'on_exit_shutdown': 'true'}.items()),
        *physics_actions(world, lc('real_time_factor'), lc('out_dir')),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='mapscale_bridge',
             parameters=[dict(sim_time, config_file=bridge_file)], output='screen'),
        Node(package='langrobot_formation', executable='ultrasonic_sim_adapter', output='log',
             parameters=[dict(sim_time, robots=names, sensors=US_SENSORS, config_file=us_cfg)]),
    ]

    if pictures and with_gazebo:
        # a bridge of its own: pictures (2 MB each) in the common bridge would hold up the gyro and wheel messages next to them
        color_file = os.path.join(tmp, 'bridge_color.yaml')
        with open(color_file, 'w') as fh:
            yaml.safe_dump([{'ros_topic_name': t, 'gz_topic_name': t, 'ros_type_name': 'sensor_msgs/msg/Image', 'gz_type_name': 'gz.msgs.Image',
                             'direction': 'GZ_TO_ROS'} for ns in names for c in prof['color']['cameras']
                            for t in (f'/{ns}/color_{c}/image', f'/{ns}/color_{c}/depth_image')], fh)
        actions.append(Node(package='ros_gz_bridge', executable='parameter_bridge', name='picture_bridge', output='log',
                            parameters=[dict(sim_time, config_file=color_file)]))
    if pictures and mode in ('sim', 'robot'):
        actions.append(Node(package='langrobot_mapscale', executable='picture_recorder.py', name='picture_recorder', output='screen',
                            parameters=[dict(sim_time, robots=names if mode == 'sim' else [lc('robot')], out_dir=out_dir,
                                             cameras=list(prof['color']['cameras']),
                                             mounts=[float(m[k]) for m in prof['color']['cameras'].values() for k in ('x', 'y', 'z', 'yaw', 'up')],
                                             fov=float(prof['color']['fov']), step_m=float(lc('picture_step_m')),
                                             image=[int(v) for v in prof['color']['image']], camera_info=lens,
                                             turn_deg=float(lc('picture_turn_deg')), save_depth=picture_depth,
                                             save_rule=lc('picture_rule'), hold_s=float(lc('picture_hold_s')), sides=lc('picture_sides'), map_topic=map_topic)],
                            remappings=camera_remaps(f'/{lc("robot")}/color_{list(prof["color"]["cameras"])[0]}/', color=drivers.get('color_topic'),
                                                     color_depth=drivers.get('color_depth_topic'))))
    view_round = pictures and lc('view_round') == 'true'
    if view_round and mode in ('sim', 'station'):
        front = next(iter(prof['color']['cameras'].values()))
        actions.append(Node(package='langrobot_mapscale', executable='view_planner.py', name='view_planner', output='screen',
                            parameters=[dict(sim_time, out_dir=out_dir, map_topic=map_topic, sides=lc('picture_sides'),
                                             camera_yaws=[math.radians(m['yaw']) for m in prof['color']['cameras'].values()],
                                             camera_fovs=[float(prof['color']['fov'])] * len(prof['color']['cameras']),
                                             camera_z=float(front['z']), camera_up_deg=float(front['up']), image=[int(v) for v in prof['color']['image']],
                                             wall_height_m=float(lc('wall_height_m')), save_rule=lc('picture_rule'))]))

    # strategy sector_division: the rear group of the division (robots 6/7 in a 7-robot column) leaves backward at
    # t = 0 (owner 2026-12-20): their explorer's start-up drive is a reverse creep (boot_direction -1)
    # and robots 2-5 creep forward behind the leader at the same time (boot_follow): all move together
    rear, follow = set(), set()
    if lc('strategy') == 'sector_division' and n > 1:
        import sector_division
        groups = sector_division.Division(start, int(lc('formation_leader_slot')), names, lc('div_pair_right')).groups
        rear = set(groups[0]) if len(groups) > 1 else set()
        follow = set(names) - rear - {names[int(lc('formation_leader_slot'))]}
    own_floor = lc('strategy') == 'sector_division' and prof['kind'] == 'depth'
    joint = own_floor if lc('joint_tours') == 'auto' else lc('joint_tours') == 'true'
    quick = own_floor if lc('quick_goals') == 'auto' else lc('quick_goals') == 'true'
    spawns, spawners, stacks, fixed = [], [], [], []
    if mode == 'robot' and lc('robot') not in names:
        raise RuntimeError(f"mode:=robot needs robot:=<one of {', '.join(names)}>")
    for i, (ns, (x, y, yaw)) in enumerate(zip(names, start, strict=False)):
        if mode == 'station' or (mode == 'robot' and ns != lc('robot')):
            continue
        ctrl_file = controller_yaml(ns, base_ctrl, tmp, use_sim, odom_tf=not fuse_imu,
                                    imu_sensor='imu_sensor' if hardware or prof['kind'] != 'depth' else sim_imu_name(ns))
        hw = {k: lc(k) for k in ('serial_device', 'baud_rate', 'i2c_device') if hardware and lc(k)}
        urdf = xacro.process_file(
            os.path.join(desc, 'urdf', 'robot.xacro'),
            mappings={**hw, 'hardware': 'true' if hardware else 'false', 'namespace': ns, 'frame_prefix': f'{ns}/',
                      'enable_lidar': 'true' if prof['kind'] == 'lidar' else 'false',
                      'enable_camera': 'false', 'lidar_topic': f'/{ns}/scan',
                      'controllers_file': ctrl_file,
                      'ground_truth_pose': 'true', 'enable_ultrasonic': 'true'}).toxml()
        if not hardware:
            urdf = reduce_lidar(urdf) if prof['kind'] == 'lidar' else add_depth_camera(urdf, ns, prof, pictures)
        nav_file = os.path.join(tmp, f'{ns}_nav2.yaml')
        with open(nav_file, 'w') as fh:
            yaml.safe_dump(nav_params(base_nav, ns, lc('nav_allow_unknown') == 'true', map_topic, nav_speed,
                                      team_map, use_sim, all_round=float(prof['fov']) > 6.0, reverse=reverse), fh,
                           sort_keys=False)
        if with_gazebo or hardware:               # mode:=robot hardware:=false drives a robot that mode:=gazebo made
            actions.append(Node(package='robot_state_publisher', executable='robot_state_publisher', namespace=ns,
                                output='log', parameters=[dict(sim_time, robot_description=urdf,
                                                               frame_prefix=f'{ns}/')]))
        if hardware:
            actions += hardware_actions(ns, urdf, ctrl_file)
            if prof['kind'] == 'lidar' and lc('lidar_port'):
                actions.append(lidar_driver(ns, prof, lc('lidar_port')))
            if lc('ultrasonic_port'):          # without it (or another driver of /<ns>/ultrasonic/*) the supervisor keeps the robot stopped
                actions.append(Node(package='langrobot_mapscale', executable='ultrasonic_serial.py', name='ultrasonic_serial',
                                    namespace=ns, output='screen',
                                    parameters=[dict(usonic.node_params(us_sensors), port=lc('ultrasonic_port'), use_sim_time=False)]))
        if fuse_imu and mode != 'gazebo':
            if lc('odometry') == 'ekf':
                actions += odometry_filter(ns, ack, tmp, use_sim)
            else:
                actions += wheel_gyro(ns, prof, use_sim, lc('wall_heading') == 'true', lc('wall_place') == 'true', (x, y, yaw))
        if mode != 'gazebo':
            fixed.append(('map', f'{ns}/map', x, y, 0.0, yaw))
            if 'scan_frame' in prof:
                fixed.append(scan_frame(ns, prof))
        spawns.append(Node(package='ros_gz_sim', executable='create', output='screen',
                           arguments=['-name', ns, '-topic', f'/{ns}/robot_description', '-x', str(x),
                                      '-y', str(y), '-z', '0.05', '-Y', str(yaw)]))
        spawners.append(lambda ns=ns: Node(package='controller_manager', executable='spawner', output='screen',
                                           arguments=['joint_state_broadcaster', 'ackermann_controller',
                                                      *(['imu_broadcaster'] if fuse_imu else []),
                                                      '-c', f'/{ns}/controller_manager', '--controller-manager-timeout', '600']))
        who = dict(sim_time, robot_name=ns, n_robots=n)
        stacks.append([
            *([Node(package='langrobot_mapscale', executable='depth_scan.py', namespace=ns, name='depth_scan',
                    output='screen', parameters=[dict(
                        sim_time, scan_frame=f"{ns}/{prof.get('scan_frame', prof['link'])}", fov=float(prof['fov']), height=float(prof['height']),
                        pitch=-math.radians(float(prof.get('up', 0.0))),
                        min_pixels=int(prof.get('min_pixels', 1)), floor_slack_deg=float(prof.get('floor_slack_deg', 0.0)),
                        camera_info=lens, image=[int(v) for v in prof['image']], noise_seed=int(ns[5:]) if noisy else -1,
                        **{f'noise.{k}': v for k, v in prof.get('noise', {}).items()},
                        obstacle_height=[float(v) for v in prof['obstacle_height']],
                        range=[float(v) for v in prof['range']])], remappings=camera_remaps('', depth=drivers.get('depth_topic')))]
              if prof['kind'] == 'depth' else []),
            Node(package='ackermann_bringup', executable='twist_stamper.py', name='twist_stamper', namespace=ns,
                 output='log', remappings=[('cmd_vel_stamped', f'/{ns}/cmd_vel_guard_in' if guard_on else f'/{ns}/cmd_vel_nominal')],
                 parameters=[dict(sim_time, frame_id=f'{ns}/base_footprint')]),
            Node(package='langrobot_formation', executable='ultrasonic_safety', name='ultrasonic_safety',
                 namespace=ns, output='screen',
                 parameters=[dict(sim_time, robot_id=i + 1, robot_name=ns, require_safety_authority=False,
                                  required_scan_topic=f'/{ns}/scan', config_file=us_cfg)]),
            *([Node(package='langrobot_mapscale', executable='separation_guard.py', namespace=ns,
                    name='separation_guard', output='screen', parameters=[dict(who, out_dir=out_dir)])]
              if guard_on else []),
            Node(package='langrobot_mapscale', executable='team_awareness.py', namespace=ns,
                 name='team_awareness', output='screen',
                 parameters=[dict(who, spawn_pose=[x, y, yaw], nav_map=team_map, map_topic=map_topic,
                                  free_rays=prof['kind'] == 'depth', team_grid=team_map and float(prof['fov']) < 6.0)]),
            Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
                 namespace=ns, output='screen',
                 parameters=[slam_file,
                             dict(sim_time, mode='mapping', map_frame=f'{ns}/map', odom_frame=f'{ns}/odom',
                                  base_frame=f'{ns}/base_link', scan_topic=f"/{ns}/{'scan_filtered' if prof['kind'] == 'lidar' else 'scan_slam'}",
                                  map_update_interval=2.0, resolution=0.05)],
                 remappings=[('/map', f'/{ns}/map'), ('/map_metadata', f'/{ns}/map_metadata'),
                             ('/tf', '/tf'), ('/tf_static', '/tf_static')],
                 respawn=True, respawn_delay=2.0),      # slam_guard.py ends one that takes in no scan
            TimerAction(period=5.0 + (NAV_STAGGER_S * i if mode == 'sim' else 0.0),
                        actions=nav_stack(ns, nav_file, use_sim)),
            *([Node(package='langrobot_mapscale', executable='explorer.py', namespace=ns, name='mapping_explorer',
                    output='screen', parameters=[dict(who, **sensor, out_dir=out_dir, use_reservation=resv_on, map_topic=map_topic,
                                                 nav_map=team_map, run_out=float(prof['fov']) < 6.0, nav_reverse=reverse,
                                                 arrival_time=ARRIVAL_S if quick else SETTLE_S,
                                                 boot_mode=lc('boot_mode'), boot_direction=-1 if ns in rear else 1,
                                                 boot_follow=ns in follow,
                                                 boot_reverse_max_m=float(lc('measure_max_run_m')),
                                                 boot_reverse_timeout_s=float(lc('measure_timeout_s')),
                                                 boot_reverse_hold_s=float(lc('div_reverse_hold_s')),
                                                 boot_reverse_keep_clear_m=float(lc('div_rear_keep_clear_m')),
                                                 boot_turn_room_m=float(lc('div_turn_room_m')))])]
              if explore else []),
        ])

    cam = wcfg['overhead_camera']
    hfov = float(lc('video_camera_hfov'))      # EVAL ONLY: the overhead video camera; no runtime node reads it
    if not 0.1 <= hfov <= 2.8:
        raise ValueError(f'video_camera_hfov {hfov} rad outside 0.1-2.8 (a pinhole camera near pi degenerates)')
    if cam is not None and with_gazebo:
        actions.append(TimerAction(period=6.0, actions=[
            Node(package='ros_gz_sim', executable='create', output='log',
                 arguments=['-name', 'overhead_cam', '-string', CAMERA_SDF.format(hfov=hfov),
                            '-x', str(cam[0]), '-y', str(cam[1]), '-z', str(cam[2]),
                            '-R', '0', '-P', '1.5708', '-Y', '1.5708'])]))
    # robots come up one after another: two controller managers loading at once in one Gazebo fail
    if with_gazebo:
        actions.append(TimerAction(period=FIRST_ROBOT_S, actions=[spawns[0]]))
    taken_cost = float(own_floor) if lc('taken_cost') == 'auto' else float(lc('taken_cost'))
    alloc_params = {'joint_tours': joint, 'quick_goals': quick, 'claim_radius': float(lc('claim_radius')), 'gain_weight': float(lc('gain_weight')),
                    'gain_discount': lc('gain_discount') == 'true',
                    'release_stale_claims': lc('release_stale_claims') == 'true', 'stale_ticks': int(lc('stale_ticks')),
                    'abort_blacklists_frontier': lc('abort_blacklists_frontier') == 'true',
                    'blacklist_expiry_s': float(lc('blacklist_expiry_s')),
                    'sensor_range': sensor_range, 'sensor_fov': float(prof['fov']),
                    'strategy': lc('strategy'), 'sector_done': lc('sector_done'), 'view_round': view_round, 'view_time_s': float(lc('view_time_s')),
                    'view_near_m': float(lc('view_near_m')), 'view_slow_s': float(lc('view_slow_s')), 'view_per_m': float(lc('view_per_m')),
                    'view_taken_cost': float(lc('view_taken_cost')), 'taken_cost': taken_cost,
                    'sector_done_ticks': int(lc('sector_done_ticks')),
                    'div_done_unknown_frac': float(lc('div_done_unknown_frac')),
                    'div_stall_ticks': int(lc('div_stall_ticks')), 'div_make_way_m': float(lc('div_make_way_m')),
                    'div_max_helpers': int(lc('div_max_helpers')), 'div_share_min_m2': float(lc('div_share_min_m2')),
                    'div_done_stalled_unknown_m2': float(lc('div_done_stalled_unknown_m2')),
                    'div_goal_in_region': lc('div_goal_in_region').lower() == 'true',
                    'div_goal_region_margin_m': float(lc('div_goal_region_margin_m')),
                    'nav_reverse': reverse, 'curve_radius_m': PLANNER_TURN_RADIUS_M if float(prof['fov']) < 6.0 else 0.0,
                    'div_visit_tries': int(lc('div_visit_tries')), 'div_min_hop_m': float(lc('div_min_hop_m')),
                    'div_goal_strict': lc('div_goal_strict').lower() == 'true',
                    'div_help_mode': lc('div_help_mode'),
                    'div_done_after_stalls': int(lc('div_done_after_stalls')),
                    'div_done_rule': lc('div_done_rule'),
                    'div_inside_view_m': float(lc('div_inside_view_m')),
                    'sector_bias_m': float(lc('sector_bias_m')), 'sector_fade_s': float(lc('sector_fade_s'))}
    merger = Node(package='langrobot_mapscale', executable='merger.py', name='map_merger', output='screen',
                  parameters=[dict(sim_time, n_robots=n, start_poses=layouts.flat(start), out_dir=out_dir,
                                   planning_map=planning, no_return_range=sensor_range * 0.9,
                                   no_return_free=prof['kind'] == 'depth' and plan_params['clear_no_return'],
                                   diagnostic_fixed_canvas=diag_canvas, **plan_params)])
    team = [merger]
    if explore:   # explorer:=false (eval/drive_through.sh): robots, SLAM, Nav2, safety and the merger only
        team = [Node(package='langrobot_mapscale', executable='allocator.py', name='frontier_allocator',
                     output='screen', parameters=[dict(sim_time, n_robots=n, out_dir=out_dir, planning_map=planning,
                                                       **alloc_params)]),
                merger,
                Node(package='langrobot_mapscale', executable='coordinator.py', name='team_coordinator',
                     output='screen', parameters=[dict(sim_time, n_robots=n, out_dir=out_dir,
                                                       time_limit=float(lc('time_limit')), stop_rule=lc('stop_rule'),
                                                       completion_ticks=int(lc('completion_ticks')),
                                                       start_timeout_s=float(lc('start_timeout_s')))])]
    if explore and lc('strategy') in ('sector', 'sector_bias'):
        # the robot in the formation's leader slot divides the plane into sectors and publishes /team/sectors
        # (sector: hard sectors; sector_bias: the same plan as a fading cost term in the allocator)
        team.append(Node(package='langrobot_mapscale', executable='sector_leader.py', name='sector_leader',
                         namespace=names[int(lc('formation_leader_slot'))], output='screen',
                         parameters=[dict(sim_time, n_robots=n, start_poses=layouts.flat(start),
                                          formation_leader_slot=int(lc('formation_leader_slot')))]))
    if explore and lc('strategy') == 'bands':
        # the robot in the formation's leader slot divides the plane into bands while the column advances and
        # publishes /team/bands (langrobot_mapscale.bands; UNVERIFIED IN GAZEBO)
        team.append(Node(package='langrobot_mapscale', executable='band_leader.py', name='band_leader',
                         namespace=names[int(lc('formation_leader_slot'))], output='screen',
                         parameters=[dict(sim_time, n_robots=n, start_poses=layouts.flat(start), out_dir=out_dir,
                                          formation_leader_slot=int(lc('formation_leader_slot')),
                                          planning_map=planning, band_step_m=float(lc('band_step_m')),
                                          band_min_advance_m=float(lc('band_min_advance_m')),
                                          band_advance_timeout_s=float(lc('band_advance_timeout_s')),
                                          band_pair_right=lc('band_pair_right'),
                                          band_train_gap_m=float(lc('band_train_gap_m')))]))
    if explore and lc('strategy') == 'sector_division':
        # the robot in the formation's leader slot measures the hall and divides it (division_leader.py,
        # langrobot_mapscale.sector_division; UNVERIFIED IN GAZEBO); every robot reports its free extents
        # (free_extent.py -> /team/free_extent)
        slot = int(lc('formation_leader_slot'))
        team.append(Node(package='langrobot_mapscale', executable='division_leader.py', name='division_leader',
                         namespace=names[slot], output='screen',
                         parameters=[dict(sim_time, n_robots=n, start_poses=layouts.flat(start), out_dir=out_dir,
                                          formation_leader_slot=slot, div_pair_right=lc('div_pair_right'), div_direction=lc('div_direction'),
                                          div_rear_report_timeout_s=float(lc('div_rear_report_timeout_s')),
                                          div_max_redivisions=int(lc('div_max_redivisions')),
                                          div_redivide_min_change_m=float(lc('div_redivide_min_change_m')),
                                          sensor_range=sensor_range,
                                          div_lateral_report_max_m=min(float(lc('div_lateral_report_max_m')),
                                                                       sensor_range - 0.5),
                                          measure_timeout_s=float(lc('measure_timeout_s')),
                                          measure_max_run_m=float(lc('measure_max_run_m')),
                                          measure_max_step_m=min(float(lc('measure_max_step_m')), sensor_range),
                                          measure_min_step_m=float(lc('measure_min_step_m')),
                                          measure_goal_margin_m=float(lc('measure_goal_margin_m')),
                                          div_follow_clear_m=float(lc('div_follow_clear_m')),
                                          div_depart_timeout_s=float(lc('div_depart_timeout_s')))]))
        for ns in names:
            team.append(Node(package='langrobot_mapscale', executable='free_extent.py', name='free_extent',
                             namespace=ns, output='log',
                             parameters=[dict(sim_time, **sensor, robot_name=ns, start_poses=layouts.flat(start),
                                              formation_leader_slot=slot, rate_hz=float(lc('extent_rate_hz')))]))
    if lc('video_bag'):
        team += video_actions(lc('video_bag'), names)
    if resv_on:
        team.append(Node(package='langrobot_mapscale', executable='reservation.py', name='route_reservation',
                         output='screen', parameters=[dict(sim_time, out_dir=out_dir,
                                                           v_res=interrobot.V_RES_SHARE * nav_speed)]))
    if fixed:
        here = {'sim': names, 'robot': [lc('robot')]}.get(mode, [])
        actions.append(static_frames(fixed, sim_time, here if explore else [], out_dir))
    if mode == 'station':
        return actions + team
    if mode == 'robot':
        if not hardware:
            return actions + stacks[0]
        handlers, spawner = start_controllers(spawners[0], stacks[0])
        return actions + [spawner] + handlers
    if mode == 'gazebo':
        team = []
    else:
        for stack in stacks:
            team += stack
    for i in range(n):
        nxt = [spawns[i + 1]] if i + 1 < n else [TimerAction(period=2.0, actions=team)]
        handlers, spawner = start_controllers(spawners[i], nxt)
        actions += [RegisterEventHandler(OnProcessExit(target_action=spawns[i], on_exit=[spawner])), *handlers]
    if lc('rviz') == 'true':
        actions.append(Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
                            arguments=['-d', lc('rviz_config') or (
                                rviz_for_world(share, wcfg['score_box'], tmp) if wcfg['score_box'] else
                                os.path.join(share, 'rviz', 'overlap.rviz'))],
                            parameters=[sim_time]))
    return actions


def world_physics(sdf_text):
    """(world name, max_step_size) of an SDF world."""
    import xml.etree.ElementTree as ET
    world = ET.fromstring(sdf_text).find('world')
    step = world.find('physics/max_step_size')
    return world.get('name'), float(step.text) if step is not None else 0.001


def physics_actions(world_file, rtf, out_dir):
    """Set Gazebo's real-time factor after start-up (retry until the world's service answers); the reply goes to
    <out_dir>/physics.txt as evidence. [] when rtf is ''."""
    if not rtf:
        return []
    name, step = world_physics(open(world_file).read())
    req = f'max_step_size: {step}, real_time_factor: {float(rtf)}'
    log = os.path.join(os.path.expanduser(out_dir), 'physics.txt')
    cmd = (f'for i in $(seq 1 120); do r=$(ign service -s /world/{name}/set_physics --reqtype ignition.msgs.Physics '
           f'--reptype ignition.msgs.Boolean --timeout 3000 --req "{req}" 2>&1); '
           f'case "$r" in *true*) echo "$(date -Is) set_physics {req}: $r" >> {log}; exit 0;; esac; sleep 1; done; '
           f'echo "$(date -Is) set_physics FAILED {req}: $r" >> {log}; exit 1')
    return [ExecuteProcess(cmd=['bash', '-c', cmd], name='set_physics', output='log')]


VIDEO_TOPICS = ['/clock', '/video/overhead/compressed', '/video/map', '/video/robots', '/team/sectors',
                '/team/sector_markers', '/team/sectors_active', '/team/claim_markers', '/team/frontier_markers',
                '/team/bands', '/team/band_markers', '/team/division', '/team/division_markers',
                '/team/division_active']


def video_actions(bag_dir, names):
    """EVAL ONLY (launch argument video_bag): eval/video_feed.py and a zstd-compressed rosbag of the topics the
    replayed sector video needs (RViz replay + overhead camera); no TF, no scans, no full-rate maps."""
    topics = VIDEO_TOPICS + [f'/{n}/plan' for n in names]
    return [Node(package='langrobot_mapscale', executable='video_feed.py', name='video_feed', output='log',
                 parameters=[{'use_sim_time': True, 'n_robots': len(names)}]),
            ExecuteProcess(cmd=['ros2', 'bag', 'record', '-o', os.path.expanduser(bag_dir), '--compression-mode', 'file',
                                '--compression-format', 'zstd', '--use-sim-time', *topics],
                           name='video_bag', output='log', sigterm_timeout='20')]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='sim',
                              description='sim: everything on this computer in Gazebo (default). Physical robots: '
                                          'mode:=robot robot:=robotK on every robot and mode:=station on one computer. '
                                          'gazebo: only the simulator and its robots (to try robot / station against it)'),
        DeclareLaunchArgument('robot', default_value='', description='mode:=robot: which robot this computer is'),
        DeclareLaunchArgument('hardware', default_value='true',
                              description='mode:=robot: start ros2_control with ackermann_hardware, the odometry filter '
                                          'and the LiDAR driver; false: they come from elsewhere (mode:=gazebo)'),
        DeclareLaunchArgument('use_sim_time', default_value='auto', description='auto: true with Gazebo, else false'),
        DeclareLaunchArgument('serial_device', default_value='', description="hardware: '' = robot.xacro default"),
        DeclareLaunchArgument('baud_rate', default_value='', description="hardware: '' = robot.xacro default"),
        DeclareLaunchArgument('i2c_device', default_value='', description="hardware: '' = robot.xacro default"),
        DeclareLaunchArgument('ultrasonic_port', default_value='',
                              description='mode robot with hardware: serial port of the ultrasonic board (langrobot_mapscale/usonic.py '
                                          'has its protocol), e.g. /dev/ttyUSB1; empty = no driver is started here'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0',
                              description="hardware with sensor:=lidar: sllidar_ros2 port; '' = started elsewhere"),
        DeclareLaunchArgument('n', default_value='1', description='number of robots (at most the poses of the layout)'),
        DeclareLaunchArgument('world', default_value='factory',
                              description='name in config/worlds.yaml, or path of <name>.sdf'),
        DeclareLaunchArgument('layout', default_value='row_default',
                              description='config/start_layouts.yaml, or formation:<name>[:<spacing>]@<x>,<y>,<yaw deg>: '
                                          'any formation of the langrobot_formation catalogue, or scatter'),
        DeclareLaunchArgument('sensor', default_value='lidar',
                              description='exploration sensor, a profile of config/sensors.yaml: lidar | rgbd | rgbd_mast | d455_mast'),
        DeclareLaunchArgument('pictures', default_value='false',
                              description='save colour pictures with the camera positions to <out_dir>/pictures (sensor:=rgbd); see docs/features/pictures.md'),
        DeclareLaunchArgument('view_round', default_value='true',
                              description='pictures:=true: robots with nothing left to explore photograph what was not seen from enough sides'),
        DeclareLaunchArgument('view_time_s', default_value='900.0', description='[s] at most this long after the last frontier; PROVISIONAL'),
        DeclareLaunchArgument('view_near_m', default_value='0.0',
                              description='[m] a robot that still explores first photographs what waits this near (try 4), so that it need not come back; '
                                          '0 = only after the exploration. Off: it cost time in the warehouse (offline, 2026-12-24)'),
        DeclareLaunchArgument('picture_depth', default_value='auto',
                              description='auto | true | false: also save the depth of every picture. auto: in the simulation. true on a robot: the camera '
                                          'must publish depth aligned to the colour picture on /<robot>/color_<camera>/depth_image'),
        DeclareLaunchArgument('camera_info', default_value='auto',
                              description='auto | true | false: use the lens data the camera publishes (CameraInfo). auto: on a physical robot'),
        DeclareLaunchArgument('depth_topic', default_value='',
                              description='mode robot: depth picture of the camera driver, e.g. /camera/camera/depth/image_rect_raw; its lens data are taken '
                                          "from camera_info beside it. '' = /<robot>/depth and /<robot>/camera_info"),
        DeclareLaunchArgument('color_topic', default_value='',
                              description="mode robot, pictures:=true: colour picture of the driver; '' = /<robot>/color_<camera>/image"),
        DeclareLaunchArgument('color_depth_topic', default_value='',
                              description="mode robot, picture_depth:=true: depth aligned to the colour picture; '' = /<robot>/color_<camera>/depth_image"),
        DeclareLaunchArgument('camera_noise', default_value='false',
                              description='simulation: the depth camera makes the errors of a real one (config/sensors.yaml, noise)'),
        DeclareLaunchArgument('picture_rule', default_value='all', choices=['needed', 'all'],
                              description='pictures:=true: all = every picture after picture_step_m or picture_turn_deg is kept on the robot and counts: '
                                          'no trip to what it shows; the few that are enough are chosen after the drive (langrobot_depth3d/choose.py). '
                                          'needed = the robot decides on the spot, as from 2026-12-24 to 2026-12-26'),
        DeclareLaunchArgument('picture_sides', default_value='one_side', choices=['one_side', 'three_sides'],
                              description='what a surface needs: one_side = 2 pictures from anywhere and one of every square of open floor, for a depth '
                                          'camera or a network that looks at one picture; three_sides = 3 pictures 25 deg apart, for methods that compare '
                                          'pictures (views.RULES)'),
        DeclareLaunchArgument('joint_tours', default_value='auto', choices=['auto', 'true', 'false'],
                              description='goals from one plan for the whole team, a tour per robot, driving ones included (tours.py); auto = with strategy '
                                          'sector_division and a camera'),
        DeclareLaunchArgument('quick_goals', default_value='auto', choices=['auto', 'true', 'false'],
                              description='a robot asks for its next goal 1 s after an arrival, not 3 s: what it sees from there is left out until the map '
                                          'shows it; auto = with strategy sector_division and a camera'),
        DeclareLaunchArgument('taken_cost', default_value='auto',
                              description='a metre over floor that only teammates drove over counts so much more on the way to a frontier; auto = 1 with '
                                          'strategy sector_division and a camera, else 0: the campaigns with LiDAR stay as they were'),
        DeclareLaunchArgument('view_taken_cost', default_value='1.0',
                              description='picture round: a metre over floor that only teammates drove over counts so much more; 0 = every way is alike'),
        DeclareLaunchArgument('view_per_m', default_value='0.75',
                              description='picture round: facets (0.25 m of surface or a square of floor) per metre of way that a place must bring'),
        DeclareLaunchArgument('view_slow_s', default_value='30.0',
                              description='[s] nothing left to explore and less than 1 % more finished surfaces in that time: the mission ends'),
        DeclareLaunchArgument('wall_height_m', default_value='5.0',
                              description='[m] picture round: the outer walls are photographed up to this height, from as far away as the camera needs for it '
                                          '(views.Tops; D455: 4.5 to 6 m); 0 = no matter how high'),
        DeclareLaunchArgument('picture_hold_s', default_value='2.0',
                              description='[s] picture_rule needed: a picture waits at most so long for a better one (views.BestView); 0 = saved at once'),
        DeclareLaunchArgument('picture_step_m', default_value='0.3', description='[m] a picture after this much driving ...'),
        DeclareLaunchArgument('picture_turn_deg', default_value='15.0', description='[deg] ... or turning, whichever comes first'),
        DeclareLaunchArgument('nav_reverse', default_value='auto',
                              description='auto | true | false: the planner may drive backward; auto = robots with a camera'),
        DeclareLaunchArgument('seed', default_value='0', description='drives every random choice (start jitter)'),
        DeclareLaunchArgument('start_jitter_xy', default_value='0.0', description='[m] uniform +-, seeded; 0 = none'),
        DeclareLaunchArgument('start_jitter_yaw', default_value='0.0', description='[rad] uniform +-, seeded'),
        DeclareLaunchArgument('stop_rule', default_value='plateau', description='plateau | completion'),
        DeclareLaunchArgument('completion_ticks', default_value='30',
                              description='[1 Hz ticks] stop_rule completion: no assignable frontier, nobody driving'),
        DeclareLaunchArgument('gui', default_value='false', description='Gazebo GUI (off for every measured run)'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('separation_guard', default_value='true', description='inter-robot safety term'),
        DeclareLaunchArgument('reservation', default_value='true', description='route reservation layer'),
        DeclareLaunchArgument('rviz_config', default_value='', description='empty: rviz/overlap.rviz'),
        # frontier allocation (defaults = the 1/2/7 campaign; alloc.py, scripts/allocator.py)
        DeclareLaunchArgument('claim_radius', default_value='3.0', description='[m] alloc.CLAIM_RADIUS'),
        DeclareLaunchArgument('gain_weight', default_value='0.1', description='[m per m^2] alloc.GAIN_WEIGHT'),
        DeclareLaunchArgument('gain_discount', default_value='false',
                              description='rank with gain minus what other active claims will reveal'),
        DeclareLaunchArgument('slam_profile', default_value='',
                              description='empty = ackermann_bringup slam.yaml as is; light = config/slam_light.yaml '
                                          'overrides (fewer TF publications and scan matches, for n=7)'),
        DeclareLaunchArgument('odometry', default_value='wheel_gyro', choices=['wheel_gyro', 'ekf'],
                              description='robots without scan matching and physical robots: wheel_gyro (ADR 0004) or ekf = robot_localization '
                                          'as until 2026-12-22 (position lags 0.3 s, up to 0.26 m wrong with the heading)'),
        DeclareLaunchArgument('wall_place', default_value='true', choices=['true', 'false'],
                              description='robots with a depth camera: the distance to walls seen before, by any robot, corrects the place (wallplace.py)'),
        DeclareLaunchArgument('wall_heading', default_value='true', choices=['true', 'false'],
                              description='depth camera with odometry:=wheel_gyro: correct the heading with the walls in view, which stand at '
                                          'right angles in a hall (wallheading.py, ADR 0004); false where they do not'),
        DeclareLaunchArgument('video_camera_hfov', default_value='1.0',
                              description='EVAL ONLY: [rad] horizontal field of view of the overhead video camera '
                                          '(1.0 = unchanged). The depot camera sits at 8 m under the roof: 1.0 shows '
                                          'about 9 m of the ~40 m hall; 2.4 shows ~41 x 27 m (wide-angle stretch at '
                                          'the edges)'),
        DeclareLaunchArgument('video_bag', default_value='',
                              description='EVAL ONLY: directory of a rosbag for the replayed video (eval/make_video.sh)'),
        DeclareLaunchArgument('strategy', default_value='coop',
                              description='coop (greedy team allocation) | sector (frontiers only in the robot\'s '
                                          'angular sector around the start formation, langrobot_mapscale.sectors) | '
                                          'sector_bias (the same sectors as a cost penalty that fades to coop, '
                                          'langrobot_mapscale.sector_bias; UNVERIFIED IN GAZEBO) | bands (the leader '
                                          'divides the plane into bands while the column advances, '
                                          'langrobot_mapscale.bands, band_leader.py; UNVERIFIED IN GAZEBO) | '
                                          'sector_division (formation-anchored division after measuring the hall, '
                                          'langrobot_mapscale.sector_division, division_leader.py, free_extent.py; '
                                          'UNVERIFIED IN GAZEBO)'),
        DeclareLaunchArgument('start_timeout_s', default_value='60.0',
                              description='[s] > 0: start without robots that are not ready this long after the first '
                                          'ready one (physical robots); 0 = wait for all'),
        DeclareLaunchArgument('nav_team_map', default_value='auto',
                              description='true: the planner sees every teammate at its present place (/<robot>/map_nav) and '
                                          'keeps 0.9 m from parked ones, and plans curves the robot can drive; auto: only with strategy sector_division'),
        DeclareLaunchArgument('nav_speed', default_value='0.3',
                              description='[m/s] RPP desired_linear_vel of every robot (default 0.3 = the campaign '
                                          'value); at most NAV_SPEED_LIMIT 0.5 (wheel limit, base.xacro:36)'),
        DeclareLaunchArgument('div_direction', default_value='vertical', choices=['auto', 'vertical', 'horizontal'],
                              description='strategy sector_division: how the leader cuts the hall. vertical: bands across its way; '
                                          'horizontal: lanes along its way; auto: it takes the one it estimates to be faster'),
        DeclareLaunchArgument('div_pair_right', default_value='higher',
                              description='strategy sector_division: which robot of a pair takes the right side'),
        DeclareLaunchArgument('div_rear_report_timeout_s', default_value='90.0',
                              description='strategy sector_division: [sim s] after the start the re-division goes '
                                          'ahead without the rear reports (back band stays open); PROVISIONAL'),
        DeclareLaunchArgument('div_max_redivisions', default_value='1',
                              description='strategy sector_division: re-divisions after the provisional one'),
        DeclareLaunchArgument('div_redivide_min_change_m', default_value='1.0',
                              description='strategy sector_division: [m] a later re-division only if an end or the '
                                          'split moved this much; PROVISIONAL'),
        DeclareLaunchArgument('div_lateral_report_max_m', default_value='11.5',
                              description='strategy sector_division: [m] lateral readings at or beyond this are not '
                                          'walls (LiDAR max range 12 m - 0.5); PROVISIONAL'),
        DeclareLaunchArgument('measure_timeout_s', default_value='150.0',
                              description='strategy sector_division: [sim s] a measurement run ends (lower bound); '
                                          'r3c: 25 s for the leader\'s first 7.8 m step, so seeing a wall 22 m '
                                          'ahead takes ~70-100 s; PROVISIONAL'),
        DeclareLaunchArgument('measure_max_run_m', default_value='30.0',
                              description='strategy sector_division: [m] longest measurement run; PROVISIONAL'),
        DeclareLaunchArgument('measure_max_step_m', default_value='12.0',
                              description='strategy sector_division: [m] longest measurement goal; PROVISIONAL 12 '
                                          '(owner 2026-12-21 evening, finish sooner: with 8 the leader stopped '
                                          'at 9.8 m, 12.1 m from the wall, out of LiDAR range; division at 74 s). '
                                          'Was 8.0'),
        DeclareLaunchArgument('measure_min_step_m', default_value='1.0',
                              description='strategy sector_division: [m] shorter step = free space ends'),
        DeclareLaunchArgument('measure_goal_margin_m', default_value='1.0',
                              description='strategy sector_division: [m] goal kept short of the wall (inflation 0.8 '
                                          '+ 0.2); PROVISIONAL'),
        DeclareLaunchArgument('div_follow_clear_m', default_value='3.0',
                              description='strategy sector_division: [m] robots 2-5 leave the column when the robot '
                                          'in front is this far ahead (= band_train_gap_m); PROVISIONAL'),
        DeclareLaunchArgument('div_rear_keep_clear_m', default_value='1.5',
                              description='strategy sector_division: [m] the rear robots stop reversing with at '
                                          'least this much free behind them (wall or teammate), so nobody is boxed '
                                          'in (night run 2026-12-21: robot7 0.43 m from the wall, nudge needs '
                                          '0.7 m); PROVISIONAL'),
        DeclareLaunchArgument('div_turn_room_m', default_value='1.2',
                              description='strategy sector_division: [m] the robots that start forward stop with this '
                                          'much free in front of a wall or rack, so that a car can turn away from it '
                                          '(0.8 m turning radius, see logic.TURN_ROOM_M); behind a teammate they stop later'),
        DeclareLaunchArgument('div_depart_timeout_s', default_value='150.0',
                              description='strategy sector_division: [sim s] safety net: robots 2-5 follow the '
                                          'leader until it divides, at the latest until then (= measure_timeout_s); '
                                          'PROVISIONAL'),
        DeclareLaunchArgument('div_reverse_hold_s', default_value='3.0',
                              description='strategy sector_division: [sim s] the rear robots\' reverse start ends '
                                          'after this long without room behind; PROVISIONAL'),
        DeclareLaunchArgument('div_stall_ticks', default_value='30',
                              description='strategy sector_division: [allocator ticks] a region with no reachable '
                                          'frontier that is not DONE releases its robots and takes none for this '
                                          'long, then opens again (= 3 x sector_done_ticks); PROVISIONAL'),
        DeclareLaunchArgument('div_max_helpers', default_value='2',
                              description='strategy sector_division: robots that may help in one region besides its '
                                          'owner; a second helper only when no region is free (1 = one helper per '
                                          'region, the rule before 2026-12-21); PROVISIONAL'),
        DeclareLaunchArgument('div_share_min_m2', default_value='10.0',
                              description='strategy sector_division: [m2] a second helper goes only where unknown '
                                          'area / (robots there + 1) is at least this; PROVISIONAL'),
        DeclareLaunchArgument('div_goal_in_region', default_value='true',
                              description='strategy sector_division: a goal must stand inside the robot\'s region '
                                          '(div_goal_region_margin_m inside its borders); only if no spot there sees '
                                          'the frontier may it stand outside (logged goal_outside_region). false = '
                                          'the rule before 2026-12-21'),
        DeclareLaunchArgument('div_goal_region_margin_m', default_value='0.5',
                              description='strategy sector_division: [m] how far inside its region a goal or a '
                                          'visit goal must be; PROVISIONAL'),
        DeclareLaunchArgument('div_min_hop_m', default_value='4.0',
                              description='sector_division: [m] preferred shortest drive per goal; 0 = nearest spot'),
        DeclareLaunchArgument('div_visit_tries', default_value='2',
                              description='strategy sector_division: visit orders per region (an unvisited region '
                                          'with nothing left to explore gets a robot sent inside it); 0 = off; '
                                          'PROVISIONAL'),
        DeclareLaunchArgument('div_goal_strict', default_value='true',
                              description='strategy sector_division, with div_goal_in_region: a frontier that no spot '
                                          'inside the robot\'s region can see is not its goal (never stand outside); '
                                          'false = such a goal may stand outside (logged)'),
        DeclareLaunchArgument('div_help_mode', default_value='share',
                              description='strategy sector_division: share (owner 2026-12-22) = every finished robot may help in '
                                          'other regions and cleans up closed ones; leader (the rule before) = it stays in its '
                                          'region, one helper (the finished robot nearest the leader) helps the leader\'s job'),
        DeclareLaunchArgument('div_done_rule', default_value='frontiers',
                              description='strategy sector_division: frontiers = a region is DONE when no frontier is '
                                          'left inside it (fully scanned); unknown_frac = the rule before'),
        DeclareLaunchArgument('div_inside_view_m', default_value='11.0',
                              description='strategy sector_division: [m] a goal spot inside the robot\'s region may '
                                          'be this far from its frontier when none closer sees it; PROVISIONAL'),
        DeclareLaunchArgument('div_done_after_stalls', default_value='2',
                              description='strategy sector_division: a visited region that stalls this many times is '
                                          'DONE (nothing reachable from inside); 0 = off; PROVISIONAL'),
        DeclareLaunchArgument('div_done_stalled_unknown_m2', default_value='0.0',
                              description='strategy sector_division: [m2] a region with no reachable frontier '
                                          '(after start-up, sector_done_ticks) is also DONE when less than this '
                                          'unknown area is left in its box, visited or not (owner option (b), '
                                          '2026-12-21); 0 = off, the DONE rule unchanged'),
        DeclareLaunchArgument('div_make_way_m', default_value='3.0',
                              description='strategy sector_division: [m] a parked robot blocking a teammate\'s route '
                                          'moves this far ahead and aside (= div_follow_clear_m); PROVISIONAL'),
        DeclareLaunchArgument('div_done_unknown_frac', default_value='0.20',
                              description='strategy sector_division: a region is DONE only below this unknown share '
                                          'of its measured box (and after a visit, after start-up); PROVISIONAL'),
        DeclareLaunchArgument('extent_rate_hz', default_value='1.0',
                              description='strategy sector_division: [Hz] /team/free_extent per robot; PROVISIONAL'),
        DeclareLaunchArgument('band_step_m', default_value='8.0',
                              description='strategy bands: [m] leader advance per step, clipped to the free centre '
                                          'line (bands.DEFAULT_STEP_M = the allocator view_distance; owner, not '
                                          'tuned)'),
        DeclareLaunchArgument('band_min_advance_m', default_value='1.0',
                              description='strategy bands: [m] an advance shorter than this = blocked leader: the '
                                          'groups left are peeled at once (bands.DEFAULT_MIN_ADVANCE_M, owner)'),
        DeclareLaunchArgument('band_advance_timeout_s', default_value='60.0',
                              description='strategy bands: [sim s] an advance ends after this long without leader '
                                          'progress (bands.DEFAULT_ADVANCE_TIMEOUT_S, owner)'),
        DeclareLaunchArgument('band_pair_right', default_value='higher',
                              description='strategy bands: which robot of a pair takes the right half (v < 0): '
                                          'higher | lower numbered'),
        DeclareLaunchArgument('band_train_gap_m', default_value='3.0',
                              description='strategy bands: [m] convoy train spacing; a follower leaves when the robot '
                                          'ahead drives and is this far ahead (bands.DEFAULT_TRAIN_GAP_M, from the '
                                          'route reservation: 8 s * 0.25 m/s + 0.9 m = 2.9 m)'),
        DeclareLaunchArgument('sector_bias_m', default_value='20.0',
                              description='strategy sector_bias: [m of path cost] at the team start for a frontier '
                                          'straight opposite the robot\'s sector (sector_bias.DEFAULT_BIAS_M, planned)'),
        DeclareLaunchArgument('sector_fade_s', default_value='120.0',
                              description='strategy sector_bias: [sim s] after the team start until the penalty is 0 '
                                          '(sector_bias.DEFAULT_FADE_S, planned)'),
        DeclareLaunchArgument('sector_done', default_value='help',
                              description='strategy sector: help = a robot whose sector is done moves to the nearest '
                                          'unfinished sector; stop = it stays idle'),
        DeclareLaunchArgument('sector_done_ticks', default_value='10',
                              description='allocator ticks (1 per sim s) without a reachable frontier before a sector '
                                          'is done'),
        DeclareLaunchArgument('formation_leader_slot', default_value='0',
                              description='index in the start layout of the formation leader (catalogue slot 0)'),
        DeclareLaunchArgument('real_time_factor', default_value='',
                              description="Gazebo real-time factor set through /world/<name>/set_physics once the "
                                          "world runs (the world file is not changed); '' = the world file's value. "
                                          "Simulator pacing only: every node and metric runs on sim time"),
        DeclareLaunchArgument('boot_mode', default_value='fixed_2m',
                              description='fixed_2m | scan_limited: start-up / nudge drive only as far as the scan '
                                          'shows free (minus a stopping margin), skipped under 0.5 m'),
        DeclareLaunchArgument('blacklist_expiry_s', default_value='0.0',
                              description='[sim s] > 0: a failed goal area is forgotten this long after the failure'),
        DeclareLaunchArgument('abort_blacklists_frontier', default_value='false',
                              description='after a Nav2 abort, that frontier is not offered to that robot until it succeeds'),
        DeclareLaunchArgument('release_stale_claims', default_value='false',
                              description='cancel a claim whose gain stays below MIN_GAIN_M2 (no black-list)'),
        DeclareLaunchArgument('stale_ticks', default_value='3', description='[1 Hz ticks] hysteresis of the release'),
        DeclareLaunchArgument('time_limit', default_value='1200.0', description='[sim s] after the team start'),
        DeclareLaunchArgument('explorer', default_value='true',
                              description='false: no explorer, allocator, coordinator (eval/drive_through.sh)'),
        DeclareLaunchArgument('diagnostic_fixed_canvas', default_value='',
                              description='DIAGNOSTIC ONLY: x0,y0,width_cells,height_cells; empty = growing canvas'),
        DeclareLaunchArgument('clear_no_return', default_value='false',
                              description='/map_planning: free along +inf (no-return) rays to 10 m (simulation assumption)'),
        DeclareLaunchArgument('planning_map', default_value='false',
                              description='gap-filled /map_planning for Nav2, explorer, allocator reachability'),
        DeclareLaunchArgument('nav_allow_unknown', default_value='false',
                              description='Smac planner may plan through unknown cells (diagnosis; campaign: false)'),
        DeclareLaunchArgument('out_dir', default_value='~/.ros/langrobot_mapscale'),
        OpaqueFunction(function=setup),
    ])
