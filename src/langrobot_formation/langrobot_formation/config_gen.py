"""Generate per-robot / leader-only parameter files FROM the existing ackermann_robot configs.

The upstream configs (controllers.yaml, slam.yaml, nav2_amcl.yaml) are single-robot and
un-namespaced. Rather than copying and forking them, we load them at launch time and
rewrite only what multi-robot operation requires (node names / frame ids / topics).
"""
import copy
import os

import yaml


def _load(path):
    with open(path) as f:
        return yaml.safe_load(f)


def _dump(data, path):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'w') as f:
        yaml.safe_dump(data, f, default_flow_style=False)
    return path


def make_controllers_yaml(controllers_yaml, sim_overrides_yaml, robot_name, out_path):
    """Namespaced ros2_control parameters for one simulated robot.

    - keys become fully qualified (/<robot>/controller_manager, /<robot>/ackermann_controller)
      because a plain key would only match a node in the root namespace;
    - the IMU broadcaster is dropped (the simulated robot has no IMU sensor);
    - frame ids get the robot prefix, odom TF is enabled (as in gz_control_sim_time.yaml).
    """
    base, over = _load(controllers_yaml), _load(sim_overrides_yaml)
    cm = copy.deepcopy(base['controller_manager']['ros__parameters'])
    cm.pop('imu_broadcaster', None)
    cm.update(over['controller_manager']['ros__parameters'])
    ac = copy.deepcopy(base['ackermann_controller']['ros__parameters'])
    ac.update(over['ackermann_controller']['ros__parameters'])
    ac['use_sim_time'] = True
    ac['base_frame_id'] = f'{robot_name}/base_footprint'
    ac['odom_frame_id'] = f'{robot_name}/odom'
    out = {f'/{robot_name}/controller_manager': {'ros__parameters': cm},
           f'/{robot_name}/ackermann_controller': {'ros__parameters': ac}}
    return _dump(out, out_path)


def make_slam_yaml(slam_yaml, robot_name, out_path):
    """slam_toolbox parameters bound to the leader's frames and scan topic."""
    d = _load(slam_yaml)
    p = d['slam_toolbox']['ros__parameters']
    p['odom_frame'] = f'{robot_name}/odom'
    p['base_frame'] = f'{robot_name}/base_footprint'
    p['map_frame'] = 'map'
    p['scan_topic'] = f'/{robot_name}/scan'
    p['use_sim_time'] = True
    return _dump(d, out_path)


def make_nav2_yaml(nav2_yaml, robot_name, bt_xml, out_path):
    """Nav2 parameters for the leader: prefixed frames, leader odom/scan topics, BT path."""
    d = _load(nav2_yaml)
    n = robot_name

    def walk(o):
        if isinstance(o, dict):
            for k, v in list(o.items()):
                if k == 'robot_base_frame':
                    o[k] = f'{n}/{v}' if '/' not in str(v) else v
                elif k == 'global_frame' and v == 'odom':
                    o[k] = f'{n}/odom'
                elif k == 'odom_topic':
                    o[k] = f'/{n}/odom'
                elif k == 'use_sim_time':
                    o[k] = True
                elif k in ('topic', 'scan_topic') and v in ('/scan', 'scan'):
                    o[k] = f'/{n}/scan'
                elif k in ('default_nav_to_pose_bt_xml', 'default_nav_through_poses_bt_xml'):
                    o[k] = bt_xml
                else:
                    walk(v)
        elif isinstance(o, list):
            for it in o:
                walk(it)

    walk(d)
    return _dump(d, out_path)
