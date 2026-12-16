"""Pure functions of mapping mode (no ROS). Nothing here reads a world file or a prior map."""
import copy

COMPLETED, NO_FRONTIER, STUCK, TIME_LIMIT = 'COMPLETED', 'NO_FRONTIER', 'STUCK', 'TIME_LIMIT'


def nav2_params(base):
    """Single-robot mapping parameters derived from leader_nav2_params.yaml (that file is unchanged):
    no teammate source (there are no teammates), no planning through unknown space and the wider
    inflation that swarm exploration already uses."""
    cfg = copy.deepcopy(base)
    for name in ('local_costmap', 'global_costmap'):
        layer = cfg[name][name]['ros__parameters']['obstacle_layer']
        layer['observation_sources'] = 'scan'
        layer.pop('teammates', None)
    cfg['planner_server']['ros__parameters']['GridBased']['allow_unknown'] = False
    cfg['global_costmap']['global_costmap']['ros__parameters']['inflation_layer'].update(
        {'inflation_radius': 0.8, 'cost_scaling_factor': 2.5})
    return cfg


def stop_condition(elapsed, limit, frontier_left, blocked, empty_checks, checks, succeeded):
    """Which stop condition fires now, or None.

    frontier_left: the frontier selection, ignoring Nav2 failures, still has a goal.
    blocked: frontiers remain but Nav2 cannot reach any of them.
    empty_checks: consecutive cycles without a goal."""
    if elapsed > limit:
        return TIME_LIMIT
    if frontier_left and blocked:
        return STUCK
    if not frontier_left and empty_checks >= checks:
        return COMPLETED if succeeded else NO_FRONTIER
    return None
