"""Formation manager: numeric formation commands (service /langrobot/set_formation), transition state
machine (formation_logic.py), status and follower offsets.

It publishes offsets and, when distances must grow, one straight Nav2 goal for the leader. It never
publishes a velocity: the safety supervisors, the E-stop and the fleet monitor stay in charge.

Outputs (latched)  /langrobot/formation_status      langrobot_msgs/FormationStatus
                   /langrobot/formation_assignment  langrobot_msgs/FormationAssignment (10 Hz)
         /langrobot/hold_request std_msgs/String    -> fleet monitor holds the swarm (failed transition)
"""
import json
import math

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from langrobot_msgs.msg import FollowerState, FormationAssignment, FormationStatus, LeaderState, LeaderTrajectory
from langrobot_msgs.srv import ConfigureFormation, SetFormation
from langrobot_formation import formation_catalog as catalog
from langrobot_formation.formation_request import shape_to_response, to_spec
from langrobot_formation.formation_geometry import FormationError, build
from langrobot_formation.formation_logic import (ACTIVE, BUSY_STATES, MOVING_STATES, TRANSITIONING,
                                                 FormationTransition, Observation, TransitionParams)
from langrobot_formation.robot_registry import load_registry

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
# swarm_mission phases of the universal formation system: on-path SetFormation commands are refused there
STATIC_PHASES = ('FORMATION_PLANNING', 'TRANSITION_EXECUTION', 'TRANSITION_VERIFICATION', 'STATIC_HOLD',
                 'TRANSITION_FROZEN')
PARAM_FIELDS = ('spacing', 'lateral_spacing', 'longitudinal_spacing', 'rows', 'cols', 'radius',
                'team_distance', 'team_axis', 'center_robot')


def straight_corridor_clear(grid, resolution, origin, x, y, yaw, length, half_width, start=0.35):
    """True only if every cell of the straight corridor ahead is KNOWN FREE (unknown is not free; the only
    exception is a single map hole inside observed free space, see ``isolated_unknown``, B-29).
    ``grid``: (h, w) int array of the SLAM map. The corridor starts ``start`` metres ahead of the leader's
    base_footprint: the cells under and right around the robot body are never observed by its own LiDAR
    (B-24, Gazebo G9_form_basic: every formation change was refused)."""
    return first_blocked_cell(grid, resolution, origin, x, y, yaw, length, half_width, start) is None


def isolated_unknown(grid, r, c, clearance_cells):
    """B-29: True if the unknown cell (r, c) is a single map hole inside observed free space: all 8
    neighbours are KNOWN FREE and no occupied cell lies within ``clearance_cells`` (the robot half-width).
    SLAM Toolbox leaves such holes between sparse rays (``min_pass_through: 2``); a real obstacle would
    have stopped the rays through the neighbouring cells and been marked occupied. Contiguous unknown
    areas (two or more adjacent unknown cells), occupied cells nearby and the map edge still refuse."""
    k = max(1, int(clearance_cells))
    if not (k <= r < grid.shape[0] - k and k <= c < grid.shape[1] - k):
        return False
    ring = grid[r - 1:r + 2, c - 1:c + 2].copy()
    ring[1, 1] = 0
    if ((ring < 0) | (ring >= 50)).any():
        return False
    return not (grid[r - k:r + k + 1, c - k:c + k + 1] >= 50).any()


def first_blocked_cell(grid, resolution, origin, x, y, yaw, length, half_width, start=0.35):
    """(x, y, value) of the first corridor cell that is not known free, or None. A single unknown cell
    surrounded by known-free cells with no obstacle within ``half_width`` counts as free (B-29)."""
    clearance = int(math.ceil(half_width / resolution - 1e-9))
    for s in np.arange(start, length + resolution, resolution):
        for w in np.arange(-half_width, half_width + resolution, resolution):
            px = x + s * math.cos(yaw) - w * math.sin(yaw)
            py = y + s * math.sin(yaw) + w * math.cos(yaw)
            c, r = int((px - origin[0]) / resolution), int((py - origin[1]) / resolution)
            if not (0 <= r < grid.shape[0] and 0 <= c < grid.shape[1]):
                return (px, py, None)
            v = grid[r, c]
            if 0 <= v < 50:
                continue
            if v < 0 and isolated_unknown(grid, r, c, clearance):
                continue
            return (px, py, int(v))
    return None


class FormationManager(Node):

    def __init__(self):
        super().__init__('formation_manager')
        self.reg = load_registry(self.declare_parameter('registry_file', '').value)
        ids = [r.id for r in self.reg.robots]
        d = TransitionParams()
        self.fsm = FormationTransition(ids, TransitionParams(**{
            k: float(self.declare_parameter(k, getattr(d, k)).value) for k in d.__dataclass_fields__}))
        self.corridor_half_width = float(self.declare_parameter('corridor_half_width', 0.25).value)
        self.names = {r.id: r.namespace for r in self.reg.robots}
        # Slots the followers were launched with (registry order). Without them the manager would
        # assume a 0.8 m column and override any other configured spacing or layout (bug B-12).
        s0 = [float(v) for v in self.declare_parameter('initial_path_offsets', [0.0]).value]
        d0 = [float(v) for v in self.declare_parameter('initial_lateral_offsets', [0.0]).value]
        followers = [r.id for r in self.reg.followers]
        if len(s0) == len(followers) and len(d0) == len(followers):
            self.fsm.reset_to(dict(zip(followers, zip(s0, d0, strict=False), strict=False)))
        elif s0 != [0.0]:
            raise ValueError('initial_path_offsets / initial_lateral_offsets need one value per follower')
        leader = self.reg.leader.namespace
        self.safety = self.fleet = self.leader = self.map = self.traj = None
        self.followers, self.nav_active = {}, False
        self.status_pub = self.create_publisher(FormationStatus, '/langrobot/formation_status', LATCHED)
        self.assign_pub = self.create_publisher(FormationAssignment, '/langrobot/formation_assignment', LATCHED)
        self.hold_pub = self.create_publisher(String, '/langrobot/hold_request', 10)
        self.goal_pub = self.create_publisher(PoseStamped, f'/{leader}/goal_pose', 10)
        self.create_subscription(String, '/langrobot/safety_state', self._on_safety, 10)
        self.create_subscription(String, '/langrobot/fleet_status', self._on_fleet, 10)
        self.create_subscription(LeaderState, '/langrobot/leader_state', self._on_leader, 10)
        self.create_subscription(LeaderTrajectory, '/langrobot/leader_trajectory', self._on_traj, 10)
        self.create_subscription(FollowerState, '/langrobot/follower_states', self._on_follower, 50)
        self.create_subscription(OccupancyGrid, '/map', self._on_map, LATCHED)
        self.create_subscription(GoalStatusArray, f'/{leader}/navigate_to_pose/_action/status', self._on_nav, 10)
        self.create_subscription(String, '/langrobot/formation_activation', self._on_activation, LATCHED)
        self.create_service(SetFormation, '/langrobot/set_formation', self._on_command)
        # Universal formations (docs/formations): geometry here, map-level planning / execution in swarm_mission.
        self.mission_phase = ''
        self.create_subscription(String, '/langrobot/mission_phase', self._on_mission_phase, LATCHED)
        self.configure_count = 0
        self.mission_cli = self.create_client(ConfigureFormation, '/langrobot/mission/configure_formation')
        self.create_service(ConfigureFormation, '/langrobot/configure_formation', self._on_configure)
        self.create_timer(0.1, self._tick)
        self.get_logger().info('Formation manager ready: /langrobot/set_formation, /langrobot/configure_formation')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_safety(self, m):
        self.safety = (m.data.split('|', 1)[0], self.now())

    def _on_fleet(self, m):
        self.fleet = (json.loads(m.data), self.now())

    def _on_leader(self, m):
        self.leader = (m, self.now())

    def _on_traj(self, m):
        self.traj = m

    def _on_follower(self, m):
        self.followers[int(m.robot_id)] = (m, self.now())

    def _on_map(self, m):
        self.map = m

    def _on_nav(self, m):
        self.nav_active = any(s.status in (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING)
                              for s in m.status_list)

    def _on_mission_phase(self, m):
        self.mission_phase = m.data.split(':', 1)[0]

    def _on_configure(self, req, res):
        """Validate the geometry (nothing moves); forward map-level preview / execution to the mission."""
        self.configure_count += 1
        res.request_id = self.configure_count
        try:
            name, params, _ = to_spec(req)
            shape = catalog.build(name, params)
        except catalog.FormationError as ex:
            res.accepted, res.level, res.reason = False, catalog.GEOMETRY_INVALID, str(ex)
            self.get_logger().info(f'configure {res.request_id}: REJECTED {ex}')
            return res
        shape_to_response(shape, res)
        if shape.problems:
            res.accepted, res.reason = False, f'{len(shape.problems)} geometry problem(s): ' + shape.problems[0][1]
            return res
        if req.action == ConfigureFormation.Request.EXECUTE and self.fsm.state in BUSY_STATES:
            res.accepted, res.reason = False, f'an on-path transition is running ({self.fsm.state})'
            return res
        if not self.mission_cli.service_is_ready():
            res.accepted = req.action == ConfigureFormation.Request.PREVIEW
            res.reason = ('geometry valid; map-level planning and execution need swarm mode (swarm_mission)'
                          if res.accepted else 'execution needs swarm mode: swarm_mission is not running')
            return res
        req.request_id = res.request_id
        fut = self.mission_cli.call_async(req)
        fut.add_done_callback(lambda f, rid=res.request_id: self._mission_ack(rid, f))
        res.accepted = True
        res.reason = (f'{shape.type} geometry {shape.level}; forwarded to the mission for planning: '
                      f'follow /langrobot/formation_plan request {res.request_id}')
        return res

    def _mission_ack(self, rid, fut):
        try:
            r = fut.result()
            self.get_logger().info(f'configure {rid}: mission {"ACCEPTED" if r.accepted else "REFUSED"} {r.reason}')
        except Exception as ex:   # noqa: BLE001  logged only; the FormationPlan topic carries the outcome
            self.get_logger().error(f'configure {rid}: mission did not answer: {ex!r}')

    def _on_activation(self, m):
        """Swarm mode (assembly / column recovery) re-activates a column: forget other formations."""
        cmd = json.loads(m.data)
        if cmd.get('active') and cmd.get('slots'):
            order = {self.reg.by_namespace(n).id: int(k) for n, k in cmd['slots'].items()}
            order[self.reg.leader.id] = 0
            self.fsm.reset_to_column(float(cmd.get('spacing', 0.8)), order)
            offsets = cmd.get('offsets') or {}
            for n, s in offsets.items():
                self.fsm.offsets[self.reg.by_namespace(n).id] = (float(s), 0.0)
            self.fsm.current = self.fsm.requested = int(cmd.get('formation_id', 0))

    def _observe(self):
        now = self.now()
        run = self.safety is not None and self.safety[0] == 'RUN' and now - self.safety[1] < 1.0
        fresh = {r: m for r, (m, t) in self.followers.items() if now - t < 1.0}
        ready = ''
        if not run:
            ready = 'the swarm is not running (E-stop / hold)'
        elif self.fleet is None or now - self.fleet[1] > 1.0:
            ready = 'no fleet status'
        else:
            f = self.fleet[0]
            bad = [n for n, v in f['robots'].items() if v['state'] != 'HEALTHY']
            if f['formation']['state'] != 'INTACT':
                ready = f"formation integrity is {f['formation']['state']}"
            elif bad:
                ready = 'not healthy: ' + ', '.join(f"{n} {f['robots'][n]['state']}" for n in bad)
        if not ready and self.nav_active:
            ready = 'the leader has an active navigation goal'
        if not ready and self.goal_pub.get_subscription_count() == 0:
            ready = 'leader navigation (bt_navigator goal input) is not available'
        if not ready:
            silent = [self.names[r] for r in self.fsm.ids[1:]
                      if r not in fresh or fresh[r].status not in (FollowerState.STATUS_TRACKING,
                                                                    FollowerState.STATUS_HOLDING)]
            if silent:
                ready = 'follower controller not tracking: ' + ', '.join(silent)
        if not ready and (self.leader is None or now - self.leader[1] > 1.0 or len(fresh) != len(self.fsm.ids) - 1):
            ready = 'robot states missing'
        speeds = {r: m.cmd_linear_velocity for r, m in fresh.items()}
        if self.leader is not None:
            speeds[self.fsm.leader] = self.leader[0].linear_velocity
        history = 0.0 if self.traj is None or self.leader is None else self.leader[0].distance_travelled - self.traj.s[0]
        return Observation(run, ready, 0.0 if self.leader is None else self.leader[0].distance_travelled, speeds,
                           {r: (m.along_track_error, m.cross_track_error) for r, m in fresh.items()}, history)

    def _goal_for(self, distance):
        """Straight goal ``distance`` ahead of the leader, or the reason it is not acceptable."""
        m = self.leader[0]
        x, y, yaw = m.pose.position.x, m.pose.position.y, m.yaw
        if self.map is None:
            return None, 'no SLAM map: the corridor ahead cannot be checked'
        info = self.map.info
        grid = np.array(self.map.data, dtype=np.int16).reshape(info.height, info.width)
        bad = first_blocked_cell(grid, info.resolution, (info.origin.position.x, info.origin.position.y),
                                 x, y, yaw, distance + 0.2, self.corridor_half_width)
        if bad is not None:
            what = 'outside the map' if bad[2] is None else 'unknown' if bad[2] < 0 else 'occupied'
            return None, (f'the straight {distance:.1f} m ahead of the leader is not known to be free '
                          f'({what} at {bad[0]:.2f}, {bad[1]:.2f})')
        goal = PoseStamped()
        goal.header.frame_id = m.header.frame_id
        goal.pose.position.x, goal.pose.position.y = x + distance * math.cos(yaw), y + distance * math.sin(yaw)
        goal.pose.orientation.z, goal.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return goal, ''

    def _on_command(self, req, res):
        params = {k: getattr(req, k) for k in PARAM_FIELDS}
        params = {k: (round(float(v), 4) if isinstance(v, float) else v) for k, v in params.items()}
        if req.dry_run:
            try:
                s = build(req.formation_id, params)
                res.accepted, res.reason = True, (
                    f'valid: {s.name} {s.params}; width {s.width:.2f} m, depth {s.depth:.2f} m'
                    + (f', needs leader turn radius >= {s.min_leader_radius:.2f} m (side lanes: not yet movable)'
                       if s.has_lanes else ''))
            except FormationError as ex:
                res.accepted, res.reason = False, str(ex)
            res.request_id = self.fsm.request_id
            return res
        if self.mission_phase in STATIC_PHASES:
            res.accepted, res.request_id = False, self.fsm.request_id
            res.reason = (f'the mission is in {self.mission_phase} (static formation / stationary transition): '
                          'change formations with formation_cli set --execute')
            return res
        before = (self.fsm.slots, self.fsm.state)
        accepted, reason = self.fsm.command(req.formation_id, params, self._observe())
        if accepted and self.fsm.leader_goal() > 0.0:
            goal, why = self._goal_for(self.fsm.leader_goal())
            if goal is None:
                self.fsm.slots, self.fsm.state = before
                accepted, reason = False, why
                self.fsm.reason = f'REJECTED: {why}'
            else:
                self.pending_goal = goal
        elif accepted:
            self.pending_goal = None
        self.get_logger().info(f'formation command {req.formation_id}: {"accepted" if accepted else "REJECTED"} {reason}')
        res.accepted, res.reason, res.request_id = accepted, reason, self.fsm.request_id
        self._publish()
        return res

    def _tick(self):
        if self.safety is None:
            return
        before = self.fsm.state
        self.fsm.update(self._observe(), self.now())
        if self.fsm.state == TRANSITIONING and before != TRANSITIONING and getattr(self, 'pending_goal', None):
            self.pending_goal.header.stamp = self.get_clock().now().to_msg()
            self.goal_pub.publish(self.pending_goal)
            self.pending_goal = None
        if self.fsm.hold_request:
            self.hold_pub.publish(String(data=f'formation transition failed: {self.fsm.hold_request}'))
            self.fsm.hold_request = ''
        if self.fsm.state != before:
            self.get_logger().info(f'formation {before} -> {self.fsm.state} {self.fsm.reason}')
        self._publish()

    def _publish(self):
        ids = list(self.fsm.ids)
        a = FormationAssignment()
        a.header.stamp = self.get_clock().now().to_msg()
        a.robot_id = ids
        a.slot = [self.fsm.slots[r] for r in ids]
        a.path_offset = [float(self.fsm.offsets[r][0]) for r in ids]
        a.lateral_offset = [float(self.fsm.offsets[r][1]) for r in ids]
        self.assign_pub.publish(a)
        s = FormationStatus()
        s.header = a.header
        s.request_id, s.requested_formation, s.current_formation = self.fsm.request_id, self.fsm.requested, self.fsm.current
        s.state, s.reason, s.robot_id, s.slot = self.fsm.state, self.fsm.reason, ids, a.slot
        target = self.fsm.target if self.fsm.state != ACTIVE and self.fsm.target else self.fsm.offsets
        s.target_s = [float(target[r][0]) for r in ids]
        s.target_d = [float(target[r][1]) for r in ids]
        s.slot_error = [float(math.hypot(self.followers[r][0].along_track_error, self.followers[r][0].cross_track_error))
                        if r in self.followers else 0.0 for r in ids]
        self.status_pub.publish(s)


def main(args=None):
    rclpy.init(args=args)
    node = FormationManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


__all__ = ['FormationManager', 'straight_corridor_clear', 'MOVING_STATES', 'main']

if __name__ == '__main__':
    main()
