"""Fleet monitor = swarm coordinator for safety: authority, heartbeat, fleet health, leadership.

NOT SAFETY-RATED: ordinary software over ordinary ROS 2. Every robot's supervisor stops by itself
when this node's broadcast disappears (node crash, coordinator loss, network loss). It is not a
robot: coordinator identity and navigation-leader identity are separate.

Inputs
  /langrobot/operator_command  std_msgs/String   'estop' | 'reset <operator>' |
                                                 'resume <operator> <code>' | 'clear <robot>' |
                                                 'regoal <operator>'
  /langrobot/estop             std_msgs/Bool     true = emergency stop (also read directly by
                                                 every robot's supervisor)
  /langrobot/leader_state, /langrobot/follower_states, /<ns>/safety_status, /<ns>/odom,
  /<ns>/cmd_vel_stamped, /langrobot/coordinator_heartbeat (swarm mission)
Outputs
  /langrobot/safety_state      std_msgs/String   'STATE|instance|counter|reason', 10 Hz
  /langrobot/leader_wait       std_msgs/String   why the leader must wait ('' = go), 10 Hz
  /langrobot/leadership        std_msgs/String   'epoch|instance|leader_id or -|state', 10 Hz
  /langrobot/fleet_status      std_msgs/String   JSON: swarm state, resume code, blockers, and per
                                                 robot state / acknowledgement / last known pose
  /langrobot/fleet_events      std_msgs/String   latched, newest event
On a latched stop the leader's active NavigateToPose goals are cancelled, so a later resume does
not continue an old goal: the operator sends a new one.
"""
import json
import math
import os
import time
from collections import Counter

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import PoseStamped, TwistStamped
from rcl_interfaces.msg import SetParametersResult
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String

from langrobot_msgs.msg import FollowerState, FormationAssignment, LeaderState, SafetyStatus
from langrobot_formation.fleet_logic import (DEGRADED, EMERGENCY_STOPPED, ESTOP, HEALTHY, RUN, FleetHealth,
                                             FORMATION_HOLD, INTACT, FleetParams, IntegrityParams, SafetyAuthority)
from langrobot_formation.leader_election import (ACTIVE, PROPOSED, SAFE_STOP, Candidate, ElectionPolicy,
                                                 LeadershipArbiter)
from langrobot_formation.leader_state_publisher import yaw_from_quat
from langrobot_formation.robot_registry import load_registry

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class FleetMonitor(Node):

    def __init__(self):
        super().__init__('fleet_monitor')
        reg = load_registry(self.declare_parameter('registry_file', '').value)
        self.leader = reg.leader.namespace
        followers = [r.namespace for r in reg.followers]
        d = FleetParams()
        i = IntegrityParams()
        self.health = FleetHealth(self.leader, followers, FleetParams(**{
            k: float(self.declare_parameter(k, getattr(d, k)).value) for k in d.__dataclass_fields__}),
            IntegrityParams(**{k: type(getattr(i, k))(self.declare_parameter(f'integrity.{k}', getattr(i, k)).value)
                               for k in i.__dataclass_fields__}))
        self.add_on_set_parameters_callback(self._on_params)
        # Mission preservation: the newest operator goal and what became of it.
        self.goal, self.goal_status, self.goal_lost = None, None, False
        # B-23: a goal interrupted by a swarm STOP is never restored automatically, only by 'regoal'
        # (or replaced by a new operator goal). Automatic restoring is for temporary blockages only.
        self.goal_held = False
        self.goal_active = False
        self.formation = INTACT
        self.create_subscription(PoseStamped, f'/{self.leader}/goal_pose', self._on_goal, 10)
        self.create_subscription(GoalStatusArray, f'/{self.leader}/navigate_to_pose/_action/status',
                                 self._on_goal_status, 10)
        self.goal_pub = self.create_publisher(PoseStamped, f'/{self.leader}/goal_pose', 10)
        self.ids = {r.namespace: r.id for r in reg.robots}
        self.names = {r.id: r.namespace for r in reg.robots}
        # Robots that run a navigation stack and may therefore lead. Today only the leader does.
        self.nav_capable = set(self.declare_parameter('navigation_capable', [self.leader]).value)
        self.auth = SafetyAuthority(f'{os.getpid()}-{time.time_ns()}')
        # No battery monitoring exists in this system yet, so a missing report cannot disqualify.
        self.arbiter = LeadershipArbiter(reg.leader.id, ElectionPolicy(
            require_battery_report=False, max_comm_age=self.health.p.lost_timeout))
        self.coordinator_timeout = float(self.declare_parameter('coordinator_timeout', 3.0).value)
        self.need_coordinator = bool(self.declare_parameter('require_coordinator', False).value)
        self.beat_rx = None
        self.estop_rx = None
        self.reported = set()
        self.last_wait = ''
        self.last_leadership = None
        self.states = {}
        self.state_pub = self.create_publisher(String, '/langrobot/safety_state', 10)
        self.wait_pub = self.create_publisher(String, '/langrobot/leader_wait', 10)
        self.lead_pub = self.create_publisher(String, '/langrobot/leadership', 10)
        self.status_pub = self.create_publisher(String, '/langrobot/fleet_status', 10)
        self.event_pub = self.create_publisher(String, '/langrobot/fleet_events', LATCHED)
        self.create_subscription(String, '/langrobot/operator_command', self._on_command, 10)
        self.create_subscription(Bool, '/langrobot/estop', self._on_estop, 10)
        self.create_subscription(String, '/langrobot/hold_request', lambda m: self._hold(m.data), 10)
        self.create_subscription(FormationAssignment, '/langrobot/formation_assignment', self._on_assignment, LATCHED)
        self.create_subscription(String, '/langrobot/coordinator_heartbeat',
                                 lambda m: setattr(self, 'beat_rx', self.now()), 10)
        self.create_subscription(LeaderState, '/langrobot/leader_state', self._on_leader, 10)
        self.create_subscription(FollowerState, '/langrobot/follower_states', self._on_follower, 50)
        for r in self.health.robots:
            self.create_subscription(SafetyStatus, f'/{r}/safety_status', lambda m, r=r: self._on_safety(r, m), 10)
            self.create_subscription(Odometry, f'/{r}/odom', lambda m, r=r: self._on_odom(r, m), 10)
            self.create_subscription(TwistStamped, f'/{r}/cmd_vel_stamped', lambda m, r=r: self._on_cmd(r, m), 10)
        self.cancel = self.create_client(CancelGoal, f'/{self.leader}/navigate_to_pose/_action/cancel_goal')
        self.create_timer(0.1, self._tick)
        self.create_timer(0.2, self._publish_status)
        self.create_timer(1.0, self._check_identities)
        self.create_timer(0.5, self._check_command_path)
        self.get_logger().info(f'Fleet monitor: {len(self.health.robots)} robots')

    def _on_params(self, params):
        for q in params:
            if q.name.startswith('integrity.'):
                k = q.name.split('.', 1)[1]
                ip = self.health.integrity.p
                setattr(ip, k, type(getattr(ip, k))(q.value))
        return SetParametersResult(successful=True)

    def _on_goal(self, m):
        self.goal, self.goal_lost, self.goal_held = m, False, False

    def _on_goal_status(self, m):
        self.goal_active = any(s.status in (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING)
                               for s in m.status_list)
        # A goal accepted while the swarm is stopped must not start driving at the next resume.
        if self.goal_active and self.auth.state != RUN:
            self.event('navigation goal received while stopped: cancelled (kept for regoal)')
            self.goal_lost = self.goal is not None
            self._cancel_leader_goals()
        if m.status_list:
            newest = max(m.status_list, key=lambda s: (s.goal_info.stamp.sec, s.goal_info.stamp.nanosec))
            if newest.status != self.goal_status:
                self.goal_status = newest.status
                if newest.status == GoalStatus.STATUS_SUCCEEDED:
                    self.goal, self.goal_lost = None, False
                    if self.formation != INTACT:
                        self.event(f'leader reached its goal while the formation is {self.formation}')
                elif newest.status in (GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_CANCELED):
                    self.goal_lost = self.goal is not None

    def _regoal(self, why):
        self.goal.header.stamp = self.get_clock().now().to_msg()
        self.goal_lost = False
        self.goal_held = False
        self.goal_pub.publish(self.goal)
        self.event(f'preserved goal ({self.goal.pose.position.x:.2f}, {self.goal.pose.position.y:.2f}) '
                   f'sent again: {why}', warn=False)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def event(self, text, warn=True):
        if warn:
            self.get_logger().warn(text)
        else:
            self.get_logger().info(text)
        self.event_pub.publish(String(data=f'{self.now():.2f} {text}'))

    def _cancel_leader_goals(self):
        if self.cancel.service_is_ready():
            self.cancel.call_async(CancelGoal.Request())       # empty request: cancel all goals

    def _estop(self, why):
        if self.auth.state != ESTOP:
            self.auth.estop(why)
            self.event(f'EMERGENCY STOP ({why})')
            self._cancel_leader_goals()

    def _hold(self, why):
        if self.auth.state == RUN:
            self.auth.hold(why)
            self.event(f'SWARM HELD: {why}')
            self._cancel_leader_goals()

    def _on_assignment(self, m):
        by_slot = {int(k): (r, s, d) for r, k, s, d in zip(m.robot_id, m.slot, m.path_offset, m.lateral_offset, strict=False)}
        for k, (r, s, d) in by_slot.items():
            if k > 0 and k - 1 in by_slot and r in self.names:
                _, s0, d0 = by_slot[k - 1]
                self.health.expected_gaps[self.names[r]] = math.hypot(s - s0, d - d0)

    def _on_estop(self, m):
        if m.data:
            self.estop_rx = self.now()
            self._estop('/langrobot/estop')

    def _blockers(self):
        out = self.health.blockers(self.now())
        if self.auth.state != RUN and self.goal_active:
            self._cancel_leader_goals()
            out.append('the leader still has an active navigation goal (cancel requested)')
        if self.estop_rx is not None and self.now() - self.estop_rx < 1.0:
            out.append('emergency stop input still asserted')
        if self.need_coordinator and (self.beat_rx is None or self.now() - self.beat_rx > self.coordinator_timeout):
            out.append('no mission coordinator heartbeat')
        return out

    def _on_command(self, m):
        words = m.data.split()
        if not words:
            return
        cmd, args = words[0].lower(), words[1:]
        if cmd == 'estop':
            self._estop('operator command')
        elif cmd == 'reset':
            if self.auth.reset(args[0] if args else '', self._blockers()):
                self.event(f'E-stop reset by {args[0]}: robots stay held until resume', warn=False)
            else:
                self.event(self.auth.last_refusal)
        elif cmd == 'resume':
            self._resume(args[0] if args else '', args[1] if len(args) > 1 else '')
        elif cmd == 'regoal':
            if self.auth.state != RUN or self.goal is None or self.formation != INTACT:
                self.event('regoal refused: needs a running swarm, an intact formation and a preserved goal')
            else:
                self._regoal(f'operator {args[0] if args else ""}')
        elif cmd == 'clear' and args and args[0] in self.health.robots:
            if self.auth.state == RUN:
                self.event('clear refused: swarm is running')
            else:
                self.health.clear_fault(args[0])
                self.event(f'operator cleared the latched fault of {args[0]}', warn=False)
        else:
            self.event(f'command {m.data!r} ignored')
        self._tick()

    def _resume(self, operator, code):
        blockers = self._blockers()
        if self.arbiter.state == SAFE_STOP:
            self.arbiter.operator_reset(self.now())
            blockers.append('leadership was in SAFE_STOP: re-evaluating, retry in a few seconds')
        elif self.arbiter.state not in (ACTIVE, PROPOSED):
            blockers.append(f'leadership {self.arbiter.state}')
        elif self.arbiter.state == PROPOSED and self.names[self.arbiter.proposed] != self.leader:
            blockers.append('proposed replacement leader cannot be activated: handover is not implemented')
        if not self.auth.resume(operator, code, blockers):
            self.event(self.auth.last_refusal)
            return
        if self.arbiter.state == PROPOSED:
            self.arbiter.verify(self.arbiter.proposed, all_stationary=True)
        self.reported.clear()                 # faults that persist hold the swarm again
        self.health.integrity.operator_resume(self.now())
        for v in self.health.robots.values():
            v.restarted = False
        self.event(f'RESUME by {operator} (counter {self.auth.counter})', warn=False)

    def _on_leader(self, m):
        if m.robot_id != self.ids[self.leader]:
            # B-25: only the registered leader may refresh the leader's heartbeat and pose
            self.get_logger().error(f'leader state from unknown identity: id {m.robot_id}',
                                    throttle_duration_sec=2.0)
            return
        v = self.health.robots[self.leader]
        v.state_rx, v.status = self.now(), int(m.status)
        self.health.leader_travel = m.distance_travelled
        if m.status != LeaderState.STATUS_NOT_LOCALIZED:
            v.pose, v.pose_rx = (m.pose.position.x, m.pose.position.y, m.yaw), self.now()

    def _on_follower(self, m):
        v = self.health.robots.get(m.robot_name)
        if v is None or m.robot_id != self.ids[m.robot_name]:
            self.get_logger().error(f'unknown identity: {m.robot_name} id {m.robot_id}', throttle_duration_sec=2.0)
            return
        v.state_rx, v.status, v.along_error = self.now(), int(m.status), m.along_track_error
        v.cross_error, v.slot = m.cross_track_error, int(m.slot_index)
        if m.status != FollowerState.STATUS_NOT_LOCALIZED:
            v.pose = (m.pose.position.x, m.pose.position.y, yaw_from_quat(m.pose.orientation))
            v.pose_rx = self.now()

    def _on_safety(self, r, m):
        v = self.health.robots[r]
        v.safety_rx, v.safety = self.now(), int(m.status)
        v.front_ok, v.rear_ok, v.lidar_ok, v.has_lidar = m.front_sensors_ok, m.rear_sensors_ok, m.lidar_ok, m.has_lidar
        v.latched, v.latch_reason, v.counter = m.stop_latched, m.stop_reason, m.authority_counter
        v.new_instance(m.supervisor_instance)

    def _on_odom(self, r, m):
        v = self.health.robots[r]
        v.odom_rx, v.speed = self.now(), m.twist.twist.linear.x

    def _on_cmd(self, r, m):
        v = self.health.robots[r]
        v.cmd_rx, v.cmd = self.now(), m.twist.linear.x

    def _check_identities(self):
        names = Counter(f'{ns.rstrip("/")}/{n}' for n, ns in self.get_node_names_and_namespaces()
                        if (n.endswith('_controller') and n.startswith('follower_'))
                        or n in ('ultrasonic_safety', 'leader_state_publisher', 'fleet_monitor'))
        dup = sorted(n for n, c in names.items() if c > 1)
        if dup:
            why = f'DUPLICATE node(s): {", ".join(dup)}'
            if why not in self.reported:
                self.reported.add(why)
                self.event(why)
                self._hold(why)

    def _check_command_path(self):
        """The supervisor must be the only publisher to each controller reference. This can only
        DETECT a bypass; preventing it needs SROS 2 access control or a hardware stop."""
        for r in self.health.robots:
            pubs = [i.node_name for i in self.get_publishers_info_by_topic(f'/{r}/cmd_vel_stamped')]
            if any(p != 'ultrasonic_safety' for p in pubs) or len(pubs) > 1:
                why = f'unauthorised publisher on /{r}/cmd_vel_stamped: {sorted(pubs)}'
                if why not in self.reported:
                    self.reported.add(why)
                    self.event(why)
                    self._hold(why)

    def _candidates(self):
        now, out = self.now(), []
        for name, v in self.health.robots.items():
            if v.state_rx is None:
                continue
            out.append(Candidate(
                self.ids[name], healthy=v.state in (HEALTHY, DEGRADED, EMERGENCY_STOPPED),
                comm_age=now - v.state_rx, localization_std=0.02,
                lidar_ok=v.has_lidar and v.lidar_ok, navigation_ready=name in self.nav_capable,
                battery=None, stationary=abs(v.speed) < self.health.p.still_speed))
        return out

    def _tick(self):
        running = self.auth.state == RUN
        a = self.health.assess(self.now(), running)
        self.states = a.states
        if self.need_coordinator and self.beat_rx is not None and self.now() - self.beat_rx > self.coordinator_timeout:
            a.faults['coordinator'] = 'COMMUNICATION_LOST: no coordinator heartbeat'
        for robot, why in a.faults.items():
            who = f'ID {self.ids[robot]} {robot}' if robot in self.ids else robot
            key = f'{who} {why.split(":")[0]}'
            if key not in self.reported:
                self.reported.add(key)
                self.event(f'FAULT {who}: {why}')
                self._hold(f'{who} {why}')
        if self.health.all_armed:
            before = (self.arbiter.state, self.arbiter.epoch)
            self.arbiter.update(self._candidates(), self.now())
            if (self.arbiter.state, self.arbiter.epoch) != before:
                self.event(f'LEADERSHIP {self.arbiter.assignment()} {self.arbiter.reasons}')
            if self.arbiter.state != ACTIVE:
                self._hold(f'leadership {self.arbiter.state}')
        if a.formation != self.formation:
            self.event(f'FORMATION {self.formation} -> {a.formation} {self.health.integrity.reason}',
                       warn=a.formation != INTACT)
            # A goal that Nav2 gave up on while the leader was made to wait is restored, but only
            # after the column is whole again and without any latched stop in between.
            if a.formation == INTACT and self.formation != FORMATION_HOLD and self.goal_lost and \
                    not self.goal_held and \
                    self.auth.state == RUN:
                self._regoal('temporary blockage over')
            self.formation = a.formation
        self.last_wait = a.leader_wait
        if self.auth.state != RUN:
            self.goal_lost = self.goal is not None     # kept for an explicit 'regoal' only
            self.goal_held = self.goal is not None
        self.state_pub.publish(String(data=self.auth.message()))
        self.wait_pub.publish(String(data=a.leader_wait))
        s = self.arbiter.assignment()
        self.lead_pub.publish(String(data=f"{s['epoch']}|{self.auth.instance}|"
                                          f"{'-' if s['leader_id'] is None else s['leader_id']}|{s['state']}"))

    def _publish_status(self):
        now, robots = self.now(), {}
        for name, v in self.health.robots.items():
            pose, age, stale, u = self.health.pose_report(name, now)
            robots[name] = {'id': self.ids[name], 'state': v.state,
                            'stop_acknowledged': bool(v.latched), 'authority_counter': v.counter,
                            'supervisor_age_s': None if v.safety_rx is None else round(now - v.safety_rx, 2),
                            'pose': None if pose is None else [round(x, 3) for x in pose],
                            'pose_age_s': None if age is None else round(age, 2), 'pose_stale': stale,
                            'uncertainty_m': None if math.isinf(u) else round(u, 3)}
        self.status_pub.publish(String(data=json.dumps({
            't': round(now, 2), 'swarm': self.auth.state, 'reason': self.auth.reason,
            'resume_code': self.auth.code, 'counter': self.auth.counter, 'blockers': self._blockers(),
            'all_armed': self.health.all_armed,
            'formation': {'state': self.health.integrity.state, 'reason': self.health.integrity.reason,
                          'detached': self.health.integrity.detached},
            'preserved_goal': None if self.goal is None else [round(self.goal.pose.position.x, 2),
                                                             round(self.goal.pose.position.y, 2)], 'leadership': self.arbiter.assignment(), 'robots': robots})))


def main(args=None):
    rclpy.init(args=args)
    node = FleetMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
