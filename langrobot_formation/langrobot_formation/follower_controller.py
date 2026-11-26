"""Follower formation controller (one instance per follower).

Inputs
  /langrobot/leader_state        LeaderState       (pose, speed, distance travelled)
  /langrobot/leader_trajectory   LeaderTrajectory  (driven path with absolute arc length)
  /langrobot/follower_states     FollowerState     (other followers, for the gap check)
  /<robot>/odom                  nav_msgs/Odometry (wheel odometry, odom -> base_footprint)
  map -> odom correction         localization:=external : /langrobot/<robot>/map_to_odom
                                 (sim_positioning); localization:=odom : fixed initial_pose
  (no TF listener: with 7 robots a Python TF listener costs ~0.5 CPU core per node)
Outputs
  /<robot>/cmd_vel_stamped       TwistStamped -> ackermann_steering_controller reference
  /langrobot/follower_states     FollowerState (own state)

The follower tracks a slot ``path_offset`` metres of ARC LENGTH behind the leader on the
leader's driven trajectory (see trajectory.follower_control). If leader data is older than
``stale_timeout`` it commands zero speed (COMM_LOST). It has no sensors of its own: it relies
on the leader's path being collision free and on the gap check against teammates.

Swarm mode (parameter ``activation_topic`` set): the controller starts INACTIVE. It publishes
its pose with STATUS_ASSEMBLING but no velocity command, because the assembly coordinator
drives the robot. A std_msgs/String JSON message on the activation topic,
  {"active": true, "spacing": 0.8, "slots": {"follower_3": 1, ...}},
assigns the slot (path_offset = slot * spacing, column layout) and starts formation control.
{"active": false, "reason": "recovery"} hands the robot back to the coordinator (column backup):
no velocity command, status RECOVERING.
"""
import json
import math

import rclpy
from geometry_msgs.msg import TransformStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String

from langrobot_msgs.msg import FollowerState, LeaderState, LeaderTrajectory
from langrobot_formation.trajectory import FollowerParams, Trajectory, follower_control
from langrobot_formation.leader_state_publisher import yaw_from_quat


class FollowerController(Node):

    def __init__(self):
        super().__init__('follower_controller')
        self.robot = self.declare_parameter('robot_name', 'follower_1').value
        self.slot = int(self.declare_parameter('slot_index', 1).value)
        self.frame = self.declare_parameter('global_frame', 'map').value
        self.base_frame = self.declare_parameter('base_frame', f'{self.robot}/base_footprint').value
        self.rate = self.declare_parameter('control_rate', 20.0).value
        self.stale_timeout = self.declare_parameter('stale_timeout', 0.5).value
        # localization: 'external' -> map->odom from /langrobot/<robot>/map_to_odom (sim_positioning)
        #               'odom'     -> fixed map->odom = initial_pose (wheel odometry only, drifts)
        self.localization = self.declare_parameter('localization', 'external').value
        ix, iy, iyaw = self.declare_parameter('initial_pose', [0.0, 0.0, 0.0]).value
        self.map_odom = (float(ix), float(iy), float(iyaw)) if self.localization == 'odom' else None
        self.map_odom_rx = None
        # odom mode only: the ackermann_steering_controller integrates the REAR-AXLE motion but
        # publishes it as <ns>/odom -> <ns>/base_footprint, and base_footprint is 0.13 m ahead of
        # the rear axle (base_link) in ackermann_description. The odometry pose therefore drifts
        # from the true base_footprint by R(yaw)o - R(yaw0)o (up to 0.26 m after a 180 deg turn;
        # measured 0.17-0.19 m after a 90 deg turn). In external mode the map->odom correction
        # absorbs it. 0.0 disables the correction.
        self.odom_offset = self.declare_parameter('odom_reference_offset', 0.13).value
        self.odom = None
        d = FollowerParams()
        self.p = FollowerParams(**{
            k: float(self.declare_parameter(k, getattr(d, k)).value) for k in d.__dataclass_fields__})

        self.create_subscription(Odometry, f'/{self.robot}/odom', self._on_odom, 20)
        if self.localization == 'external':
            self.create_subscription(TransformStamped, f'/langrobot/{self.robot}/map_to_odom',
                                     self._on_map_odom, 10)
        self.cmd_pub = self.create_publisher(TwistStamped, f'/{self.robot}/cmd_vel_stamped', 10)
        self.state_pub = self.create_publisher(FollowerState, '/langrobot/follower_states', 10)
        self.create_subscription(LeaderState, '/langrobot/leader_state', self._on_leader, 10)
        self.create_subscription(LeaderTrajectory, '/langrobot/leader_trajectory', self._on_traj, 10)
        self.create_subscription(FollowerState, '/langrobot/follower_states', self._on_peer, 50)
        activation_topic = self.declare_parameter('activation_topic', '').value
        self.active = not activation_topic
        self.inactive_status = FollowerState.STATUS_ASSEMBLING
        if activation_topic:
            latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(String, activation_topic, self._on_activation, latched)

        self.leader = None
        self.leader_rx = None
        self.leader_age = math.inf
        self.last_seq = None
        self.dropped = 0
        self.traj = None
        self.traj_rx = None
        self.peers = {}  # name -> (rx_time, x, y)
        self.s_proj = None
        self.v = 0.0
        self.status = FollowerState.STATUS_WAITING
        self.create_timer(1.0 / self.rate, self._on_timer)
        self.get_logger().info(
            f'{self.robot}: slot {self.slot}, path_offset {self.p.path_offset:.2f} m, '
            f'lateral {self.p.lateral_offset:+.2f} m, stale timeout {self.stale_timeout:.2f} s')

    # ---------------------------------------------------------------- callbacks
    def _on_leader(self, msg):
        now = self.get_clock().now()
        if self.last_seq is not None and msg.seq > self.last_seq + 1:
            self.dropped += msg.seq - self.last_seq - 1
        self.last_seq = msg.seq
        self.leader = msg
        self.leader_rx = now
        self.leader_age = (now - Time.from_msg(msg.header.stamp)).nanoseconds * 1e-9

    def _on_traj(self, msg):
        if len(msg.x) >= 2:
            self.traj = Trajectory(msg.x, msg.y, msg.s)
            self.traj_rx = self.get_clock().now()

    def _on_odom(self, msg):
        p = msg.pose.pose
        self.odom = (p.position.x, p.position.y, yaw_from_quat(p.orientation))

    def _on_map_odom(self, msg):
        t = msg.transform
        self.map_odom = (t.translation.x, t.translation.y, yaw_from_quat(t.rotation))
        self.map_odom_rx = self.get_clock().now()

    def _pose(self, now):
        """Follower base_footprint pose in the global frame, or None if not localized."""
        if self.odom is None or self.map_odom is None:
            return None
        if self.localization == 'external' and now - self.map_odom_rx > Duration(seconds=1.0):
            return None
        ox, oy, oyaw = self.odom
        if self.localization == 'odom' and self.odom_offset != 0.0:
            # odom starts at identity, so the start heading in the odom frame is 0
            ox += self.odom_offset * (math.cos(oyaw) - 1.0)
            oy += self.odom_offset * math.sin(oyaw)
        mx, my, myaw = self.map_odom
        c, s = math.cos(myaw), math.sin(myaw)
        return mx + c * ox - s * oy, my + s * ox + c * oy, myaw + oyaw

    def _on_activation(self, msg):
        try:
            cmd = json.loads(msg.data)
        except ValueError:
            self.get_logger().error(f'Bad activation message: {msg.data!r}')
            return
        active = bool(cmd.get('active', False))
        self.inactive_status = (FollowerState.STATUS_RECOVERING if cmd.get('reason') == 'recovery'
                                else FollowerState.STATUS_ASSEMBLING)
        if active and self.robot in cmd.get('slots', {}):
            self.slot = int(cmd['slots'][self.robot])
            self.p.path_offset = self.slot * float(cmd.get('spacing', 0.8))
            self.p.lateral_offset = 0.0
        elif active:
            self.get_logger().error('Activation without a slot for this robot: staying inactive')
            return
        if active != self.active:
            self.s_proj, self.v = None, 0.0
            self.get_logger().info(
                f'Formation control {"ACTIVE" if active else "inactive"}: slot {self.slot}, '
                f'path_offset {self.p.path_offset:.2f} m')
        self.active = active

    def _on_peer(self, msg):
        if msg.robot_name != self.robot:
            self.peers[msg.robot_name] = (self.get_clock().now(), msg.pose.position.x, msg.pose.position.y)

    # ---------------------------------------------------------------- helpers
    def _gap_ahead(self, x, y, yaw, now):
        """Centre distance to the closest teammate in a corridor ahead of this robot."""
        others = [(px, py) for (rx, px, py) in self.peers.values()
                  if now - rx < Duration(seconds=1.0)]
        if self.leader is not None:
            others.append((self.leader.pose.position.x, self.leader.pose.position.y))
        best = math.inf
        c, s = math.cos(yaw), math.sin(yaw)
        for px, py in others:
            dx, dy = px - x, py - y
            xr, yr = c * dx + s * dy, -s * dx + c * dy
            if xr > 0.0 and abs(yr) < 0.45:
                best = min(best, math.hypot(dx, dy))
        return best

    def _publish_cmd(self, v, kappa, now):
        cmd = TwistStamped()
        cmd.header.stamp = now.to_msg()
        cmd.header.frame_id = self.base_frame
        cmd.twist.linear.x = v
        cmd.twist.angular.z = v * kappa
        self.cmd_pub.publish(cmd)

    # ---------------------------------------------------------------- control loop
    def _on_timer(self):
        now = self.get_clock().now()
        dt = 1.0 / self.rate
        pose = self._pose(now)
        if pose is None:
            self.get_logger().warn('Not localized (no odometry or map->odom correction): STOP',
                                   throttle_duration_sec=5.0)
            if self.active:
                self._publish_cmd(0.0, 0.0, now)
            self.v = 0.0
            return
        x, y, yaw = pose

        st = FollowerState()
        st.header.stamp = now.to_msg()
        st.header.frame_id = self.frame
        st.robot_name = self.robot
        st.slot_index = self.slot
        st.pose.position.x, st.pose.position.y = x, y
        st.pose.orientation.z, st.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        st.gap_ahead = self._gap_ahead(x, y, yaw, now)

        if not self.active:
            # Assembly: the coordinator commands this robot; only report the pose.
            st.status = self.status = self.inactive_status
            st.leader_state_age = self.leader_age
            self.state_pub.publish(st)
            return

        stale_limit = Duration(seconds=self.stale_timeout)
        if self.leader is None or self.traj is None:
            status, v, kappa = FollowerState.STATUS_WAITING, 0.0, 0.0
            st.leader_state_age = math.inf
        elif (now - self.leader_rx > stale_limit or now - self.traj_rx > Duration(seconds=2 * self.stale_timeout)
              or self.leader_age > self.stale_timeout):
            status, v, kappa = FollowerState.STATUS_COMM_LOST, 0.0, 0.0
            st.leader_state_age = (now - self.leader_rx).nanoseconds * 1e-9
            if self.status != FollowerState.STATUS_COMM_LOST:
                self.get_logger().error(
                    f'Leader data stale ({st.leader_state_age:.2f} s > {self.stale_timeout:.2f} s): STOP')
        else:
            out = follower_control(self.traj, (x, y, yaw), self.leader.distance_travelled,
                                   self.leader.linear_velocity, self.p, self.s_proj, self.v, dt,
                                   st.gap_ahead)
            self.s_proj = out.s_proj
            v, kappa = out.v, out.curvature
            st.along_track_error = out.along_error
            st.cross_track_error = out.cross_error
            st.reference.x, st.reference.y = out.reference[0], out.reference[1]
            st.leader_state_age = self.leader_age
            if out.reason in ('gap', 'cross_track'):
                status = FollowerState.STATUS_SAFETY_STOP
                if self.status != status:
                    self.get_logger().warn(
                        f'SAFETY STOP ({out.reason}): gap {st.gap_ahead:.2f} m, '
                        f'cross-track {out.cross_error:+.2f} m')
            elif out.reason == 'hold' or (v < 0.01 and self.leader.linear_velocity < 0.02):
                status = FollowerState.STATUS_HOLDING
            else:
                status = FollowerState.STATUS_TRACKING
            if self.status == FollowerState.STATUS_COMM_LOST:
                self.get_logger().info('Leader data restored: resuming')

        self.v = v
        self.status = status
        st.status = status
        st.cmd_linear_velocity = v
        st.cmd_curvature = kappa
        self._publish_cmd(v, kappa, now)
        self.state_pub.publish(st)


def main(args=None):
    rclpy.init(args=args)
    node = FollowerController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Best-effort stop command on shutdown.
        try:
            if node.active:
                node._publish_cmd(0.0, 0.0, node.get_clock().now())
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
