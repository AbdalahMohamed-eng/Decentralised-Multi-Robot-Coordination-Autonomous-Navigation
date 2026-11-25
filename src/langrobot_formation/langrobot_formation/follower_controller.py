"""Follower motion controller (one instance per follower, run inside its namespace).

Inputs : /formation/leader_state (LeaderState), <ns>/odom (own odometry),
         optionally the state of the robot ahead (Odometry) for the spacing safety limit.
Outputs: <ns>/cmd_vel_stamped (TwistStamped) -> ackermann_steering_controller reference,
         <ns>/formation/state (Odometry in the formation frame) for the robot behind.

Control law: see formation_core.FollowerController.
"""
import math

import rclpy
from geometry_msgs.msg import TwistStamped
from langrobot_msgs.msg import LeaderState
from nav_msgs.msg import Odometry
from rclpy.node import Node

from .formation_core import FollowerController, Trail
from .node_utils import declare_formation_params, quat_from_yaw, yaw_from_quat


class FollowerNode(Node):
    def __init__(self):
        super().__init__('follower_controller')
        self.p = declare_formation_params(self)
        self.declare_parameter('robot_name', 'follower_1')
        self.declare_parameter('slot', 1)
        self.declare_parameter('state_topic', '/formation/leader_state')
        self.declare_parameter('predecessor_topic', '')   # '' => the robot ahead is the leader
        self.declare_parameter('control_rate', 20.0)
        # spawn pose of this robot expressed in the leader's odom frame
        self.declare_parameter('spawn_x', 0.0)
        self.declare_parameter('spawn_y', 0.0)
        self.declare_parameter('spawn_yaw', 0.0)

        self.name_ = self.get_parameter('robot_name').value
        self.slot = int(self.get_parameter('slot').value)
        self.x0 = float(self.get_parameter('spawn_x').value)
        self.y0 = float(self.get_parameter('spawn_y').value)
        self.yaw0 = float(self.get_parameter('spawn_yaw').value)
        self.ctrl = FollowerController(self.p, self.slot)

        self.trail = None
        self.v_leader = 0.0
        self.leader_xy = None
        self.frame = 'leader/odom'
        self.last_rx = None
        self.last_seq = None
        self.pose = None            # (x, y, yaw) in the formation frame
        self.ahead_xy = None
        self.t_prev = None

        pred = self.get_parameter('predecessor_topic').value
        self.create_subscription(LeaderState, self.get_parameter('state_topic').value,
                                 self.on_leader, 10)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        if pred:
            self.create_subscription(Odometry, pred, self.on_pred, 10)
        self.cmd_pub = self.create_publisher(TwistStamped, 'cmd_vel_stamped', 10)
        self.state_pub = self.create_publisher(Odometry, 'formation/state', 10)
        rate = float(self.get_parameter('control_rate').value)
        self.create_timer(1.0 / rate, self.loop)
        self.get_logger().info(f'{self.name_}: slot {self.slot}, spacing {self.p.spacing} m, '
                               f'timeout {self.p.comm_timeout} s, rate {rate} Hz')

    # ---- callbacks -------------------------------------------------------------------
    def on_leader(self, msg: LeaderState):
        if self.last_seq is not None and msg.seq != self.last_seq + 1:
            self.get_logger().warn(f'leader message gap: {self.last_seq} -> {msg.seq}',
                                   throttle_duration_sec=2.0)
        self.last_seq = msg.seq
        self.last_rx = self.get_clock().now()
        self.frame = msg.header.frame_id
        self.trail = Trail([(ps.pose.position.x, ps.pose.position.y) for ps in msg.trail.poses])
        self.v_leader = msg.twist.linear.x
        self.leader_xy = (msg.pose.position.x, msg.pose.position.y)

    def on_odom(self, msg: Odometry):
        x, y = msg.pose.pose.position.x, msg.pose.pose.position.y
        yaw = yaw_from_quat(msg.pose.pose.orientation)
        c, s = math.cos(self.yaw0), math.sin(self.yaw0)
        self.pose = (self.x0 + c * x - s * y, self.y0 + s * x + c * y, yaw + self.yaw0)
        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.frame
        out.child_frame_id = f'{self.name_}/base_footprint'
        out.pose.pose.position.x, out.pose.pose.position.y = self.pose[0], self.pose[1]
        qx, qy, qz, qw = quat_from_yaw(self.pose[2])
        out.pose.pose.orientation.x, out.pose.pose.orientation.y = qx, qy
        out.pose.pose.orientation.z, out.pose.pose.orientation.w = qz, qw
        out.twist = msg.twist
        self.state_pub.publish(out)

    def on_pred(self, msg: Odometry):
        self.ahead_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    # ---- control loop ----------------------------------------------------------------
    def loop(self):
        now = self.get_clock().now()
        if self.pose is None:
            return
        dt = 0.05 if self.t_prev is None else (now - self.t_prev).nanoseconds * 1e-9
        self.t_prev = now
        dt = min(max(dt, 1e-3), 0.2)

        stale = (self.last_rx is None or
                 (now - self.last_rx).nanoseconds * 1e-9 > self.p.comm_timeout)
        ahead = self.ahead_xy if self.get_parameter('predecessor_topic').value else self.leader_xy
        x, y, yaw = self.pose
        d = self.ctrl.step(dt, x, y, yaw, self.trail, self.v_leader, ahead, stale)

        cmd = TwistStamped()
        cmd.header.stamp = now.to_msg()
        cmd.header.frame_id = f'{self.name_}/base_footprint'
        cmd.twist.linear.x = float(d['v'])
        cmd.twist.angular.z = float(d['omega'])
        self.cmd_pub.publish(cmd)

        if d['state'] != 'ok':
            self.get_logger().warn(f"state={d['state']} v={d['v']:.2f}", throttle_duration_sec=2.0)
        else:
            self.get_logger().debug(f"e_s={d['e_s']:.3f} cross={d['cross']:.3f} v={d['v']:.2f} "
                                    f"delta={d['delta']:.3f}")


def main(args=None):
    rclpy.init(args=args)
    node = FollowerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # leave the robot in a safe state: zero speed command before exit
        try:
            stop = TwistStamped()
            stop.header.stamp = node.get_clock().now().to_msg()
            node.cmd_pub.publish(stop)
        except Exception:
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
