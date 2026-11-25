"""Leader-side communication node.

Subscribes to the leader's odometry and Nav2's global plan, keeps a breadcrumb trail of
where the leader has actually driven, and broadcasts LeaderState at a fixed rate.
Everything is expressed in the leader's odom frame (the "formation frame"), which is
continuous (no SLAM jumps) -- followers track in that frame too.

Service ``~/set_enabled`` (std_srvs/SetBool) silences the broadcast to emulate a
communication loss.
"""
import math

import rclpy
import tf2_ros
from geometry_msgs.msg import PoseStamped
from langrobot_msgs.msg import LeaderState
from nav_msgs.msg import Odometry, Path
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from std_srvs.srv import SetBool

from .formation_core import TrailBuilder, clip
from .node_utils import declare_formation_params, yaw_from_quat


class LeaderStatePublisher(Node):
    def __init__(self):
        super().__init__('leader_state_publisher')
        self.p = declare_formation_params(self)
        self.declare_parameter('formation_frame', 'leader/odom')
        self.declare_parameter('odom_topic', '/leader/odom')
        self.declare_parameter('plan_topic', '/plan')
        self.declare_parameter('state_topic', '/formation/leader_state')
        self.declare_parameter('num_followers', 6)
        self.declare_parameter('publish_rate', 20.0)
        self.declare_parameter('trail_ds', 0.05)
        self.declare_parameter('plan_max_points', 60)

        self.frame = self.get_parameter('formation_frame').value
        n = int(self.get_parameter('num_followers').value)
        ds = float(self.get_parameter('trail_ds').value)
        # keep the full column length plus a margin behind the leader
        self.builder = TrailBuilder(ds, n * self.p.spacing + 2.0)
        self.plan_max = int(self.get_parameter('plan_max_points').value)

        self.odom = None
        self.plan = []          # list of (x, y) in formation frame
        self.seq = 0
        self.enabled = True

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.pub = self.create_publisher(LeaderState, self.get_parameter('state_topic').value, 10)
        self.create_subscription(Odometry, self.get_parameter('odom_topic').value, self.on_odom, 10)
        self.create_subscription(Path, self.get_parameter('plan_topic').value, self.on_plan, 10)
        self.create_service(SetBool, '~/set_enabled', self.on_enable)
        rate = float(self.get_parameter('publish_rate').value)
        self.create_timer(1.0 / rate, self.publish)
        self.get_logger().info(
            f'LeaderStatePublisher: frame={self.frame}, rate={rate} Hz, followers={n}, '
            f'trail={self.builder.tail_length:.1f} m')

    def on_enable(self, req, res):
        self.enabled = bool(req.data)
        res.success = True
        res.message = f'leader state broadcast {"enabled" if self.enabled else "DISABLED"}'
        self.get_logger().warn(res.message)
        return res

    def on_odom(self, msg: Odometry):
        self.odom = msg
        x, y = msg.pose.pose.position.x, msg.pose.pose.position.y
        if not self.builder.pts:
            self.builder.reset(x, y, yaw_from_quat(msg.pose.pose.orientation))
        self.builder.update(x, y, msg.twist.twist.linear.x)

    def on_plan(self, msg: Path):
        if not msg.poses:
            self.plan = []
            return
        src = msg.header.frame_id
        try:
            tf = self.tf_buffer.lookup_transform(self.frame, src, Time(),
                                                 timeout=Duration(seconds=0.05))
        except Exception as e:  # SLAM map->odom may not exist yet
            self.get_logger().warn(f'plan transform {src}->{self.frame} unavailable: {e}',
                                   throttle_duration_sec=5.0)
            return
        t = tf.transform.translation
        yaw = yaw_from_quat(tf.transform.rotation)
        c, s = math.cos(yaw), math.sin(yaw)
        step = max(1, len(msg.poses) // self.plan_max)
        self.plan = [(t.x + c * ps.pose.position.x - s * ps.pose.position.y,
                      t.y + s * ps.pose.position.x + c * ps.pose.position.y)
                     for ps in msg.poses[::step]]

    def _path(self, pts, stamp):
        path = Path()
        path.header.frame_id = self.frame
        path.header.stamp = stamp
        for (x, y) in pts:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        return path

    def publish(self):
        if self.odom is None or not self.enabled or not self.builder.pts:
            return
        o = self.odom
        now = self.get_clock().now().to_msg()
        msg = LeaderState()
        msg.header.stamp = now
        msg.header.frame_id = self.frame
        self.seq += 1
        msg.seq = self.seq
        msg.pose = o.pose.pose
        msg.twist = o.twist.twist
        v, w = o.twist.twist.linear.x, o.twist.twist.angular.z
        msg.steering_angle = float(clip(math.atan2(self.p.wheelbase * w, v), -self.p.max_steering,
                                        self.p.max_steering)) if abs(v) > 0.05 else 0.0
        msg.trail = self._path(self.builder.pts, now)
        msg.plan = self._path(self.plan, now)
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = LeaderStatePublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
