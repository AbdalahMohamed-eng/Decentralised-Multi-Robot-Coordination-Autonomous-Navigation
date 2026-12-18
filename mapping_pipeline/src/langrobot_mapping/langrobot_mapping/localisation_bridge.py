"""AMCL -> follower controller: publish /langrobot/<ns>/map_to_odom (frame `map`) for one follower.

The follower controller already reads this topic in `external` localisation mode, so it is unchanged.
It stops publishing when the scan is stale or AMCL is uncertain; the controller then stops the robot.
No TF is broadcast here: AMCL already broadcasts <leader>/map -> <ns>/odom, and <ns>/odom must keep
a single parent.

map->odom = team_start o (leader_map->base from amcl_pose) o inverse(odom->base at that stamp).
"""
import math
from collections import deque

import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from langrobot_mapping.mapping_logic import compose, inverse, localisation_ok

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def pose_of(p):
    q = p.orientation
    return (p.position.x, p.position.y,
            math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class LocalisationBridge(Node):

    def __init__(self):
        super().__init__('localisation_bridge')
        self.robot = self.declare_parameter('robot', 'follower_1').value
        self.team_start = tuple(self.declare_parameter('team_start', [0.0, 0.0, 0.0]).value)
        self.odom = deque(maxlen=200)      # (stamp, pose)
        self.correction, self.cov, self.scan_time = None, None, None
        self.pending = None                # AMCL pose not yet turned into a correction
        self.create_subscription(Odometry, f'/{self.robot}/odom',
                                 lambda m: self.odom.append((seconds(m.header.stamp), pose_of(m.pose.pose))), 20)
        self.create_subscription(LaserScan, f'/{self.robot}/scan', self._scan, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, f'/{self.robot}/amcl_pose', self._amcl, LATCHED)
        self.pub = self.create_publisher(TransformStamped, f'/langrobot/{self.robot}/map_to_odom', 10)
        self.create_timer(0.05, self._publish)

    def _scan(self, m):
        self.scan_time = seconds(m.header.stamp)

    def _amcl(self, m):
        # A standing robot gets ONE amcl_pose, possibly before the first odometry: keep it until then.
        self.pending = m
        self._use_amcl()

    def _use_amcl(self):
        if self.pending is None or not self.odom:
            return
        m, self.pending = self.pending, None
        stamp = seconds(m.header.stamp)
        base = min(self.odom, key=lambda s: abs(s[0] - stamp))[1]     # odometry at the AMCL stamp
        self.correction = compose(compose(self.team_start, pose_of(m.pose.pose)), inverse(base))
        c = m.pose.covariance
        self.cov = (c[0], c[7], c[35])

    def _publish(self):
        self._use_amcl()
        if self.correction is None:
            self.get_logger().warn(f'no correction yet: waiting for amcl_pose ({len(self.odom)} odometry messages)',
                                   throttle_duration_sec=10.0)
            return
        now = self.get_clock().now()
        age = None if self.scan_time is None else now.nanoseconds * 1e-9 - self.scan_time
        if not localisation_ok(age, *self.cov):
            self.get_logger().warn(f'correction withheld: scan age {age}, covariance {self.cov}',
                                   throttle_duration_sec=10.0)
            return
        t = TransformStamped()
        t.header.stamp = now.to_msg()
        t.header.frame_id = 'map'
        t.child_frame_id = f'{self.robot}/odom'
        x, y, yaw = self.correction
        t.transform.translation.x, t.transform.translation.y = x, y
        t.transform.rotation.z, t.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.pub.publish(t)


def main(args=None):
    rclpy.init(args=args)
    node = LocalisationBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:          # shutdown can also surface as RCLError
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
