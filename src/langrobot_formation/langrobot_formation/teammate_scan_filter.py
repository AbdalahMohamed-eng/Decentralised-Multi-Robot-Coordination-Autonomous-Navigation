"""Remove teammate (follower) returns from the leader's LiDAR scan for SLAM.

The followers drive right behind the leader and the 360 deg LiDAR sees them. Fed to SLAM
Toolbox, they would be written into the shared map as a trail of phantom walls. Their poses
are known from /langrobot/follower_states, so beams ending inside ``mask_radius`` of a
follower are set to +inf (ignored by SLAM Toolbox).

Only SLAM uses the filtered scan. Nav2 costmaps keep the RAW scan, so the leader still treats
followers as real obstacles when planning and driving.

Teammate obstacle cloud: the LiDAR plane (~0.21 m) passes ABOVE the followers' 0.155 m
chassis, so the raw scan only sees each follower's 7 cm lidar_link cylinder. In Gazebo that let
the leader's MPPI drive into a follower when the column formed a loop. This node therefore also
publishes the followers' full footprints (sampled rectangles, 5 cm grid) as a PointCloud2 on
/leader/teammates_cloud. The leader's Nav2 costmaps use it as an extra observation source.
"""
import math

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformListener, TransformException

from langrobot_msgs.msg import FollowerState
from langrobot_formation.leader_state_publisher import yaw_from_quat


class TeammateScanFilter(Node):

    def __init__(self):
        super().__init__('teammate_scan_filter')
        self.frame = self.declare_parameter('global_frame', 'map').value
        # Until SLAM has processed its first scan the map frame does not exist; SLAM starts with
        # map == leader/odom, so the odom frame is used as a stand-in. Passing the scan unfiltered
        # instead would write the followers into the very first map update.
        self.fallback_frame = self.declare_parameter('fallback_frame', 'leader/odom').value
        self.mask_radius = self.declare_parameter('mask_radius', 0.35).value
        # Scans are held back until every expected follower has reported its pose.
        self.expected = int(self.declare_parameter('expected_followers', 6).value)
        # ...but never for longer than this: a follower that never reports must not starve SLAM.
        self.startup_timeout = float(self.declare_parameter('startup_timeout', 30.0).value)
        self.first_scan = None
        self.complete = False
        self.stale_after = float(self.declare_parameter('stale_after', 1.0).value)
        self.stale_margin = float(self.declare_parameter('stale_margin', 0.3).value)
        in_topic = self.declare_parameter('input_topic', '/leader/scan').value
        out_topic = self.declare_parameter('output_topic', '/leader/scan_filtered').value
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.followers = {}
        self.pub = self.create_publisher(LaserScan, out_topic, qos_profile_sensor_data)
        self.create_subscription(LaserScan, in_topic, self._on_scan, qos_profile_sensor_data)
        self.create_subscription(FollowerState, '/langrobot/follower_states', self._on_follower, 50)
        self.masked_total = 0
        self.fp_len = self.declare_parameter('footprint_length', 0.34).value
        self.fp_wid = self.declare_parameter('footprint_width', 0.20).value
        self.cloud_pub = self.create_publisher(PointCloud2, '/leader/teammates_cloud', 10)
        self.create_timer(0.1, self._publish_cloud)
        self.get_logger().info(f'{in_topic} -> {out_topic}, mask radius {self.mask_radius:.2f} m')

    def _on_follower(self, msg):
        self.followers[msg.robot_name] = (self.get_clock().now(), msg.pose.position.x, msg.pose.position.y)
        q = msg.pose.orientation
        self.yaws = getattr(self, 'yaws', {})
        self.yaws[msg.robot_name] = yaw_from_quat(q)

    def _publish_cloud(self):
        now = self.get_clock().now()
        pts = []
        step = 0.05
        for name, (t, x, y) in self.followers.items():
            yaw = getattr(self, 'yaws', {}).get(name, 0.0)
            c, s = math.cos(yaw), math.sin(yaw)
            # Navigation footprint of a silent teammate: kept, and enlarged by the uncertainty.
            grow = 2 * self.stale_margin if now - t > Duration(seconds=self.stale_after) else 0.0
            length, width = self.fp_len + grow, self.fp_wid + grow
            nl, nw = int(length / step) + 1, int(width / step) + 1
            for i in range(nl):
                for j in range(nw):
                    dx = -length / 2 + i * length / (nl - 1)
                    dy = -width / 2 + j * width / (nw - 1)
                    pts.append((x + c * dx - s * dy, y + s * dx + c * dy, 0.1))
        header = Header(stamp=now.to_msg(), frame_id=self.frame)
        self.cloud_pub.publish(point_cloud2.create_cloud_xyz32(header, pts))

    def _on_scan(self, scan):
        # Every follower must have reported once. One that later goes silent keeps its last known
        # position: it is still standing there, and withholding scans would freeze the leader's SLAM.
        pts = [(x, y) for (_, x, y) in self.followers.values()]
        now = self.get_clock().now()
        if len(pts) >= self.expected:
            self.complete = True
        if not self.complete:
            self.first_scan = self.first_scan or now
            if now - self.first_scan < Duration(seconds=self.startup_timeout):
                self.get_logger().warn(f'Only {len(pts)}/{self.expected} follower poses known: scan held back',
                                       throttle_duration_sec=5.0)
                return
            self.get_logger().error(f'{self.expected - len(pts)} follower(s) never reported: SLAM scans are '
                                    'released unmasked for them')
            self.complete = True
        if not pts:
            self.pub.publish(scan)
            return
        try:
            tf = self.tf_buffer.lookup_transform(self.frame, scan.header.frame_id, Time())
        except TransformException:
            try:
                tf = self.tf_buffer.lookup_transform(self.fallback_frame, scan.header.frame_id, Time())
            except TransformException:
                return  # cannot place the scan: drop it rather than map the followers
        ox, oy = tf.transform.translation.x, tf.transform.translation.y
        oyaw = yaw_from_quat(tf.transform.rotation)
        r2 = self.mask_radius ** 2
        # Only bother with followers within LiDAR range.
        pts = [(x, y) for (x, y) in pts if math.hypot(x - ox, y - oy) < scan.range_max + self.mask_radius]
        ranges = list(scan.ranges)
        masked = 0
        a = scan.angle_min
        for i, r in enumerate(ranges):
            if math.isfinite(r):
                ex = ox + r * math.cos(oyaw + a)
                ey = oy + r * math.sin(oyaw + a)
                for (fx, fy) in pts:
                    if (ex - fx) ** 2 + (ey - fy) ** 2 < r2:
                        ranges[i] = math.inf
                        masked += 1
                        break
            a += scan.angle_increment
        scan.ranges = ranges
        self.masked_total += masked
        self.pub.publish(scan)


def main(args=None):
    rclpy.init(args=args)
    node = TeammateScanFilter()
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
