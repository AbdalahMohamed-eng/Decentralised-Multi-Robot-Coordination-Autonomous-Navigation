"""teammate_scan_filter for k > 1: a leader masks and avoids ALL other robots, not only its column.

TeammateScanFilter (langrobot_formation, unchanged) listens to one follower_states topic. This
subclass also listens to the other teams' leader and follower states. It also fixes the start-up
fallback for teams that did not start at the `map` origin: until that team's SLAM publishes
<leader>/map -> <leader>/odom, the odom frame is offset from `map` by the team's start pose.

The robots' start poses are known (decision D4), so their footprints are masked from the first scan.
Without this the followers, which report no pose until AMCL has a map, would be mapped as walls.

Parameters in addition: team_start [x, y, yaw], known_names and known_starts (flat x, y, yaw in
`map`) of the other robots, extra_leader_topics, extra_follower_topics.
"""
import math

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.executors import ExternalShutdownException

from langrobot_formation.teammate_scan_filter import TeammateScanFilter
from langrobot_msgs.msg import FollowerState, LeaderState

from langrobot_mapping.mapping_logic import compose


class _StartFrame:
    """tf buffer whose lookups into the fallback frame are expressed in `map` (team start applied)."""

    def __init__(self, buffer, fallback, start):
        self.buffer, self.fallback, self.start = buffer, fallback, start

    def lookup_transform(self, target, source, time):
        tf = self.buffer.lookup_transform(target, source, time)
        if target != self.fallback:
            return tf
        t, q = tf.transform.translation, tf.transform.rotation
        x, y, yaw = compose(self.start, (t.x, t.y, 2 * math.atan2(q.z, q.w)))
        out = TransformStamped()
        out.transform.translation.x, out.transform.translation.y = x, y
        out.transform.rotation.z, out.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return out


class TeamObstacles(TeammateScanFilter):

    def __init__(self):
        super().__init__()
        start = tuple(self.declare_parameter('team_start', [0.0, 0.0, 0.0]).value)
        self.tf_buffer = _StartFrame(self.tf_buffer, self.fallback_frame, start)
        for topic in self.declare_parameter('extra_follower_topics', ['']).value:
            if topic:
                self.create_subscription(FollowerState, topic, self._on_follower, 50)
        for topic in self.declare_parameter('extra_leader_topics', ['']).value:
            if topic:
                self.create_subscription(LeaderState, topic, self._on_other_leader, 10)
        names = self.declare_parameter('known_names', ['']).value
        poses = self.declare_parameter('known_starts', [0.0]).value
        now = self.get_clock().now()
        self.yaws = getattr(self, 'yaws', {})
        for i, name in enumerate(n for n in names if n):
            self.followers[name] = (now, poses[3 * i], poses[3 * i + 1])
            self.yaws[name] = poses[3 * i + 2]

    def _on_other_leader(self, m):
        name = f'leader_id_{m.robot_id}'
        self.followers[name] = (self.get_clock().now(), m.pose.position.x, m.pose.position.y)
        self.yaws = getattr(self, 'yaws', {})
        q = m.pose.orientation
        self.yaws[name] = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def main(args=None):
    rclpy.init(args=args)
    node = TeamObstacles()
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
