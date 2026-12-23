"""Simulated external positioning for the followers (UWB / RTK / motion-capture stand-in).

WHY: followers have no exteroceptive sensors. With wheel odometry alone, the Gazebo test
(TEST E, odometry mode) showed drift growing to 0.04-0.25 m after ~30 m (wheel slip in turns).
That is too much for 0.46 m bumper-to-bumper gaps and produced a follower-follower contact.

WHAT: like AMCL, this node publishes a slowly corrected map -> <ns>/odom transform so that
map -> <ns>/base_footprint matches a noisy absolute fix:
    fix (world)  = Gazebo model pose + N(0, noise_xy), N(0, noise_yaw)   (rate Hz)
    map->odom    = low-pass( fix_in_map * inverse(odom->base_footprint) )
Wheel odometry still provides the high-rate motion between fixes. The correction goes out as
TF (for RViz) and as /langrobot/<ns>/map_to_odom (geometry_msgs/TransformStamped) for the
follower controllers, which avoid Python TF listeners for CPU reasons.

NOT GROUND TRUTH: noise is added before use. The followers' controllers only see TF, so
they work the same with a real positioning system. The leader does not use this; it localizes
with its LiDAR through SLAM Toolbox.
"""
import math
import random
import secrets

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from tf2_msgs.msg import TFMessage
from tf2_ros import TransformBroadcaster

from langrobot_formation.leader_state_publisher import yaw_from_quat
from langrobot_formation.trajectory import wrap_angle


def noise_generators(robots, seed):
    """One random stream per robot, so the order in which robots are served cannot change the noise."""
    return {ns: random.Random(f'{seed}|{ns}') for ns in robots}


class SimPositioning(Node):

    def __init__(self):
        super().__init__('sim_positioning')
        self.robots = list(self.declare_parameter('robots', [f'follower_{i}' for i in range(1, 7)]).value)
        lx, ly, lyaw = self.declare_parameter('leader_spawn', [0.0, 0.0, 0.0]).value
        self.origin = (float(lx), float(ly), float(lyaw))  # map frame = leader start pose in world
        self.noise_xy = self.declare_parameter('noise_xy', 0.02).value
        self.noise_yaw = self.declare_parameter('noise_yaw', 0.01).value
        self.alpha = self.declare_parameter('filter_alpha', 0.2).value
        rate = self.declare_parameter('rate', 10.0).value
        # seed < 0: a fresh random seed for this session; the parameter then holds the seed really used.
        self.seed = int(self.declare_parameter('seed', -1).value)
        if self.seed < 0:
            self.seed = secrets.randbelow(2 ** 31)
            self.set_parameters([Parameter('seed', Parameter.Type.INTEGER, self.seed)])
        self.rng = noise_generators(self.robots, self.seed)
        self.frame = self.declare_parameter('global_frame', 'map').value
        self.br = TransformBroadcaster(self)
        self.gt = {}
        self.odom = {}
        self.map_odom = {}
        self.pubs = {ns: self.create_publisher(TransformStamped, f'/langrobot/{ns}/map_to_odom', 10)
                     for ns in self.robots}
        for ns in self.robots:
            self.create_subscription(Odometry, f'/{ns}/odom', lambda m, ns=ns: self._on_odom(ns, m), 20)
        self.create_subscription(TFMessage, '/langrobot/ground_truth', self._on_gt, 10)
        self.create_timer(1.0 / rate, self._on_timer)
        # Re-broadcast at 20 Hz so TF lookups (RViz, leader nodes) never go stale.
        self.create_timer(0.05, self._broadcast)
        self.get_logger().info(
            f'Simulated positioning for {self.robots}: noise {self.noise_xy:.3f} m / '
            f'{self.noise_yaw:.3f} rad, {rate:.0f} Hz, filter alpha {self.alpha}, noise seed {self.seed}')

    def _on_gt(self, msg):
        for t in msg.transforms:
            if t.child_frame_id in self.robots:
                self.gt[t.child_frame_id] = (t.transform.translation.x, t.transform.translation.y,
                                             yaw_from_quat(t.transform.rotation))

    def _on_odom(self, ns, m):
        p = m.pose.pose
        self.odom[ns] = (p.position.x, p.position.y, yaw_from_quat(p.orientation))

    def _world_to_map(self, x, y, yaw):
        ox, oy, oyaw = self.origin
        c, s = math.cos(-oyaw), math.sin(-oyaw)
        dx, dy = x - ox, y - oy
        return c * dx - s * dy, s * dx + c * dy, wrap_angle(yaw - oyaw)

    def _on_timer(self):
        for ns in self.robots:
            if ns not in self.gt or ns not in self.odom:
                continue
            gx, gy, gyaw = self.gt[ns]
            rng = self.rng[ns]
            mx, my, myaw = self._world_to_map(gx + rng.gauss(0, self.noise_xy),
                                              gy + rng.gauss(0, self.noise_xy),
                                              gyaw + rng.gauss(0, self.noise_yaw))
            ox, oy, oyaw = self.odom[ns]
            # map->odom = map->base * inverse(odom->base)
            tyaw = wrap_angle(myaw - oyaw)
            tx = mx - (math.cos(tyaw) * ox - math.sin(tyaw) * oy)
            ty = my - (math.sin(tyaw) * ox + math.cos(tyaw) * oy)
            if ns not in self.map_odom:
                self.map_odom[ns] = (tx, ty, tyaw)
            else:
                px, py, pyaw = self.map_odom[ns]
                a = self.alpha
                self.map_odom[ns] = (px + a * (tx - px), py + a * (ty - py),
                                     wrap_angle(pyaw + a * wrap_angle(tyaw - pyaw)))

    def _broadcast(self):
        now = self.get_clock().now().to_msg()
        out = []
        for ns, (x, y, yaw) in self.map_odom.items():
            t = TransformStamped()
            t.header.stamp = now
            t.header.frame_id = self.frame
            t.child_frame_id = f'{ns}/odom'
            t.transform.translation.x, t.transform.translation.y = x, y
            t.transform.rotation.z, t.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            out.append(t)
            self.pubs[ns].publish(t)
        if out:
            self.br.sendTransform(out)


def main(args=None):
    rclpy.init(args=args)
    node = SimPositioning()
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
