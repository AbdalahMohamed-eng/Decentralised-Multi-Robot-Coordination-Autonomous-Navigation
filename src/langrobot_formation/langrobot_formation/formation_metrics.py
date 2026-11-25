"""Passive monitor: measures formation error and inter-robot distances and writes a CSV.

Run it while a scenario executes; Ctrl-C prints a summary. Poses of the followers are
taken from their own odometry mapped into the leader's odom frame with the known spawn
offsets, the spacing error is measured against the leader's executed trail.
"""
import csv
import math
import os
import time

import rclpy
from langrobot_msgs.msg import LeaderState
from nav_msgs.msg import Odometry
from rclpy.node import Node

from .formation_core import Trail



class Metrics(Node):
    def __init__(self):
        super().__init__('formation_metrics')
        self.declare_parameter('num_followers', 6)
        self.declare_parameter('spacing', 0.8)
        self.declare_parameter('collision_distance', 0.34)   # ~ chassis length
        self.declare_parameter('output_dir', os.path.expanduser('~/langrobot_results'))
        n = int(self.get_parameter('num_followers').value)
        self.n = n
        self.spacing = float(self.get_parameter('spacing').value)
        self.coll = float(self.get_parameter('collision_distance').value)
        self.names = ['leader'] + [f'follower_{i}' for i in range(1, n + 1)]
        # follower i is spawned i*spacing behind the leader (same convention as the launch file)
        self.off = {nm: (-i * self.spacing, 0.0, 0.0) for i, nm in enumerate(self.names)}
        self.pose = {}
        self.trail = None
        for nm in self.names:
            self.create_subscription(Odometry, f'/{nm}/odom', lambda m, nm=nm: self.on_odom(nm, m), 10)
        self.create_subscription(LeaderState, '/formation/leader_state', self.on_leader, 10)
        d = self.get_parameter('output_dir').value
        os.makedirs(d, exist_ok=True)
        self.path = os.path.join(d, time.strftime('formation_%Y%m%d_%H%M%S.csv'))
        self.f = open(self.path, 'w', newline='')
        self.w = csv.writer(self.f)
        self.w.writerow(['t'] + [f'e_s_{i}' for i in range(1, n + 1)] +
                        [f'cross_{i}' for i in range(1, n + 1)] +
                        [f'dist_{i}' for i in range(1, n + 1)])
        self.maxe = 0.0
        self.maxx = 0.0
        self.mind = float('inf')
        self.samples = 0
        self.create_timer(0.1, self.sample)
        self.get_logger().info(f'writing {self.path}')

    def on_odom(self, nm, m):
        x0, y0, yaw0 = self.off[nm]
        x, y = m.pose.pose.position.x, m.pose.pose.position.y
        c, s = math.cos(yaw0), math.sin(yaw0)
        self.pose[nm] = (x0 + c * x - s * y, y0 + s * x + c * y)

    def on_leader(self, m):
        self.trail = Trail([(p.pose.position.x, p.pose.position.y) for p in m.trail.poses])

    def sample(self):
        if self.trail is None or len(self.pose) < len(self.names):
            return
        es, cs, ds = [], [], []
        for i in range(1, self.n + 1):
            x, y = self.pose[self.names[i]]
            s, cross = self.trail.project(x, y)
            es.append(s - i * self.spacing)
            cs.append(cross)
            ds.append(math.dist(self.pose[self.names[i - 1]], (x, y)))
        self.maxe = max(self.maxe, max(abs(e) for e in es))
        self.maxx = max(self.maxx, max(cs))
        self.mind = min(self.mind, min(ds))
        self.samples += 1
        self.w.writerow([f'{self.get_clock().now().nanoseconds * 1e-9:.2f}'] +
                        [f'{v:.4f}' for v in es + cs + ds])

    def summary(self):
        return (f'samples={self.samples} max|spacing error|={self.maxe:.3f} m '
                f'max cross-track={self.maxx:.3f} m min consecutive distance={self.mind:.3f} m '
                f'collision(<{self.coll} m)={self.mind < self.coll}')


def main(args=None):
    rclpy.init(args=args)
    node = Metrics()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        print(node.summary())
        node.f.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
