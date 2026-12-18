"""Merge the team maps into /langrobot/merged_map (frame `map`), using known start poses.

Parameters: leaders (namespaces); starts (flat x, y, yaw per leader: its start pose relative to
team 1's leader); rate [Hz].
"""
import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from langrobot_mapping.mapping_logic import merge

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class MapMerge(Node):

    def __init__(self):
        super().__init__('map_merge')
        leaders = list(self.declare_parameter('leaders', ['leader']).value)
        starts = list(self.declare_parameter('starts', [0.0, 0.0, 0.0]).value)
        if len(starts) != 3 * len(leaders):
            raise ValueError('starts needs x, y, yaw for every leader')
        self.frames = {ns: tuple(starts[3 * i:3 * i + 3]) for i, ns in enumerate(leaders)}
        self.maps = {}
        self.pub = self.create_publisher(OccupancyGrid, '/langrobot/merged_map', LATCHED)
        for ns in leaders:
            self.create_subscription(OccupancyGrid, f'/{ns}/map', lambda m, ns=ns: self.maps.__setitem__(ns, m),
                                     LATCHED)
        self.create_timer(1.0 / self.declare_parameter('rate', 1.0).value, self._publish)

    def _publish(self):
        if not self.maps:
            return
        res = next(iter(self.maps.values())).info.resolution
        items = []
        for ns, m in self.maps.items():
            o = m.info.origin.position
            data = np.array(m.data, np.int8).reshape(m.info.height, m.info.width)
            items.append((data, m.info.resolution, (o.x, o.y), self.frames[ns]))
        data, (ox, oy) = merge(items, res)
        out = OccupancyGrid()
        out.header.frame_id = 'map'
        out.header.stamp = self.get_clock().now().to_msg()
        out.info.resolution = res
        out.info.height, out.info.width = data.shape
        out.info.origin.position.x, out.info.origin.position.y = ox, oy
        out.info.origin.orientation.w = math.cos(0.0)
        out.data = data.ravel().tolist()
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = MapMerge()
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
