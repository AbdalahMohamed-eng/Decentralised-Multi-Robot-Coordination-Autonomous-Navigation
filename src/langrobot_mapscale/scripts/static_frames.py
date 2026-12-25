#!/usr/bin/env python3
"""Publishes the fixed frames of a launch (where each robot started in the map, where the lens of its camera sits) from one process.

Before 2026-12-24 every frame had a static_transform_publisher of its own: 14 processes for seven D455 robots. Fast DDS takes at most 100 participants on
one computer; above that not only the surplus ones are deaf, the clock stops arriving at most of the others (n7_pictures_ware1_nostart1 and 2,
docs/TEST_RESULTS.md 5bv).

Parameters: parents, children (names of the frames), poses (x, y, z, yaw of each child in its parent, one after the other). Publishes /tf_static.
guard_robots: the robots whose SLAM runs on this computer; slam_guard.py watches them in this process until the mission starts (out_dir: its report)."""
import math

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster

from slam_guard import SlamGuard


class StaticFrames(Node):
    def __init__(self):
        super().__init__('static_frames')
        parents = self.declare_parameter('parents', ['']).value
        children = self.declare_parameter('children', ['']).value
        poses = self.declare_parameter('poses', [0.0]).value
        if len(parents) != len(children) or len(poses) != 4 * len(parents):
            raise ValueError(f'{len(parents)} parents, {len(children)} children and {len(poses)} numbers do not fit together (4 numbers per frame)')
        self.guard_robots = [r for r in self.declare_parameter('guard_robots', ['']).value if r]
        self.guard_dir = self.declare_parameter('out_dir', '~/.ros/langrobot_mapscale').value
        self.out = StaticTransformBroadcaster(self)
        self.out.sendTransform([self.frame(p, c, *poses[4 * i:4 * i + 4]) for i, (p, c) in enumerate(zip(parents, children, strict=True))])
        self.get_logger().info(f'{len(children)} fixed frames: {", ".join(children)}')

    def frame(self, parent, child, x, y, z, yaw):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = parent, child
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = x, y, z
        t.transform.rotation.z, t.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return t


def main():
    rclpy.init()
    executor, node = SingleThreadedExecutor(), StaticFrames()
    executor.add_node(node)
    if node.guard_robots:
        executor.add_node(SlamGuard(node.guard_robots, node.guard_dir))
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
