#!/usr/bin/env python3
"""Depth camera -> LaserScan for sensor:=rgbd (config/sensors.yaml). Thin node; the conversion is depthscan.depth_to_scan.

  in : depth  sensor_msgs/Image (32FC1 [m] or 16UC1 [mm], e.g. RealSense aligned or raw depth)
  out: scan   sensor_msgs/LaserScan, stamped with the image time and the scan frame (x forward)
Parameters: scan_frame, fov, height, obstacle_height [low, high], range [min, max], pitch (default 0).
An image of another encoding is refused (error once per 5 s, no scan): the ultrasonic supervisor then stops the robot,
because its required scan is missing."""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan

import depthscan

ENCODINGS = {'32FC1': (np.float32, 1.0), '16UC1': (np.uint16, 0.001), 'mono16': (np.uint16, 0.001)}


class DepthScan(Node):

    def __init__(self):
        super().__init__('depth_scan')
        d = self.declare_parameter
        self.frame = str(d('scan_frame', 'camera_link').value)
        self.fov, self.height = float(d('fov', 1.5184).value), float(d('height', 0.1194).value)
        self.obstacle = [float(v) for v in d('obstacle_height', [0.04, 0.40]).value]
        self.range = [float(v) for v in d('range', [0.3, 6.0]).value]
        self.pitch = float(d('pitch', 0.0).value)
        if not 0.1 < self.fov < 3.0 or not 0 <= self.range[0] < self.range[1] or not self.obstacle[0] < self.obstacle[1]:
            raise ValueError('depth_scan: fov, range or obstacle_height out of range')
        self.last_error = -10.0
        self.pub = self.create_publisher(LaserScan, 'scan', qos_profile_sensor_data)
        self.create_subscription(Image, 'depth', self.on_image, qos_profile_sensor_data)

    def on_image(self, msg):
        if msg.encoding not in ENCODINGS or msg.is_bigendian:
            now = self.get_clock().now().nanoseconds * 1e-9
            if now - self.last_error >= 5.0:
                self.last_error = now
                self.get_logger().error(f'depth image encoding {msg.encoding!r} not supported: no scan published')
            return
        kind, scale = ENCODINGS[msg.encoding]
        size = np.dtype(kind).itemsize
        img = np.frombuffer(bytes(msg.data), kind).reshape(msg.height, msg.step // size)[:, :msg.width] * scale
        ranges = depthscan.depth_to_scan(img, self.fov, self.height, self.obstacle, self.range, self.pitch)
        a, inc = depthscan.angles(msg.width, self.fov)
        s = LaserScan()
        s.header.stamp, s.header.frame_id = msg.header.stamp, self.frame
        s.angle_min, s.angle_max, s.angle_increment = float(a[0]), float(a[-1]), float(inc)
        s.range_min, s.range_max = self.range
        s.ranges = ranges.astype(np.float32).tolist()
        self.pub.publish(s)


def main():
    rclpy.init()
    try:
        rclpy.spin(DepthScan())
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
