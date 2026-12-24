#!/usr/bin/env python3
"""Depth camera -> LaserScan for sensor:=rgbd (config/sensors.yaml). Thin node; the conversion is depthscan.depth_to_scan.

  in : depth        sensor_msgs/Image (32FC1 [m] or 16UC1 [mm], e.g. RealSense aligned or raw depth)
       camera_info  sensor_msgs/CameraInfo of that picture, only with camera_info:=true (a real camera)
  out: scan         sensor_msgs/LaserScan, stamped with the image time and the scan frame (x forward)
Parameters: scan_frame, fov, height, obstacle_height [low, high], range [min, max], pitch (default 0);
  min_pixels, floor_slack_deg   for a camera that makes errors, see depthscan.depth_to_scan
  camera_info                   true: every picture is first brought into the ideal shape with the lens data (calibration.py); no scan before they came
  image                         [width, height] of that ideal picture
  max_rate_hz                   10: no more pictures a second become a scan; a real camera sends 30, and SLAM, costmaps and supervisor would get each of them
  noise_seed                    simulation only, >= 0: adds the errors of a real camera (camera_noise.py) with the values noise.*
A picture of another encoding or without usable lens data is refused (error once per 5 s, no scan): the ultrasonic supervisor then stops the robot,
because its required scan is missing. No picture at all for 5 s is an error in the log too, with the name of the topic."""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, LaserScan

import calibration
import camera_noise
import depthscan

SILENCE_S = 5.0          # [s] so long without a picture is an error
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
        self.robust = dict(min_pixels=int(d('min_pixels', 1).value), floor_slack=math.tan(math.radians(float(d('floor_slack_deg', 0.0).value))))
        self.with_info = bool(d('camera_info', False).value)
        self.want = calibration.ideal(*[int(v) for v in d('image', [320, 200]).value], self.fov)
        self.real, self.table = None, None
        self.seed, self.number = int(d('noise_seed', -1).value), 0
        n = camera_noise.Noise()
        self.noise = camera_noise.Noise(**{k: type(v)(d(f'noise.{k}', v).value) for k, v in vars(n).items()})
        self.last_error = -10.0
        self.pub = self.create_publisher(LaserScan, 'scan', qos_profile_sensor_data)
        self.create_subscription(Image, 'depth', self.on_image, qos_profile_sensor_data)
        if self.with_info:
            self.create_subscription(CameraInfo, 'camera_info', self.on_info, qos_profile_sensor_data)
        self.shortest, self.last = 1.0 / float(d('max_rate_hz', 10.0).value), -math.inf
        self.heard = False
        self.create_timer(SILENCE_S, self.say_silence)

    def say_silence(self):
        """A wrong topic name or a driver that does not run gives no error by itself: the robot would stand still without a reason in the log."""
        if not self.heard:
            self.get_logger().error(f'no depth picture on {self.resolve_topic_name("depth")} for {SILENCE_S:.0f} s: no scan, the robot stands still')
        self.heard = False

    def refuse(self, why):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.last_error >= 5.0:
            self.last_error = now
            self.get_logger().error(f'{why}: no scan published')

    def on_info(self, msg):
        try:
            real = calibration.from_info(msg.width, msg.height, msg.k, msg.d, msg.distortion_model)
        except ValueError as e:
            self.real = self.table = None
            return self.refuse(str(e))
        if real != self.real:
            self.real, self.table = real, calibration.lookup(real, self.want)
            self.get_logger().info(f'lens data: {real.w} x {real.h}, {math.degrees(calibration.fov(real)):.1f} deg wide, '
                                   f'covers {100 * calibration.covered(self.table):.0f} % of the picture that is expected')

    def on_image(self, msg):
        self.heard = True
        if msg.encoding not in ENCODINGS or msg.is_bigendian:
            return self.refuse(f'depth image encoding {msg.encoding!r} not supported')
        if self.with_info and (self.real is None or (msg.width, msg.height) != (self.real.w, self.real.h)):
            return self.refuse(f'no lens data on {self.resolve_topic_name("camera_info")}' if self.real is None else
                               f'lens data are for {self.real.w} x {self.real.h}, the picture has {msg.width} x {msg.height}')
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if 0 < t - self.last < 0.9 * self.shortest:
            return
        self.last = t
        kind, scale = ENCODINGS[msg.encoding]
        size = np.dtype(kind).itemsize
        img = np.frombuffer(bytes(msg.data), kind).reshape(msg.height, msg.step // size)[:, :msg.width] * scale
        if self.with_info:
            img = calibration.nearest(img, self.table)
        if self.seed >= 0:
            self.number += 1
            img = camera_noise.disturb(img, self.fov, self.noise, self.seed, self.number)
        ranges = depthscan.depth_to_scan(img, self.fov, self.height, self.obstacle, self.range, self.pitch, **self.robust)
        a, inc = depthscan.angles(img.shape[1], self.fov)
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
