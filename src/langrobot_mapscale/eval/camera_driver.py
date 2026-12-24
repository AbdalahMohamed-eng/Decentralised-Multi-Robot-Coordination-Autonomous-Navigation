#!/usr/bin/env python3
"""Stands in for the driver of a real depth camera, so that the start of a physical robot with a camera can be tried against the simulation.

    camera_driver.py [--robot robot1] [--prefix /camera/camera] [--profile rgbd_mast] [--ros-args ...]        started by launch_split.sh with CAMERA_DRIVER=1

Takes the pictures of the simulated robot and publishes them under the topic names, in the units and with the lens data of a camera driver:
    <prefix>/depth/image_rect_raw                    16UC1, whole millimetres, 0 = no measurement, with the errors of camera_noise.py
    <prefix>/color/image_raw                         rgb8
    <prefix>/aligned_depth_to_color/image_raw        16UC1, exact
    camera_info beside each of them
The pictures are smaller than those of the simulation and not centred (rows cut off above, columns on the left), as with a real lens. Not covered: distortion,
blur, dropped pictures, the driver itself."""
import argparse
import math
import os
import sys

import numpy as np
import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'langrobot_mapscale'))
import camera_noise  # noqa: E402

CUT_TOP, CUT_LEFT = 0.05, 0.02      # share of the picture that is cut off
FAR_M = 20.0                        # a real camera still measures there, roughly; the simulated one says infinite beyond its range


def cut(a: np.ndarray) -> np.ndarray:
    return a[int(CUT_TOP * a.shape[0]):, int(CUT_LEFT * a.shape[1]):]


def lens(w: int, h: int, fov: float) -> CameraInfo:
    """Lens data of what cut() leaves of a w x h picture."""
    top, left, f = int(CUT_TOP * h), int(CUT_LEFT * w), w / 2 / math.tan(fov / 2)
    return CameraInfo(width=w - left, height=h - top, distortion_model='plumb_bob', d=[0.0] * 5,
                      k=[f, 0.0, w / 2 - left - 0.5, 0.0, f, h / 2 - top - 0.5, 0.0, 0.0, 1.0])


def millimetres(depth: np.ndarray) -> np.ndarray:
    d = np.where(np.isposinf(depth), FAR_M, np.where(np.isfinite(depth), depth, 0.0))
    return np.clip(np.rint(d * 1000), 0, 65535).astype(np.uint16)


class Driver(Node):

    def __init__(self, robot, prefix, prof):
        super().__init__('camera_driver')
        self.noise, self.number = camera_noise.Noise(**prof['noise']), 0
        front = next(iter(prof['color']['cameras']))
        for source, topic, fov, noisy in ((f'/{robot}/depth', 'depth/image_rect_raw', prof['fov'], True),
                                          (f'/{robot}/color_{front}/image', 'color/image_raw', prof['color']['fov'], False),
                                          (f'/{robot}/color_{front}/depth_image', 'aligned_depth_to_color/image_raw', prof['color']['fov'], False)):
            picture = self.create_publisher(Image, f'{prefix}/{topic}', qos_profile_sensor_data)
            info = self.create_publisher(CameraInfo, f'{prefix}/{topic.rsplit("/", 1)[0]}/camera_info', qos_profile_sensor_data)
            self.create_subscription(Image, source, lambda m, p=picture, i=info, f=float(fov), n=noisy: self.on_picture(m, p, i, f, n), qos_profile_sensor_data)

    def on_picture(self, m, picture, info, fov, noisy):
        colour = m.encoding == 'rgb8'
        a = np.frombuffer(bytes(m.data), np.uint8 if colour else np.float32).reshape(m.height, -1)
        a = a[:, :m.width * 3].reshape(m.height, m.width, 3) if colour else a[:, :m.width]
        if noisy:
            self.number += 1
            a = camera_noise.disturb(a, fov, self.noise, 1, self.number)
        a = np.ascontiguousarray(cut(a if colour else millimetres(a)))
        out = Image(height=a.shape[0], width=a.shape[1], encoding='rgb8' if colour else '16UC1', step=a.shape[1] * (3 if colour else 2), data=a.tobytes())
        data = lens(m.width, m.height, fov)
        out.header.stamp = data.header.stamp = m.header.stamp
        out.header.frame_id = data.header.frame_id = 'camera_optical_frame'
        info.publish(data)
        picture.publish(out)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--robot', default='robot1')
    ap.add_argument('--prefix', default='/camera/camera')
    ap.add_argument('--profile', default='rgbd_mast')
    a, ros = ap.parse_known_args()
    with open(os.path.join(HERE, '..', 'config', 'sensors.yaml')) as fh:
        prof = yaml.safe_load(fh)[a.profile]
    rclpy.init(args=ros)
    node = Driver(a.robot, a.prefix, prof)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()


if __name__ == '__main__':
    main()
