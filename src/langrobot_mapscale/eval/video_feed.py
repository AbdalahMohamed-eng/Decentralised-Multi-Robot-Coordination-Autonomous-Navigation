#!/usr/bin/env python3
"""EVAL ONLY: light copies of what the sector video needs, so the run's rosbag stays small (launch argument
video_bag). Nothing at runtime subscribes to these topics.

  /video/overhead/compressed  sensor_msgs/CompressedImage  overhead camera, JPEG, every CAMERA_PERIOD_S sim s
  /video/map                  nav_msgs/OccupancyGrid       merged /map, every MAP_PERIOD_S sim s
  /video/robots               visualization_msgs/MarkerArray  robot arrows + "Robot K" labels from /team/pose
"""
import json

import cv2
import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray

from layouts import colours

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
CAMERA_PERIOD_S = 1.0     # [sim s] owner: overhead camera at about 1 Hz
MAP_PERIOD_S = 5.0        # [sim s] maps at a low rate
ROBOT_PERIOD_S = 0.5      # [sim s]
JPEG_QUALITY = 80
CAMERA_WIDTH = 640        # [px] downscaled from the 960 x 640 camera


class VideoFeed(Node):

    def __init__(self):
        super().__init__('video_feed', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.n = int(self.declare_parameter('n_robots', 1).value)
        self.colours = colours(self.n)
        self.last = {'cam': -1e9, 'map': -1e9}
        self.map_msg, self.poses = None, {}
        self.cam_pub = self.create_publisher(CompressedImage, '/video/overhead/compressed', 5)
        self.map_pub = self.create_publisher(OccupancyGrid, '/video/map', LATCHED)
        self.rob_pub = self.create_publisher(MarkerArray, '/video/robots', 5)
        self.create_subscription(Image, '/overhead/image', self.on_image, 2)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, LATCHED)
        self.create_subscription(String, '/team/pose', self.on_pose, 50)
        self.create_timer(ROBOT_PERIOD_S, self.publish_robots)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_image(self, msg):
        t = self.now()
        if t - self.last['cam'] < CAMERA_PERIOD_S:
            return
        self.last['cam'] = t
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, -1)
        if msg.encoding.lower().startswith('rgb'):
            img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        img = cv2.resize(img, (CAMERA_WIDTH, int(img.shape[0] * CAMERA_WIDTH / img.shape[1])),
                         interpolation=cv2.INTER_AREA)
        ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
        if ok:
            out = CompressedImage(format='jpeg', data=buf.tobytes())
            out.header = msg.header
            self.cam_pub.publish(out)

    def on_map(self, msg):
        t = self.now()
        if t - self.last['map'] >= MAP_PERIOD_S:
            self.last['map'] = t
            self.map_pub.publish(msg)

    def on_pose(self, msg):
        d = json.loads(msg.data)
        if 'robot' in d and 'x' in d:
            self.poses[d['robot']] = (d['x'], d['y'], d.get('yaw', 0.0))

    def publish_robots(self):
        arr = MarkerArray()
        for name, (x, y, yaw) in sorted(self.poses.items()):
            k = int(name[5:]) - 1
            r, g, b = self.colours[k] if 0 <= k < len(self.colours) else (0.5, 0.5, 0.5)
            arrow = Marker()
            arrow.header.frame_id, arrow.ns, arrow.id, arrow.type = 'map', 'robot', k, Marker.ARROW
            arrow.pose.position.x, arrow.pose.position.y, arrow.pose.position.z = x, y, 0.2
            arrow.pose.orientation.z, arrow.pose.orientation.w = np.sin(yaw / 2), np.cos(yaw / 2)
            arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.7, 0.35, 0.3
            arrow.color = ColorRGBA(r=r, g=g, b=b, a=1.0)
            label = Marker()
            label.header.frame_id, label.ns, label.id, label.type = 'map', 'robot_label', k, Marker.TEXT_VIEW_FACING
            label.pose.position.x, label.pose.position.y, label.pose.position.z = x, y + 0.7, 0.5
            label.scale.z, label.color, label.text = 0.6, ColorRGBA(r=r * 0.7, g=g * 0.7, b=b * 0.7, a=1.0), \
                f'Robot {k + 1}'
            arr.markers += [arrow, label]
        self.rob_pub.publish(arr)


def main():
    rclpy.init()
    try:
        rclpy.spin(VideoFeed())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass                    # the run or the replay is over


if __name__ == '__main__':
    main()
