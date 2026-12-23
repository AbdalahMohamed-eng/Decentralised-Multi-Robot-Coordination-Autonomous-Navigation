#!/usr/bin/env python3
"""Video of a run from topics only (no Gazebo GUI and no RViz process exist during the run).

  left : Gazebo, the overhead camera sensor /overhead/image (rendered by the Gazebo server); a ring and number
         per robot is drawn on top from /team/pose
  right: the merged map as the team sees it, drawn here from /map, /team/pose and /team/frontiers
         (robot trails and positions in their colour, frontiers grey, owned frontiers in the owner's colour
         with a line to the owner)

    capture.py <out.mp4>      runs until interrupted; one frame per wall second is kept as a JPEG and
                              encoded at the end with a playback rate that makes the clip about 35 s
"""
import glob
import json
import os
import shutil
import signal
import sys
import time

import cv2
import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image
from std_msgs.msg import String

W, H, HEAD = 960, 640, 40
PX_PER_M, X0, Y0 = 30, -1.0, -0.5          # right panel: 30 px/m, hall x 0..30, y 0..20 with a margin
COLOURS_BGR = [(30, 30, 230), (255, 90, 30), (50, 200, 30), (0, 210, 255), (215, 215, 0), (215, 50, 215),
               (0, 128, 255)]
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class View(Node):

    def __init__(self):
        super().__init__('mapscale_capture')
        self.sim, self.image, self.map, self.poses, self.trails, self.frontiers = 0.0, None, None, {}, {}, []
        self.create_subscription(Clock, '/clock', lambda m: setattr(self, 'sim', m.clock.sec + m.clock.nanosec * 1e-9), 10)
        self.create_subscription(Image, '/overhead/image', lambda m: setattr(self, 'image', m), 2)
        self.create_subscription(OccupancyGrid, '/map', lambda m: setattr(self, 'map', m), LATCHED)
        self.create_subscription(String, '/team/pose', self.on_pose, 200)
        self.create_subscription(String, '/team/frontiers', lambda m: setattr(self, 'frontiers', json.loads(m.data)), 2)

    def on_pose(self, msg):
        d = json.loads(msg.data)
        self.poses[d['robot']] = (d['x'], d['y'])
        trail = self.trails.setdefault(d['robot'], [])
        if not trail or np.hypot(trail[-1][0] - d['x'], trail[-1][1] - d['y']) > 0.15:
            trail.append((d['x'], d['y']))

    def px(self, x, y):
        return int((x - X0) * PX_PER_M), int(H - (y - Y0) * PX_PER_M)

    def camera_panel(self):
        out = np.zeros((H, W, 3), np.uint8)
        m = self.image
        if m is None or m.encoding != 'rgb8':
            cv2.putText(out, 'no /overhead/image yet', (40, H // 2), 0, 1.0, (0, 0, 255), 2)
            return out
        img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)[:, :, ::-1]
        out = np.ascontiguousarray(cv2.resize(img, (W, H), interpolation=cv2.INTER_AREA))
        # annotation only: ring and number at each robot's reported position (camera: 15, 10, 28 m, fov 1.0 rad,
        # looking down, x to the right) because a 0.34 m robot is about 11 px wide here
        k = W / (2 * 28.0 * np.tan(0.5))
        for n, (x, y) in self.poses.items():
            c = (int(W / 2 + (x - 15.0) * k), int(H / 2 - (y - 10.0) * k))
            cv2.circle(out, c, 11, COLOURS_BGR[int(n[5:]) - 1], 2)
            cv2.putText(out, n[5:], (c[0] + 12, c[1] - 8), 0, 0.5, COLOURS_BGR[int(n[5:]) - 1], 2)
        return out

    def map_panel(self):
        out = np.full((H, W, 3), 60, np.uint8)
        m = self.map
        if m is not None:
            a = np.asarray(m.data, np.int16).reshape(m.info.height, m.info.width)
            img = np.full(a.shape + (3,), 120, np.uint8)
            img[(a >= 0) & (a < 65)] = 255
            img[a >= 65] = 0
            res, o = m.info.resolution, m.info.origin.position
            scale = res * PX_PER_M
            big = cv2.resize(img, (max(1, int(a.shape[1] * scale)), max(1, int(a.shape[0] * scale))),
                             interpolation=cv2.INTER_NEAREST)
            big = np.flipud(big)
            x_px, y_px = self.px(o.x, o.y + a.shape[0] * res)       # top-left corner of the grid
            r0, c0 = max(0, -y_px), max(0, -x_px)
            r1, c1 = min(big.shape[0], H - y_px), min(big.shape[1], W - x_px)
            if r1 > r0 and c1 > c0:
                out[y_px + r0:y_px + r1, x_px + c0:x_px + c1] = big[r0:r1, c0:c1]
        names = sorted(self.poses)
        for n, trail in self.trails.items():
            col = COLOURS_BGR[int(n[5:]) - 1]
            for p, q in zip(trail, trail[1:]):
                cv2.line(out, self.px(*p), self.px(*q), col, 2)
        for f in self.frontiers:
            col = COLOURS_BGR[int(f['owner'][5:]) - 1] if f['owner'] else (150, 150, 150)
            cv2.circle(out, self.px(*f['centroid']), 7 if f['owner'] else 4, col, -1 if f['owner'] else 1)
            if f['owner'] in self.poses:
                cv2.line(out, self.px(*self.poses[f['owner']]), self.px(*f['centroid']), col, 1)
        for n in names:
            p = self.px(*self.poses[n])
            cv2.circle(out, p, 8, COLOURS_BGR[int(n[5:]) - 1], -1)
            cv2.circle(out, p, 8, (0, 0, 0), 1)
            cv2.putText(out, n[5:], (p[0] - 4, p[1] + 4), 0, 0.4, (0, 0, 0), 1)
        return out


def main():
    rclpy.init()
    node = View()
    out_path = sys.argv[1]
    tmp = out_path + '_frames'
    shutil.rmtree(tmp, ignore_errors=True)
    os.makedirs(tmp)
    running = [True]
    signal.signal(signal.SIGINT, lambda *_: running.__setitem__(0, False))
    signal.signal(signal.SIGTERM, lambda *_: running.__setitem__(0, False))
    start, frames = time.time(), 0
    while running[0] and rclpy.ok():
        tick = time.time()
        for _ in range(500):
            rclpy.spin_once(node, timeout_sec=0.0)
        if node.map is not None or node.image is not None:
            head = np.zeros((HEAD, 2 * W, 3), np.uint8)
            cv2.putText(head, f'Gazebo overhead camera (left)   merged map, robot trails and frontier owners (right)'
                        f'   sim {node.sim:7.1f} s   wall {tick - start:6.0f} s', (10, 27), 0, 0.65, (255, 255, 255), 1)
            frame = np.vstack([head, np.hstack([node.camera_panel(), node.map_panel()])])
            cv2.imwrite(os.path.join(tmp, f'{frames:06d}.jpg'), frame, [cv2.IMWRITE_JPEG_QUALITY, 88])
            frames += 1
        time.sleep(max(0.0, 1.0 - (time.time() - tick)))
    files = sorted(glob.glob(os.path.join(tmp, '*.jpg')))
    if files:
        fps = float(min(24, max(4, len(files) / 35.0)))
        video = cv2.VideoWriter(out_path, cv2.VideoWriter_fourcc(*'mp4v'), fps, (2 * W, H + HEAD))
        for f in files:
            video.write(cv2.imread(f))
        video.release()
        shutil.rmtree(tmp, ignore_errors=True)
    print(f'{frames} frames, playback {len(files)} frames')


if __name__ == '__main__':
    main()
