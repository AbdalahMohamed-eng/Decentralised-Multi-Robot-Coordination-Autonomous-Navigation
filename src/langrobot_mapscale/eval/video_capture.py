#!/usr/bin/env python3
"""EVAL ONLY (eval/make_video.sh): while the run's bag is replayed, capture the RViz window every step_s of sim time
(the bag's /clock) and keep the overhead camera frame current at that moment.

    video_capture.py <frames_dir> <step_s>    -> frames_dir/rviz_<ms>.png, cam_<ms>.jpg, index.csv (sim_t,rviz,cam)
"""
import os
import subprocess
import sys

import rclpy
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CompressedImage

HERE = os.path.dirname(os.path.abspath(__file__))


class Capture(Node):

    def __init__(self, out, step):
        super().__init__('video_capture')
        self.out, self.step, self.next_t, self.cam = out, step, None, None
        self.index = open(os.path.join(out, 'index.csv'), 'w', buffering=1)
        self.index.write('sim_t,rviz,cam\n')
        self.create_subscription(CompressedImage, '/video/overhead/compressed', self.on_cam, 5)
        self.create_subscription(Clock, '/clock', self.on_clock, 10)

    def on_cam(self, msg):
        self.cam = bytes(msg.data)

    def on_clock(self, msg):
        t = msg.clock.sec + msg.clock.nanosec * 1e-9
        if self.next_t is None:
            self.next_t = t
        if t < self.next_t:
            return
        self.next_t = t + self.step
        tag = f'{int(round(t * 1000)):09d}'
        rviz = os.path.join(self.out, f'rviz_{tag}.png')
        r = subprocess.run(['bash', os.path.join(HERE, 'rviz_shot.sh'), rviz], capture_output=True, text=True)
        if r.returncode != 0:
            self.get_logger().warning(f'RViz capture failed at {t:.1f}: {r.stderr.strip()}')
            return
        cam = ''
        if self.cam is not None:
            cam = os.path.join(self.out, f'cam_{tag}.jpg')
            with open(cam, 'wb') as fh:
                fh.write(self.cam)
        self.index.write(f'{t:.3f},{os.path.basename(rviz)},{os.path.basename(cam) if cam else ""}\n')


def main():
    rclpy.init()
    out, step = sys.argv[1], float(sys.argv[2])
    os.makedirs(out, exist_ok=True)
    rclpy.spin(Capture(out, step))


if __name__ == '__main__':
    main()
