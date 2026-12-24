#!/usr/bin/env python3
"""How does the camera really sit? Looks at the floor and compares height, tilt and roll with config/sensors.yaml.

  live, on the robot:   camera_check.py --depth-topic /camera/camera/depth/image_rect_raw [--sensor rgbd_mast]
                        camera_check.py --robot robot1 [--no-camera-info]      (/robot1/depth)
  from saved pictures:  camera_check.py --pictures <run folder>/pictures [--sensor rgbd_mast]

Put the robot on a flat floor with at least 3 m of free floor ahead, standing still. The robot is not moved. Exit code 0: the camera sits as written within
the limits; 1: correct the mount or the numbers in config/sensors.yaml; 2: too little floor seen or no picture."""
import argparse
import glob
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'langrobot_mapscale'))
import calibration  # noqa: E402
import layouts  # noqa: E402

LIMITS = {'height': 0.01, 'up': 0.5, 'roll': 0.5}       # [m, deg, deg] half of the margin floor_slack_deg that the scan leaves for it
WANTED = 20                                             # pictures


def judge(found: list, height: float, up: float):
    """Text and exit code from the floor() results of several pictures. height [m] and up [deg]: as written in the profile."""
    if len(found) < 3:
        return f'too little floor seen: {len(found)} usable pictures, 3 needed. Give the robot 3 m of free, flat floor ahead', 2
    q = np.array([[f['height'], math.degrees(f['up']), math.degrees(f['roll'])] for f in found])
    mid, spread = np.median(q, 0), np.percentile(q, 84, 0) - np.percentile(q, 16, 0)
    lines, code = [f'{len(found)} pictures of the floor'], 0
    for i, (name, want, unit) in enumerate((('height', height, 'm'), ('up', up, 'deg'), ('roll', 0.0, 'deg'))):
        off = mid[i] - want
        good = abs(off) <= LIMITS[name]
        code = code if good else 1
        lines.append(f'  {name:7s} measured {mid[i]:7.3f} {unit:3s}  written {want:6.3f}  difference {off:+.3f}  spread {spread[i]:.3f}  '
                     f'{"ok" if good else "CORRECT IT"}')
    if any(spread[i] > 3 * LIMITS[k] for i, k in enumerate(LIMITS)):
        return ('the pictures do not agree with each other: this is not a flat floor, the robot moves, or the camera sits more than '
                f'{calibration.FLOOR_TILT_DEG:.0f} deg or 10 cm away from what is written'), 2
    return '\n'.join(lines), code


def saved(folder: str, want: calibration.Camera):
    import cv2
    files = sorted(glob.glob(os.path.join(folder, '*', '*', 'depth', '*.png')))
    for f in files[::max(1, len(files) // (3 * WANTED))]:
        d = cv2.imread(f, cv2.IMREAD_UNCHANGED).astype(float) / 1000
        own = calibration.ideal(d.shape[1], d.shape[0], calibration.fov(want))
        yield calibration.nearest(d, calibration.lookup(own, want))


def live(topic: str, want: calibration.Camera, with_info: bool, wait_s: float):
    import time

    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image
    kinds = {'32FC1': (np.float32, 1.0), '16UC1': (np.uint16, 0.001), 'mono16': (np.uint16, 0.001)}
    rclpy.init()
    node, box, lens = rclpy.create_node('camera_check'), {}, topic.rsplit('/', 1)[0] + '/camera_info'
    node.create_subscription(Image, topic, lambda m: box.__setitem__('image', m), qos_profile_sensor_data)
    node.create_subscription(CameraInfo, lens, lambda m: box.__setitem__('info', m), qos_profile_sensor_data)
    end = time.monotonic() + wait_s
    try:
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.2)
            if 'image' not in box or (with_info and 'info' not in box):
                continue
            m = box.pop('image')
            if m.encoding not in kinds:
                sys.exit(f'depth picture encoding {m.encoding!r} is not supported')
            kind, scale = kinds[m.encoding]
            d = np.frombuffer(bytes(m.data), kind).reshape(m.height, -1)[:, :m.width] * scale
            i = box.get('info')
            real = calibration.ideal(m.width, m.height, calibration.fov(want))
            if with_info:
                real = calibration.from_info(i.width, i.height, i.k, i.d, i.distortion_model)
            if (real.w, real.h) != (m.width, m.height):
                sys.exit(f'lens data are for {real.w} x {real.h}, the picture has {m.width} x {m.height}')
            yield calibration.nearest(d, calibration.lookup(real, want))
        print(f'heard: picture {"yes" if "image" in box else "no"}, lens data {"yes" if "info" in box else "no"} ({topic}, {lens})')
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--robot', default='robot1')
    ap.add_argument('--depth-topic', help='depth picture of the camera driver, as in the launch file; its lens data are read from camera_info beside it')
    ap.add_argument('--pictures', help='folder of saved pictures instead of a live camera')
    ap.add_argument('--sensor', default='rgbd_mast')
    ap.add_argument('--no-camera-info', action='store_true', help='the camera publishes no lens data (simulation)')
    ap.add_argument('--wait', type=float, default=30.0, help='[s] at most, for the live camera')
    a = ap.parse_args()
    prof = layouts.sensor_profile(os.path.join(HERE, '..', 'config', 'sensors.yaml'), a.sensor)
    if prof['kind'] != 'depth':
        sys.exit(f'{a.sensor} is not a depth camera')
    want, height, up = calibration.ideal(*prof['image'], prof['fov']), float(prof['height']), float(prof.get('up', 0.0))
    found = []
    for d in saved(a.pictures, want) if a.pictures else live(a.depth_topic or f'/{a.robot}/depth', want, not a.no_camera_info, a.wait):
        f = calibration.floor(d, want, height, math.radians(up))
        found += [f] if f else []
        if len(found) >= WANTED:
            break
    text, code = judge(found, height, up)
    print(text)
    return code


if __name__ == '__main__':
    sys.exit(main())
