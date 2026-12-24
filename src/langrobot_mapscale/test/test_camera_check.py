"""eval/camera_check.py: does the camera sit as config/sensors.yaml says?"""
import math
import os
import subprocess
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, '..', 'eval'), os.path.join(HERE, '..', 'langrobot_mapscale')]
import calibration  # noqa: E402
import camera_check  # noqa: E402


def found(height=0.35, up=15.0, roll=0.0, n=10, spread=0.0):
    return [{'height': height, 'up': math.radians(up + spread * (-1) ** i), 'roll': math.radians(roll)} for i in range(n)]


@pytest.mark.parametrize('kw, code', [({}, 0), (dict(up=15.4), 0), (dict(up=14.0), 1), (dict(height=0.33), 1), (dict(roll=1.0), 1), (dict(n=2), 2),
                                      (dict(spread=3.0), 2)])
def test_verdict(kw, code):
    text, got = camera_check.judge(found(**kw), 0.35, 15.0)
    assert got == code and ('CORRECT IT' in text) == (code == 1)


def test_saved_pictures_of_a_run(tmp_path):
    cv2 = pytest.importorskip('cv2')
    cam, up = calibration.ideal(640, 400, 1.5184), math.radians(13.0)
    r = (np.arange(400) + 0.5 - cam.cy) / cam.fy
    drop = r * math.cos(up) - math.sin(up)
    d = np.where(drop > 1e-3, 0.35 / np.maximum(drop, 1e-3), 0.0)
    folder = tmp_path / 'robot1' / 'front' / 'depth'
    os.makedirs(folder)
    for i in range(5):
        cv2.imwrite(str(folder / f'{i:06d}.png'), np.repeat(np.where(d < 30, d * 1000, 0).astype(np.uint16)[:, None], 640, 1))
    p = subprocess.run([sys.executable, camera_check.__file__, '--pictures', str(tmp_path)], capture_output=True, text=True)
    assert p.returncode == 1 and 'measured  13.0' in p.stdout and p.stdout.count('CORRECT IT') == 1


def test_a_live_camera_with_the_topic_names_of_its_driver(monkeypatch):
    rclpy = pytest.importorskip('rclpy')
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image
    monkeypatch.setenv('ROS_DOMAIN_ID', '58')                    # hears nothing of a simulation that runs on this computer
    f, w, h, cy = 425.0, 848, 480, 236.0                         # another picture size and centre than sensors.yaml
    drop = (np.arange(h) + 0.5 - cy) / f * math.cos(math.radians(15)) - math.sin(math.radians(15))
    d = np.where(drop > 0.02, 0.35 / np.maximum(drop, 0.02), 0.0)
    mm = np.repeat((d * 1000).astype(np.uint16)[:, None], w, 1)
    p = subprocess.Popen([sys.executable, camera_check.__file__, '--depth-topic', '/cam/depth/image_rect_raw'], stdout=subprocess.PIPE,
                         stderr=subprocess.STDOUT, text=True)
    rclpy.init()
    node = rclpy.create_node('made_up_camera')
    try:
        pictures = node.create_publisher(Image, '/cam/depth/image_rect_raw', qos_profile_sensor_data)
        lens = node.create_publisher(CameraInfo, '/cam/depth/camera_info', qos_profile_sensor_data)

        def tell():
            lens.publish(CameraInfo(width=w, height=h, k=[f, 0.0, w / 2 - 0.5, 0.0, f, cy - 0.5, 0.0, 0.0, 1.0], d=[0.0] * 5, distortion_model='plumb_bob'))
            pictures.publish(Image(height=h, width=w, encoding='16UC1', step=2 * w, data=mm.tobytes()))
        node.create_timer(0.1, tell)
        while p.poll() is None:                                  # it ends by itself after 30 s at the latest
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        p.kill()
        node.destroy_node()
        rclpy.shutdown()
    text = p.stdout.read()
    assert p.returncode == 0 and text.count(' ok') == 3, text
