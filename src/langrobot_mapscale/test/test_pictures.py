"""Colour pictures for a 2D-to-3D model: camera numbers, axes, choice of pictures (langrobot_mapscale/pictures.py). No ROS."""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'langrobot_mapscale'))
import pictures as pic  # noqa: E402

CAM = pic.intrinsics(640, 400, 1.5184)
MOUNT = ((0.10, 0.0, 0.12), (0.0, 0.0, 0.0, 1.0))


def test_the_edge_of_the_picture_is_the_edge_of_the_field_of_view():
    assert math.degrees(math.atan(CAM['cx'] / CAM['fl_x'])) == pytest.approx(43.5, abs=0.01) and CAM['fl_x'] == CAM['fl_y']
    with pytest.raises(ValueError):
        pic.intrinsics(640, 400, 4.0)


def test_axes_left_is_left_and_up_is_up():
    """Robot at the origin, looking along x: a point ahead, left and high is in the left upper part of the picture."""
    m = pic.planar_matrix(0.0, 0.0, 0.0, MOUNT)
    c, r, z = pic.project([[2.1, 0.5, 0.62], [2.1, 0.0, 0.12], [-1.0, 0.0, 0.12]], CAM, m)
    assert z[0] == pytest.approx(2.0) and c[0] < CAM['cx'] and r[0] < CAM['cy']
    assert (c[1], r[1]) == pytest.approx((320.0, 200.0)) and z[2] < 0 and np.isnan(c[2])


def test_a_robot_that_turned_left_sees_what_was_beside_it():
    m = pic.planar_matrix(3.0, 1.0, math.pi / 2, MOUNT)
    assert m[:3, 3] == pytest.approx([3.0, 1.10, 0.12])
    c, r, z = pic.project([[3.0, 3.10, 0.12]], CAM, m)
    assert (c[0], r[0], z[0]) == pytest.approx((320.0, 200.0, 2.0))


def test_the_pose_from_tf_and_from_the_level_robot_agree():
    yaw = 0.7
    q = (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))
    base = pic.planar_matrix(2.0, -1.0, yaw, MOUNT)
    link = np.array([2.0 + 0.10 * math.cos(yaw), -1.0 + 0.10 * math.sin(yaw), 0.12])
    assert np.allclose(pic.camera_matrix(link, q), base)


def test_back_projection_and_projection_are_inverse():
    m = pic.planar_matrix(1.0, 2.0, 0.4, MOUNT)
    depth = np.full((400, 640), 3.0)
    depth[0, 0], depth[5, 5] = np.inf, 0.0
    p, r, c = pic.back_project(depth, CAM, m, 5)
    assert len(p) == 80 * 128 - 2
    col, row, z = pic.project(p, CAM, m)
    assert np.allclose(col, c + 0.5) and np.allclose(row, r + 0.5) and np.allclose(z, 3.0)


def test_the_floor_is_at_height_zero():
    m = pic.planar_matrix(5.0, 5.0, 2.0, MOUNT)
    rows = np.arange(400) + 0.5 - 200
    depth = np.where(rows > 0, 0.12 * CAM['fl_y'] / np.maximum(rows, 1e-9), np.inf)[:, None].repeat(640, axis=1)
    p, _, _ = pic.back_project(depth, CAM, m, 7)
    assert len(p) > 1000 and np.abs(p[:, 2]).max() < 1e-9


def test_mount_of_a_side_camera():
    """45 degrees to the left and 15 up, level picture: what is ahead of the lens is left, ahead and above the robot."""
    on_robot = pic.mount(0.0, 0.03, 0.35, 45.0, 15.0)
    m = pic.planar_matrix(0.0, 0.0, 0.0, on_robot)
    up = math.tan(math.radians(15)) * math.hypot(2, 2)
    c, r, z = pic.project([[2.0, 2.03, 0.35 + up]], pic.intrinsics(400, 640, 1.0711), m)
    assert (c[0], r[0]) == pytest.approx((200.0, 320.0), abs=1e-6) and z[0] > 0
    assert abs(m[2, 0]) < 1e-12                                            # the picture's x axis is level


def test_camera_pose_follows_the_robot():
    yaw, on_robot = -2.2, pic.mount(0.1, -0.03, 0.35, -45.0, 15.0)
    base = ((4.0, 7.0, 0.0), (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)))
    pose = pic.camera_of_robot(base, on_robot)
    assert np.allclose(pic.camera_matrix(*pose), pic.planar_matrix(4.0, 7.0, yaw, on_robot))
    assert math.remainder(pic.heading(pose[1]) - yaw + math.radians(45), 2 * math.pi) == pytest.approx(0.0, abs=1e-9)


def test_the_camera_on_the_mast_sees_the_racks_and_the_floor():
    """config/sensors.yaml rgbd_mast: the top of a rack (4.3 m) from 4 m away, the floor from 1.3 m on."""
    import yaml
    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'sensors.yaml')) as fh:
        color = yaml.safe_load(fh)['rgbd_mast']['color']
    cam, m = pic.intrinsics(*color['image'], color['fov']), color['cameras']['front']
    half = math.degrees(math.atan(cam['cy'] / cam['fl_y']))
    assert m['z'] + 4.0 * math.tan(math.radians(m['up'] + half)) >= 4.3 and m['z'] / math.tan(math.radians(half - m['up'])) <= 1.3
    assert m['z'] <= 0.40                                                  # inside the height that depth_scan checks for obstacles


def test_opengl_camera_looks_backward():
    m = pic.opengl(pic.planar_matrix(0.0, 0.0, 0.0, MOUNT))
    assert m[:3, 2] == pytest.approx([-1, 0, 0]) and m[:3, 1] == pytest.approx([0, 0, 1]) and np.linalg.det(m[:3, :3]) == pytest.approx(1.0)


def test_depth_picture():
    d = pic.depth_to_png([[1.2345, np.inf, np.nan], [0.0, -1.0, 70.0]])
    assert d.dtype == np.uint16 and d.tolist() == [[1234, 0, 0], [0, 0, 0]] or d.tolist() == [[1235, 0, 0], [0, 0, 0]]


def test_pictures_are_taken_after_way_or_turn():
    k = pic.Keyframes(0.3, math.radians(15))
    assert k.wants(0, 0, 3.1) and not k.wants(0.29, 0, 3.1) and k.wants(0.31, 0, 3.1)
    assert not k.wants(0.31, 0, -3.1) and k.wants(0.31, 0, -2.9)           # across +-180 degrees
    assert not any(k.wants(0.31, 0, -2.9) for _ in range(100))             # a standing robot takes none
    with pytest.raises(ValueError):
        pic.Keyframes(0.0, 0.1)


def test_a_picture_that_is_not_needed_is_looked_at_again_soon():
    """What a robot was sent for may come into view a few centimetres later."""
    k, asked = pic.Selection(0.3, math.radians(15)), []

    def needed(answer):
        def ask():
            asked.append(answer)
            return answer
        return ask
    assert not k.wants(0.0, 0, 0, needed(False)) and not k.wants(0.05, 0, 0, needed(True)) and k.wants(0.11, 0, 0, needed(True))
    assert asked == [False, True]                                          # at 5 cm nobody was asked
    k.saved(0.11, 0, 0)
    assert not k.wants(0.35, 0, 0, needed(True)) and k.wants(0.42, 0, 0, needed(True))
    assert not k.wants(0.35, 0, 0) and k.wants(0.42, 0, 0)                 # without a question: way and turn alone decide


def test_a_picture_that_could_not_be_written_is_tried_again():
    k = pic.Selection(0.3, math.radians(15))
    assert k.wants(0, 0, 0) and k.wants(0, 0, 0)                           # saved() was not called
    k.saved(0, 0, 0)
    assert not k.wants(0, 0, 0)
