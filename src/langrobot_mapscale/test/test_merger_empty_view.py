"""merger.py: robots that see nothing within the range of their camera. Gazebo n7_pictures_check2_nostart2 2026-12-23: at the start places in the
factory all seven slam_toolbox maps were 0 x 0, so there was no merged map and the team never started. Uses the real node, without spinning it."""
import importlib.util
import math
import os
import sys

import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')
from nav_msgs.msg import OccupancyGrid  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402
from tf2_ros import TransformException  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'langrobot_mapscale'))
START = {'robot1': (4.0, 5.0, 0.0), 'robot2': (4.0, 4.0, 0.0)}


class Tf:
    """The sensors are 0.1 m ahead of the robots at `at`."""

    def __init__(self, at):
        self.at = dict(at)

    def lookup_transform(self, target, source, _when):
        name = source.split('/')[0]
        if target != 'map' or name not in self.at:
            raise TransformException('unknown')
        from geometry_msgs.msg import TransformStamped
        x, y, a = self.at[name]
        t = TransformStamped()
        t.transform.translation.x, t.transform.translation.y = x + 0.1 * math.cos(a), y + 0.1 * math.sin(a)
        t.transform.rotation.z, t.transform.rotation.w = math.sin(a / 2), math.cos(a / 2)
        return t


def merger(free):
    spec = importlib.util.spec_from_file_location('merger_node', os.path.join(HERE, '..', 'scripts', 'merger.py'))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    poses = [v for p in START.values() for v in p]
    rclpy.init(args=['--ros-args', '-p', 'n_robots:=2', '-p', f'start_poses:={poses}', '-p', 'planning_map:=true', '-p', 'clear_no_return:=true',
                     '-p', 'no_return_range:=5.4', '-p', f'no_return_free:={str(free).lower()}'])
    node = m.Merger()
    node.tf, node.sent = Tf(START), []
    node.pub = type('P', (), {'publish': lambda _, msg: node.sent.append(msg)})()
    return node


@pytest.fixture
def node(request):
    n = merger(request.param)
    yield n
    n.destroy_node()
    rclpy.shutdown()


def look(node, name, t, ranges):
    s = LaserScan(angle_min=-0.7592, angle_max=0.7592, angle_increment=1.5184 / 319, range_min=0.3, range_max=6.0, ranges=[float(v) for v in ranges])
    s.header.stamp.sec, s.header.stamp.nanosec = int(t), int(t % 1 * 1e9)
    s.header.frame_id = f'{name}/camera_link'
    node.on_raw(name, s)
    node.on_filtered(name, s)


def empty(node):
    for name in START:
        m = OccupancyGrid()
        m.info.resolution, m.info.origin.orientation.w = 0.05, 1.0
        node.local[name] = m                             # 0 x 0, as slam_toolbox publishes it


def grid(msg):
    return np.array(msg.data, np.int8).reshape(msg.info.height, msg.info.width), msg.info.origin.position


def at(msg, x, y):
    g, o = grid(msg)
    return int(g[int((y - o.y) / 0.05), int((x - o.x) / 0.05)])


@pytest.mark.parametrize('node', [True], indirect=True)
def test_nothing_in_sight_is_free_floor(node):
    empty(node)
    for k in range(4):
        for name in START:
            look(node, name, 10 + 0.2 * k, [math.inf] * 320)
    node.publish()
    node.publish()
    assert node.sent, 'no merged map: the team would never start'
    m = node.sent[-1]
    assert at(m, 6.0, 5.0) == 0 and at(m, 9.2, 5.0) == 0          # ahead, up to 5.4 m
    assert at(m, 10.0, 5.0) == -1 and at(m, 3.5, 5.0) == -1      # farther away, and behind the robot: not seen
    assert (grid(m)[0] == 100).sum() == 0


@pytest.mark.parametrize('node', [False], indirect=True)
def test_the_fault_without_the_option(node):
    """What happened in Gazebo. LiDAR robots keep this behaviour: their maps are never empty."""
    empty(node)
    look(node, 'robot1', 10.0, [math.inf] * 320)
    node.publish()
    assert not node.sent


@pytest.mark.parametrize('node', [True], indirect=True)
def test_not_measured_stays_unknown_and_walls_stop_the_view(node):
    empty(node)
    look(node, 'robot1', 10.0, [math.nan] * 320)
    look(node, 'robot2', 10.0, [math.inf] * 320)
    wall = OccupancyGrid()                                       # robot1's own map knows a wall at x = 6 m, y from 2 to 6 m
    wall.info.resolution, wall.info.width, wall.info.height, wall.info.origin.orientation.w = 0.05, 4, 80, 1.0
    wall.info.origin.position.x, wall.info.origin.position.y = 2.0, -3.0
    wall.data = [100] * 320
    node.local['robot1'] = wall
    node.publish()
    look(node, 'robot2', 10.4, [math.inf] * 320)
    node.publish()
    m = node.sent[-1]
    assert at(m, 5.0, 4.0) == 0 and at(m, 6.1, 4.0) == 100 and at(m, 7.5, 4.0) == -1
    assert at(m, 5.0, 5.9) == -1                                 # only robot1 looked there, and it measured nothing


@pytest.mark.parametrize('node', [True], indirect=True)
def test_the_map_grows_with_a_robot_that_drives_on_and_still_sees_nothing(node):
    empty(node)
    for k in range(60):
        node.tf.at['robot1'] = (4.0 + 0.4 * k, 5.0, 0.0)
        look(node, 'robot1', 10 + 0.4 * k, [math.inf] * 320)
        node.publish()
    m = node.sent[-1]
    assert at(m, 5.0, 5.0) == 0 and at(m, 27.0, 5.0) == 0 and at(m, 32.0, 5.0) == 0


@pytest.mark.parametrize('node', [True], indirect=True)
def test_a_map_is_never_smaller_than_it_says(node):
    """n7_pictures_front4 2026-12-23: rays reached the edge of the canvas, the message announced 500 rows and held 480."""
    # the position of a scan comes after the scan: publish() takes the size of the canvas from the old position, then clears rays from the new one
    empty(node)
    for k in range(80):
        node.tf.at.pop('robot1', None)
        look(node, 'robot1', 10 + 0.4 * k, [math.inf] * 320)
        node.tf.at['robot1'] = (4.0 + 0.3 * k, 5.0 + 0.3 * k, 0.8)
        node.publish()
    assert len(node.sent) > 70
    for m in node.sent:
        assert len(m.data) == m.info.width * m.info.height


def test_cut_out_fills_what_the_canvas_does_not_have():
    canvas = np.arange(12, dtype=np.int8).reshape(3, 4)
    import logic
    got = logic.cut_out(canvas, (10, 13, 20, 24), (9, 12, 22, 26))
    assert got.tolist() == [[-1, -1, -1, -1], [2, 3, -1, -1], [6, 7, -1, -1]]
    assert logic.cut_out(canvas, (10, 13, 20, 24), (10, 13, 20, 24)).tolist() == canvas.tolist()
    assert (logic.cut_out(canvas, (10, 13, 20, 24), (0, 2, 0, 2)) == -1).all()
