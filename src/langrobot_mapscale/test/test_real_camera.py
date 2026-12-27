"""depth_scan.py and picture_recorder.py with the messages of a real camera: millimetres, a distorted lens, another size, the optical centre beside the
middle. The real nodes, without spinning them; a made-up wall instead of a camera. Not a test on hardware."""
import importlib.util
import json
import math
import os
import sys
from types import SimpleNamespace

import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')
cv2 = pytest.importorskip('cv2')
from geometry_msgs.msg import TransformStamped  # noqa: E402
from sensor_msgs.msg import CameraInfo, Image  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'langrobot_mapscale'))
import calibration as cal  # noqa: E402

K, D = [425.0, 0.0, 431.0, 0.0, 425.0, 236.0, 0.0, 0.0, 1.0], [-0.055, 0.066, -0.0004, 0.0007, -0.021]
W, H, WALL = 848, 480, 2.0


def wall_mm():
    """A wall straight ahead: the same depth in every pixel, whatever the lens."""
    return np.full((H, W), round(WALL * 1000), np.uint16)


def image(a, encoding, sec=1):
    m = Image(height=a.shape[0], width=a.shape[1], encoding=encoding, step=a.strides[0], data=a.tobytes())
    m.header.stamp.sec = sec
    return m


def info(model='plumb_bob', d=D, w=W, h=H):
    return CameraInfo(width=w, height=h, k=K, d=list(d), distortion_model=model)


@pytest.fixture
def node():
    made = []

    def make(script, cls, *params):
        spec = importlib.util.spec_from_file_location(script, os.path.join(HERE, '..', 'scripts', script + '.py'))
        m = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(m)
        rclpy.init(args=['--ros-args', *[v for p in params for v in ('-p', p)]])
        made.append(getattr(m, cls)())
        return made[-1]
    yield make
    for n in made:
        n.destroy_node()
    rclpy.shutdown()


class Heard:
    def __init__(self):
        self.all = []

    def publish(self, m):
        self.all.append(m)


def scanner(node, *more):
    n = node('depth_scan', 'DepthScan', 'camera_info:=true', 'height:=0.35', f'pitch:={-math.radians(15.0)}', 'min_pixels:=2', 'floor_slack_deg:=1.0', *more)
    n.pub = Heard()
    return n


def test_scan_of_a_real_camera_shows_the_wall_at_its_distance(node):
    n = scanner(node)
    n.on_image(image(wall_mm(), '16UC1'))
    assert n.pub.all == []                                                   # no lens data yet: no scan, the supervisor keeps the robot standing
    n.on_info(info())
    n.on_image(image(wall_mm(), '16UC1'))
    s = n.pub.all[-1]
    r = np.array(s.ranges)
    assert len(r) == 320 and s.angle_max == pytest.approx(1.5184 / 2, abs=1e-5)
    # the camera looks 15 deg up: at the height of the camera the plane "depth 2 m" is 2 m / cos 15 deg away
    assert np.nanmedian(r[150:170]) == pytest.approx(WALL / math.cos(math.radians(15.0)), abs=0.12)


@pytest.mark.parametrize('bad', [info('equidistant', D[:4]), CameraInfo(width=W, height=H), info(w=640, h=400)])
def test_unusable_lens_data_stop_the_scan(node, bad):
    n = scanner(node)
    n.on_info(bad)
    n.on_image(image(wall_mm(), '16UC1'))
    assert n.pub.all == []


def test_the_simulation_can_make_the_errors_of_a_real_camera(node):
    n = node('depth_scan', 'DepthScan', 'noise_seed:=3', 'height:=0.35', f'pitch:={-math.radians(15.0)}', 'noise.holes:=0.0')
    n.pub = Heard()
    d = np.full((200, 320), 4.0, np.float32)
    for _ in range(2):
        n.on_image(image(d, '32FC1'))
    a, b = (np.array(m.ranges)[100:220] for m in n.pub.all)
    assert not np.array_equal(a, b) and 0.002 < np.nanstd(a - b) < 0.2


class Tf:
    def lookup_transform(self, *_):
        t = TransformStamped()
        t.transform.rotation.w = 1.0
        return t


def test_pictures_of_a_real_camera_are_saved_in_the_shape_the_model_knows(node, tmp_path):
    n = node('picture_recorder', 'PictureRecorder', "robots:=['robot1']", "cameras:=['front']", 'mounts:=[0.1, 0.0, 0.35, 0.0, 15.0]', 'fov:=1.5184',
             'image:=[640, 400]', 'camera_info:=true', 'save_depth:=true', f'out_dir:={tmp_path}')
    n.tf = Tf()
    v = ('robot1', 'front')
    color = np.zeros((H, W, 3), np.uint8)
    color[:, :, 0] = 200                                                     # red, in rgb8
    folder = tmp_path / 'pictures' / 'robot1' / 'front'

    def send(sec):
        n.on_image(v, n.color, image(color, 'rgb8', sec))
        n.on_image(v, n.depth, image(wall_mm(), '16UC1', sec))
        n.work()
    send(1)
    assert n.count[v]['saved'] == 0 and n.count[v]['no_lens_data'] == 1
    n.on_info(v, info())
    n.keys[v] = type(n.keys[v])(0.3, 0.2)
    send(2)
    assert n.count[v]['saved'] == 1
    rgb, depth, seen = (cv2.imread(str(folder / p), f) for p, f in (('color/000001.jpg', 1), ('depth/000001.png', -1), ('covered.png', 0)))
    assert rgb.shape == (400, 640, 3) and depth.shape == (400, 640) and seen.shape == (400, 640)
    assert abs(int(rgb[200, 320, 2]) - 200) < 5 and rgb[200, 320, 0] < 10     # still red
    assert set(np.unique(depth)) <= {0, 2000} and ((depth > 0) == (seen > 0)).all() and (seen > 0).mean() > 0.9
    c = json.load(open(tmp_path / 'pictures' / 'camera.json'))
    assert (c['w'], c['h'], c['cx']) == (640, 400, 320.0) and c['real_cameras']['robot1/front']['w'] == W
    assert c['fl_x'] == pytest.approx(cal.ideal(640, 400, 1.5184).fx)


def recorder(node, folder, min_free_gb=0.0):
    """min_free_gb 0: how full the disk of this computer is must not change a test."""
    n = node('picture_recorder', 'PictureRecorder', "robots:=['robot1']", "cameras:=['front']", 'mounts:=[0.1, 0.0, 0.35, 0.0, 15.0]', 'fov:=1.5184',
             'image:=[640, 400]', 'camera_info:=true', 'save_depth:=true', f'out_dir:={folder}', f'min_free_gb:={float(min_free_gb)}')
    n.tf, n.said = Tf(), []
    n.get_logger = lambda: SimpleNamespace(error=lambda t, **_: n.said.append(t), info=lambda t, **_: None)
    n.on_info(('robot1', 'front'), info())
    return n, ('robot1', 'front')


def small(ms, colour=True):
    """The smallest picture with a time stamp of so many milliseconds; its content does not matter here."""
    m = image(np.zeros((2, 2, 3), np.uint8) if colour else np.zeros((2, 2), np.uint16), 'rgb8' if colour else '16UC1', 0)
    m.header.stamp.sec, m.header.stamp.nanosec = ms // 1000, ms % 1000 * 1000000
    return m


@pytest.mark.parametrize('late, pairs', [(0, 30), (12, 30), (-12, 30), (150, 0)])
def test_colour_and_depth_need_not_have_the_same_stamp(node, tmp_path, late, pairs):
    """30 pictures a second for a second. Some drivers stamp the two pictures of one moment differently; with equal stamps only, not one would be saved."""
    n, v = recorder(node, tmp_path)
    sent = sorted([(1000 + 33 * i, True) for i in range(30)] + [(1000 + 33 * i + late, False) for i in range(30 if pairs else 1)])
    for ms, colour in sent:
        n.on_image(v, n.color if colour else n.depth, small(ms, colour))
    assert n.count[v]['pairs'] == (pairs or 1)                                # one lonely depth picture finds one colour picture
    if pairs:
        assert 4 <= len(n.queue[v]) <= 6 and n.count[v]['too_slow'] == 0      # five a second are looked at, not thirty


def test_the_recorder_says_what_is_missing(node, tmp_path):
    n, v = recorder(node, tmp_path)
    n.summary()
    assert 'no colour picture on /robot1/color_front/image' in n.said.pop()
    n.on_image(v, n.color, small(1000))
    n.summary()
    assert 'no depth picture' in n.said.pop() and not n.said
    n.on_image(v, n.color, small(1300))
    n.on_image(v, n.depth, small(1300, False))
    n.summary()
    assert not n.said


def test_the_recorder_says_once_that_the_disk_is_full(node, tmp_path):
    n, _ = recorder(node, tmp_path, min_free_gb=1e6)
    n.with_info = False                                                       # nothing about missing pictures
    n.summary()
    n.summary()
    assert len(n.said) == 1 and 'left on the disk: no more pictures are saved' in n.said[0]
    with open(os.path.join(n.out, 'summary.json')) as fh:
        assert json.load(fh)['stopped_disk_full']


def test_the_scan_says_what_is_missing_and_does_not_look_at_every_picture(node):
    n, said = scanner(node), []
    n.get_logger = lambda: SimpleNamespace(error=lambda t, **_: said.append(t), info=lambda t, **_: None)
    n.say_silence()
    assert 'no depth picture on /depth' in said[-1]
    n.on_info(info())
    for i in range(31):
        m = image(wall_mm(), '16UC1', 1)
        m.header.stamp.nanosec = i * 33 * 10**6 % 10**9
        n.on_image(m)
    n.say_silence()
    assert len(said) == 1 and 8 <= len(n.pub.all) <= 11                       # 10 a second


def test_the_stand_in_of_a_camera_driver_gives_the_picture_back():
    """eval/camera_driver.py cuts the simulated picture and describes the rest as a lens: brought into the expected shape every pixel is where it was."""
    sys.path.insert(0, os.path.join(HERE, '..', 'eval'))
    import camera_driver
    depth = np.random.default_rng(0).uniform(0.5, 6.0, (200, 320))
    depth[50, 60], depth[51, 61] = np.inf, np.nan
    m = camera_driver.lens(320, 200, 1.5184)
    real = cal.from_info(m.width, m.height, m.k, m.d, m.distortion_model)
    sent = camera_driver.cut(camera_driver.millimetres(depth))
    assert sent.shape == (real.h, real.w) == (190, 314)
    back = cal.nearest(sent, cal.lookup(real, cal.ideal(320, 200, 1.5184)))
    assert np.nanmax(np.abs(back[10:, 6:] * 0.001 - np.where(np.isfinite(depth), depth, np.nan)[10:, 6:])) < 0.0006
    assert (back[:10] == 0).all() and (back[:, :6] == 0).all() and back[50, 60] == 20000 and back[51, 61] == 0


@pytest.mark.parametrize('sides, enough', [('three_sides', 3), ('one_side', 2)])
def test_only_pictures_that_are_needed_are_saved(node, tmp_path, sides, enough):
    """A wall 2 m ahead. Three pictures of it from one place (rule one_side: two) are enough there; without a map every picture counts."""
    from nav_msgs.msg import OccupancyGrid
    from std_msgs.msg import String
    n = node('picture_recorder', 'PictureRecorder', "robots:=['robot1']", "cameras:=['front']", 'mounts:=[0.0, 0.0, 0.35, 0.0, 15.0]', 'fov:=1.5184',
             f'out_dir:={tmp_path}', 'save_rule:=needed', f'sides:={sides}')
    v, at, clock = ('robot1', 'front'), [0.0], [100.0]
    n.now, n.told = lambda: clock[0], Heard()
    n.keys[v] = type(n.keys[v])(0.001, 9.0)
    n.best[v].sel = n.keys[v]

    class Moving(Tf):
        def lookup_transform(self, *a):
            t = super().lookup_transform(*a)
            t.transform.translation.y = at[0]
            return t
    n.tf = Moving()

    def drive(steps, sec):
        for i in range(steps):
            at[0] += 0.002
            n.on_image(v, n.color, image(np.zeros((400, 640, 3), np.uint8), 'rgb8', sec + i))
            n.on_image(v, n.depth, image(np.full((400, 640), 2.0, np.float32), '32FC1', sec + i))
            n.work()
        return n.count[v]['saved']
    assert drive(2, 1) == 2                                                  # no map: everything
    g = np.full((120, 120), -1, np.int8)
    g[20:100, 40:100], g[20:100, 100] = 0, 100                               # free from x = 0 to 3, a wall there, y = -1.5 to 2.5
    m = OccupancyGrid()
    m.info.resolution, m.info.width, m.info.height = 0.05, 120, 120
    m.info.origin.position.x, m.info.origin.position.y = -2.0, -2.5
    m.data = g.ravel().tolist()
    n.on_map(m)
    assert drive(6, 11) == enough and n.count[v]['not_needed'] == 8 - enough  # rule three_sides: one more made it three
    told = [json.loads(q.data) for q in n.told.all]
    assert len(told) == enough and told[0]['robot'] == 'robot1'
    n.on_other(String(data=json.dumps(told[0])))                             # our own come back on the same topic: counted once
    assert len(n.wanted.shots) == enough
    at[0] = 1.6                                                              # a new side; for one_side it adds only 0.5 m of wall, too little
    more = int(sides == 'three_sides')
    assert drive(2, 21) == enough + more                                     # the second one: a picture waits a moment for a better one (views.BestView)
    n.on_other(String(data=json.dumps(dict(told[0], robot='robot2'))))
    assert len(n.wanted.shots) == enough + more + 1
    clock[0] += 31.0                                                         # the map has been silent for too long
    assert drive(3, 31) == enough + more + 3


def test_an_unknown_rule_is_refused(node, tmp_path):
    with pytest.raises(ValueError, match='needed or all'):
        node('picture_recorder', 'PictureRecorder', "robots:=['robot1']", "cameras:=['front']", 'mounts:=[0.0, 0.0, 0.35, 0.0, 15.0]',
             f'out_dir:={tmp_path}', 'save_rule:=some')
