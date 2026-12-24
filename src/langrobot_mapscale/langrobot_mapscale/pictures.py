"""Pictures of the robots' colour cameras for a 2D-to-3D model: camera numbers, choice of pictures, positions. ROS-free
(node: scripts/picture_recorder.py, after the run: eval/pictures_dataset.py).

Axes of a camera here (OpenCV): x right, y down, z forward, in metres. A robot frame has x forward, y left, z up."""
import math

import numpy as np

# robot frame (x forward, y left, z up) <- camera axes (x right, y down, z forward)
CAMERA_IN_LINK = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
DEPTH_UNIT_M = 0.001            # one step of the saved 16 bit depth picture; 0 = nothing measured


def intrinsics(width: int, height: int, fov: float) -> dict:
    """Pinhole camera with square pixels; fov = horizontal field of view [rad]. The centre of the first pixel is at (0.5, 0.5)."""
    if width < 2 or height < 2 or not 0.0 < fov < math.pi:
        raise ValueError(f'camera {width} x {height}, fov {fov}: out of range')
    f = width / 2 / math.tan(fov / 2)
    return {'w': int(width), 'h': int(height), 'fl_x': f, 'fl_y': f, 'cx': width / 2, 'cy': height / 2}


def rotation(q) -> np.ndarray:
    """3 x 3 matrix of a quaternion (x, y, z, w)."""
    x, y, z, w = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def camera_matrix(position, q) -> np.ndarray:
    """4 x 4 matrix world <- camera axes, from the pose of the camera's link (x forward) in the world."""
    m = np.eye(4)
    m[:3, :3], m[:3, 3] = rotation(q) @ CAMERA_IN_LINK, position
    return m


def mount(x: float, y: float, z: float, yaw: float, up: float):
    """(position, quaternion xyzw) of a camera on the robot: x forward, y left, z above the floor [m], turned yaw to the left and up [deg]."""
    a, b = math.radians(yaw) / 2, -math.radians(up) / 2            # first about z, then about the camera's own y axis (down is positive)
    return (x, y, z), (-math.sin(a) * math.sin(b), math.cos(a) * math.sin(b), math.sin(a) * math.cos(b), math.cos(a) * math.cos(b))


def camera_of_robot(base, on_robot):
    """Pose (position, quaternion xyzw) of a camera in the world: base = pose of the robot's base in the world, on_robot = mount(...)."""
    (p, q), (c, r) = base, on_robot
    x, y, z, w = q
    a, b, g, d = r
    return tuple(np.asarray(p, float) + rotation(q) @ np.asarray(c, float)), (
        w * a + x * d + y * g - z * b, w * b - x * g + y * d + z * a, w * g + x * b - y * a + z * d, w * d - x * a - y * b - z * g)


def heading(q) -> float:
    """Direction [rad] in the map in which a camera link with this quaternion looks."""
    f = rotation(q)[:, 0]
    return math.atan2(f[1], f[0])


def planar_matrix(x: float, y: float, yaw: float, on_robot) -> np.ndarray:
    """World <- camera axes for a robot that stands level at (x, y, yaw); on_robot = mount(...)."""
    c, s = math.cos(yaw), math.sin(yaw)
    base = np.array([[c, -s, 0.0, x], [s, c, 0.0, y], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]])
    return base @ camera_matrix(*on_robot)


def opengl(m) -> np.ndarray:
    """The same camera with OpenGL axes (x right, y up, z backward), as nerfstudio's transforms.json wants it."""
    return np.asarray(m, float) @ np.diag([1.0, -1.0, -1.0, 1.0])


def back_project(depth, cam: dict, m, step: int = 1):
    """Points [m] in the world (n x 3) of the pixels with a depth > 0 [m, along z], and their rows and columns."""
    d = np.asarray(depth, float)[::step, ::step]
    r, c = np.nonzero(np.isfinite(d) & (d > 0))
    z = d[r, c]
    r, c = r * step, c * step
    p = np.column_stack([(c + 0.5 - cam['cx']) / cam['fl_x'] * z, (r + 0.5 - cam['cy']) / cam['fl_y'] * z, z])
    return p @ m[:3, :3].T + m[:3, 3], r, c


def project(points, cam: dict, m):
    """World points (n x 3) -> column, row (as numbers, pixel i covers i to i + 1) and depth in the camera at m. Depth <= 0: behind it."""
    p = (np.asarray(points, float) - m[:3, 3]) @ m[:3, :3]
    z = np.where(p[:, 2] > 1e-6, p[:, 2], np.nan)
    return p[:, 0] / z * cam['fl_x'] + cam['cx'], p[:, 1] / z * cam['fl_y'] + cam['cy'], p[:, 2]


def depth_to_png(depth) -> np.ndarray:
    """Depth picture [m] as 16 bit numbers of DEPTH_UNIT_M; what is not measured, too far or too near becomes 0."""
    d = np.asarray(depth, float)
    ok = np.isfinite(d) & (d > 0) & (d < 65535 * DEPTH_UNIT_M)
    return np.where(ok, np.rint(np.where(ok, d, 0.0) / DEPTH_UNIT_M), 0).astype(np.uint16)


class Keyframes:
    """Is the camera's place new enough: the first, and then one after every step_m driven or turn_rad turned since the last remembered one."""

    def __init__(self, step_m: float, turn_rad: float):
        if step_m <= 0 or turn_rad <= 0:
            raise ValueError('step_m and turn_rad must be positive')
        self.step, self.turn, self.last = step_m, turn_rad, None

    def new(self, x: float, y: float, yaw: float) -> bool:
        if self.last is None:
            return True
        lx, ly, lyaw = self.last
        return math.hypot(x - lx, y - ly) >= self.step or abs(math.remainder(yaw - lyaw, 2 * math.pi)) >= self.turn

    def remember(self, x: float, y: float, yaw: float):
        self.last = (x, y, yaw)

    def wants(self, x: float, y: float, yaw: float) -> bool:
        """True (and remembered) when the camera's place is new enough."""
        if not self.new(x, y, yaw):
            return False
        self.remember(x, y, yaw)
        return True


class Selection:
    """Which pictures of one camera are saved. At least step_m or turn_rad lie between two saved ones. A picture that is not needed (needed(): views.Wanted)
    is not saved, and the camera is looked at again after a third of the step: what the robot was sent for may come into view a little later."""

    def __init__(self, step_m: float, turn_rad: float):
        self.kept, self.looked = Keyframes(step_m, turn_rad), Keyframes(step_m / 3, turn_rad / 3)

    def wants(self, x: float, y: float, yaw: float, needed=None) -> bool:
        """The caller must call saved() when the picture is on the disk."""
        if not self.kept.new(x, y, yaw):
            return False
        return needed is None or (self.looked.wants(x, y, yaw) and needed())

    def saved(self, x: float, y: float, yaw: float):
        self.kept.remember(x, y, yaw)
