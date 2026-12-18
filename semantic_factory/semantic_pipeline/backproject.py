"""Pixel + depth -> 3D world point, and an oriented-box fit to back-projected points. numpy only, no ROS.

Camera optical frame: z forward, x right, y down. `T_world_cam` is a 4x4 camera-to-world transform
(= T_world_base @ T_base_cam; the base->camera mounting is INTERFACE.md item 5, still unknown).
"""
import numpy as np


def intrinsics(fx, fy, cx, cy):
    return np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]])


def backproject(uv, depth, K, T_world_cam):
    """uv: (N,2) pixels; depth: (N,) z-depth along the optical axis in metres. Returns (N,3) world points."""
    uv = np.atleast_2d(np.asarray(uv, dtype=float))
    z = np.asarray(depth, dtype=float).reshape(-1)
    x = (uv[:, 0] - K[0, 2]) / K[0, 0] * z
    y = (uv[:, 1] - K[1, 2]) / K[1, 1] * z
    pc = np.stack([x, y, z, np.ones_like(z)], axis=1)
    return (np.asarray(T_world_cam, dtype=float) @ pc.T).T[:, :3]


def project(points_world, K, T_world_cam):
    """Inverse of backproject, for tests and for checking mounting transforms. Returns (uv (N,2), depth (N,))."""
    p = np.atleast_2d(np.asarray(points_world, dtype=float))
    T = np.linalg.inv(np.asarray(T_world_cam, dtype=float))
    pc = (T @ np.concatenate([p, np.ones((len(p), 1))], axis=1).T).T[:, :3]
    z = pc[:, 2]
    return np.stack([K[0, 0] * pc[:, 0] / z + K[0, 2], K[1, 1] * pc[:, 1] / z + K[1, 2]], axis=1), z


def pose_to_T(x, y, z, roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch), np.cos(yaw), np.sin(yaw)
    R = np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                  [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                  [-sp, cp * sr, cp * cr]])
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, [x, y, z]
    return T


# optical frame (z fwd, x right, y down) expressed in a ROS body frame (x fwd, y left, z up)
R_BODY_OPTICAL = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])


def optical_pose(x, y, z, yaw, pitch=0.0):
    """Camera-to-world transform for a camera at (x,y,z) looking along heading `yaw` (ROS body convention)."""
    T = pose_to_T(x, y, z, 0.0, pitch, yaw)
    T[:3, :3] = T[:3, :3] @ R_BODY_OPTICAL
    return T


def oriented_box_from_points(points, min_points=5):
    """Yaw-only box (cx,cy,cz,yaw,sx,sy,sz) from world points: PCA on the horizontal plane gives the heading (mod 180 deg),
    extents along the principal axes and the z range give the size. Returns None if there are too few points."""
    p = np.asarray(points, dtype=float)
    if len(p) < min_points:
        return None
    xy = p[:, :2]
    mu = xy.mean(axis=0)
    w, v = np.linalg.eigh(np.cov((xy - mu).T))
    major = v[:, 1]
    yaw = float(np.arctan2(major[1], major[0]))
    c, s = np.cos(yaw), np.sin(yaw)
    u = (xy - mu) @ np.array([c, s])
    q = (xy - mu) @ np.array([-s, c])
    lo_u, hi_u, lo_q, hi_q = u.min(), u.max(), q.min(), q.max()
    cxy = mu + 0.5 * (lo_u + hi_u) * np.array([c, s]) + 0.5 * (lo_q + hi_q) * np.array([-s, c])
    z0, z1 = p[:, 2].min(), p[:, 2].max()
    return (float(cxy[0]), float(cxy[1]), float(0.5 * (z0 + z1)), yaw, float(hi_u - lo_u), float(hi_q - lo_q), float(z1 - z0))
