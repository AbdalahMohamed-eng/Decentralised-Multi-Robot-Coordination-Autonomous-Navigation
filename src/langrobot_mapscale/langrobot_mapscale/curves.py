"""Length of the shortest way a car-like robot can drive forward between two poses (Dubins, 1957). Pure numpy, no ROS.

Used by alloc.rank for robots with a forward camera: they must arrive with a heading, and turning into it costs a loop that the
straight or grid distance does not show (goal 2 m away, path 7 m: Gazebo run n1_rgbd_w2, 2026-12-23)."""
import math

import numpy as np

TWO_PI = 2.0 * math.pi


def dubins_length(pose, xs, ys, yaws, radius):
    """[m] from pose (x, y, yaw) to every (xs, ys, yaws), obstacles ignored. The two words with three arcs (goals nearer than
    about 4 radii) are left out: the planner's result is then a little shorter than this, never longer."""
    dx, dy = (np.asarray(xs, float) - pose[0]) / radius, (np.asarray(ys, float) - pose[1]) / radius
    d, th = np.hypot(dx, dy), np.arctan2(dy, dx)
    a, b = np.mod(pose[2] - th, TWO_PI), np.mod(np.asarray(yaws, float) - th, TWO_PI)
    sa, sb, ca, cb, cab = np.sin(a), np.sin(b), np.cos(a), np.cos(b), np.cos(a - b)

    def word(p2, first, last):
        p = np.sqrt(np.maximum(p2, 0.0))
        t, q = first(p), last(p)
        return np.where(p2 >= 0.0, np.mod(t, TWO_PI) + p + np.mod(q, TWO_PI), np.inf)
    lsl, rsr = np.arctan2(cb - ca, d + sa - sb), np.arctan2(ca - cb, d - sa + sb)
    best = np.minimum(word(2 + d * d - 2 * cab + 2 * d * (sa - sb), lambda p: lsl - a, lambda p: b - lsl),
                      word(2 + d * d - 2 * cab + 2 * d * (sb - sa), lambda p: a - rsr, lambda p: rsr - b))

    def lsr(p):
        return np.arctan2(-ca - cb, d + sa + sb) - np.arctan2(-2.0, p)

    def rsl(p):
        return np.arctan2(ca + cb, d - sa - sb) - np.arctan2(2.0, p)
    best = np.minimum(best, word(-2 + d * d + 2 * cab + 2 * d * (sa + sb), lambda p: lsr(p) - a, lambda p: lsr(p) - b))
    best = np.minimum(best, word(-2 + d * d + 2 * cab - 2 * d * (sa + sb), lambda p: a - rsl(p), lambda p: b - rsl(p)))
    return best * radius


def best_heading(pose, xs, ys, yaws, radius, slack=0.0):
    """(yaws, extra): for every goal the heading within +-slack [rad] with the shortest way, and how much longer that way is than
    the straight line [m]."""
    xs, ys, yaws = np.asarray(xs, float), np.asarray(ys, float), np.asarray(yaws, float)
    line = np.hypot(xs - pose[0], ys - pose[1])
    offs = np.array([0.0] if slack <= 0 else [0.0, -slack, -slack / 2, slack / 2, slack])
    ways = np.stack([dubins_length(pose, xs, ys, yaws + o, radius) for o in offs])
    k = np.argmin(ways - 1e-6 * (offs == 0.0)[:, None], axis=0)
    return yaws + offs[k], np.maximum(0.0, ways[k, np.arange(xs.size)] - line)
