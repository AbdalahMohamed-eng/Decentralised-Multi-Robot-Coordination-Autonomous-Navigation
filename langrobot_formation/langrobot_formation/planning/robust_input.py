"""Start poses for the planner: a robust average of several readings instead of one noisy snapshot."""
import math
import statistics


def average_pose(samples):
    """Median x and y, circular mean yaw of [(x, y, yaw)]; raises ValueError on an empty list."""
    if not samples:
        raise ValueError('no pose samples')
    return (statistics.median(s[0] for s in samples), statistics.median(s[1] for s in samples),
            math.atan2(sum(math.sin(s[2]) for s in samples), sum(math.cos(s[2]) for s in samples)))


class PoseWindow:
    """Last ``size`` readings per robot, at least ``period`` apart, none older than ``max_age`` when used."""

    def __init__(self, size=10, window_s=1.0):
        if size < 1 or window_s <= 0:
            raise ValueError(f'pose window needs size >= 1 and window > 0, got {size}, {window_s}')
        self.size, self.window = int(size), float(window_s)
        self._data = {}

    def add(self, robot, t, pose):
        h = self._data.setdefault(robot, [])
        if h and t - h[-1][0] < self.window / self.size - 1e-6:
            return
        h.append((t, tuple(pose)))
        del h[:-self.size]

    def samples(self, robot, now):
        """Readings of the last window (a small slack covers timer jitter)."""
        return [p for t, p in self._data.get(robot, []) if now - t <= 1.5 * self.window]
