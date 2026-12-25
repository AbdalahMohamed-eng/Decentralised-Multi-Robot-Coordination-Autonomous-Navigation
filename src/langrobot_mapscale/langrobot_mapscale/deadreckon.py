"""Odometry of an Ackermann robot from the way of its rear wheels and the turning rate of its gyro. ROS-free; node: scripts/wheel_gyro_odometry.py.

Used for robots without scan matching (depth camera, ADR 0002, 0004) instead of the robot_localization filter, which had two systematic errors
(found 2026-12-23 in the recordings of n4_rgbd_c8 and c9):
  - it smooths the wheel speed. The position lagged 0.3 s behind while the heading did not, so every start and stop in a curve left an error;
  - it takes base_footprint for the point that moves straight ahead. That point is the rear axle, REAR_AXLE_M behind it: up to 0.26 m of error,
    depending on the heading.
Here the rear axle's way is added up along the gyro's heading, everything at the time stamp of the measurement."""
import math
from collections import deque

import gyrobias

REAR_AXLE_M = 0.13            # base_footprint -> rear axle, backwards: ackermann_description/urdf/base.xacro, base_joint x -0.13
KEEP_S = 1.0                  # [s] of headings kept, to look up the one of a wheel message that arrives late
MAX_STEP_M = 0.5              # a jump of the wheel odometry (controller restarted) is not a way


class WheelGyro:

    def __init__(self, rear_axle: float = REAR_AXLE_M):
        self.axle = rear_axle
        self.bias = gyrobias.GyroBias()
        self.yaw, self.rate = 0.0, 0.0
        self.x, self.y = -rear_axle, 0.0                            # of the rear axle; base_footprint starts at (0, 0, 0)
        self.speed, self.wheel, self.way, self.turned = 0.0, None, 0.0, 0.0      # way [m] and angle [rad] without sign
        self.heads = deque()                                        # (t, yaw)
        self.places = deque()                                       # (t, x, y) of the rear axle

    def on_gyro(self, t: float, raw: float) -> None:
        """Gyro sample raw [rad/s] at time t [s]."""
        rate = self.bias.rate(t, raw)
        if self.heads:
            dt = t - self.heads[-1][0]
            if dt <= 0.0:
                return                                              # twice the same message, or out of order
            step = 0.5 * (rate + self.rate) * dt
            self.yaw += step
            self.turned += abs(step)
        self.rate = rate
        self.heads.append((t, self.yaw))
        while self.heads[-1][0] - self.heads[0][0] > KEEP_S:
            self.heads.popleft()

    def turn(self, angle: float) -> None:
        """Corrects the heading by angle [rad] from now on; the way driven so far stays."""
        self.yaw += angle
        self.heads = deque((t, yaw + angle) for t, yaw in self.heads)
        if self.wheel is not None:
            self.wheel = (*self.wheel[:3], self.wheel[3] + angle)

    def shift(self, dx: float, dy: float) -> None:
        """Corrects the place by (dx, dy) [m] from now on."""
        self.x, self.y = self.x + dx, self.y + dy
        self.places = deque((t, x + dx, y + dy) for t, x, y in self.places)

    def place(self, t: float) -> 'tuple | None':
        """(x, y) of base_footprint at time t, between two wheel messages or up to 0.2 s after the last one; None when nothing is known of that time."""
        if not self.places or not self.places[0][0] <= t <= self.places[-1][0] + 0.2:
            return None
        yaw = self.heading(t)
        t1, x, y = self.places[-1]
        if t >= t1:
            x, y = x + self.speed * (t - t1) * math.cos(yaw), y + self.speed * (t - t1) * math.sin(yaw)
        else:
            for (t0, x0, y0), (t1, x1, y1) in zip(list(self.places)[-2::-1], list(self.places)[:0:-1], strict=True):
                if t0 <= t:
                    k = (t - t0) / (t1 - t0)
                    x, y = x0 + k * (x1 - x0), y0 + k * (y1 - y0)
                    break
        return x + self.axle * math.cos(yaw), y + self.axle * math.sin(yaw)

    def heading(self, t: float) -> float:
        """Heading at time t: between two gyro samples, or a little ahead of the last one."""
        if not self.heads:
            return self.yaw
        last_t, last = self.heads[-1]
        if t >= last_t:
            return last + self.rate * min(t - last_t, 0.2)
        for (t0, a), (t1, b) in zip(list(self.heads)[-2::-1], list(self.heads)[:0:-1], strict=True):
            if t0 <= t:
                return a + (b - a) * (t - t0) / (t1 - t0)
        return self.heads[0][1]

    def on_wheels(self, t: float, x: float, y: float, speed: float) -> tuple:
        """Wheel odometry: position (x, y) as the controller adds it up and forward speed at time t. Only the length of the step between two
        messages is used, so a lost message costs nothing. Returns the pose of base_footprint at t."""
        self.bias.wheels(t, speed)
        yaw = self.heading(t)
        if self.wheel is not None:
            _, x0, y0, yaw0 = self.wheel
            step = math.hypot(x - x0, y - y0)
            if step <= MAX_STEP_M:
                step = math.copysign(step, speed if speed else 1.0)
                mid = 0.5 * (yaw + yaw0)
                self.x += step * math.cos(mid)
                self.y += step * math.sin(mid)
                self.way += abs(step)
        self.wheel, self.speed = (t, x, y, yaw), speed
        if not self.places or t > self.places[-1][0]:
            self.places.append((t, self.x, self.y))
            while t - self.places[0][0] > KEEP_S:
                self.places.popleft()
        return self.x + self.axle * math.cos(yaw), self.y + self.axle * math.sin(yaw), yaw
