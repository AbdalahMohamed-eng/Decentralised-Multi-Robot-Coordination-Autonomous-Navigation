"""Yaw rate of a cheap gyro without its constant error. ROS-free (scripts/imu_bias.py is the node).

The odometry filter takes the turning rate from the gyro alone (ackermann_bringup/config/ekf.yaml). A bias of 0.0005 to
0.001 rad/s, normal for a MEMS gyro, turned the heading of robots STANDING STILL by 1 deg in 25 s (Gazebo run n4_rgbd_c7,
2026-12-22), i.e. 20 to 30 deg in a 10 min mission. An Ackermann robot cannot turn while its wheels stand still, so every
stop measures the bias."""

STILL_SPEED = 0.01      # [m/s] wheel speed below this counts as standing (the slowest commanded speed is 0.08 m/s)
SETTLE_S = 0.5          # [s] standing this long before samples count (the body still rocks after braking)
AVERAGE_S = 5.0         # PROVISIONAL [s] time constant of the bias average
MAX_BIAS = 0.05         # PROVISIONAL [rad/s] (2.9 deg/s) more is no bias: the robot is being turned by hand, or the gyro is broken
STALE_S = 0.5           # [s] without wheel odometry nothing is learned and nothing is set to zero


class GyroBias:

    def __init__(self):
        self.bias = 0.0
        self.learned_s = 0.0                # total standing time used
        self.still_since = None
        self.wheel_t = None
        self.last_t = None

    def wheels(self, t: float, speed: float) -> None:
        """Wheel odometry: forward speed [m/s] at time t [s]."""
        self.wheel_t = t
        if abs(speed) > STILL_SPEED:
            self.still_since = None
        elif self.still_since is None:
            self.still_since = t

    def rate(self, t: float, raw: float) -> float:
        """Corrected yaw rate [rad/s] for the gyro sample raw at time t; exactly 0.0 while the robot stands."""
        dt = 0.0 if self.last_t is None else min(max(t - self.last_t, 0.0), 0.1)
        self.last_t = t
        standing = (self.still_since is not None and self.wheel_t is not None and t - self.wheel_t <= STALE_S
                    and t - self.still_since >= SETTLE_S)
        if not standing or abs(raw) > MAX_BIAS:
            return raw - self.bias
        self.learned_s += dt
        if dt > 0.0:
            self.bias += (raw - self.bias) * dt / min(max(self.learned_s, dt), AVERAGE_S)
        return 0.0
