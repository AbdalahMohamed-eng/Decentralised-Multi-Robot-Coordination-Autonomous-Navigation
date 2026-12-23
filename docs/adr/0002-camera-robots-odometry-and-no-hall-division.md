# ADR 0002: camera robots map on wheel + gyro odometry and do not divide the hall

Date: 2026-12-22. Status: proposed (made during the owner's night task; to be confirmed). Supplements ADR 0001, decisions 1 and 2, for
sensors that do not look all round. Evidence: docs/TEST_RESULTS.md 5z and 5ac.

## Context

With an 87 degree, 6 m depth camera the scan matcher of slam_toolbox put robot1 1.5 to 1.9 m and 26 to 47 degrees wrong (runs
n2_rgbd_c3, c4), also when it was held close to the odometry. Wheel odometry alone stayed within 0.35 m but was 23 degrees wrong
after tight curves (c5). The leader cannot measure a hall that lies behind the team's cameras: robot2's region offered no goal.

## Decision

1. No scan matching and no loop closing for sensors of kind `depth` (`config/slam_depth.yaml`).
2. Odometry = wheel speed + gyro yaw rate (robot_localization with the project's `ekf.yaml`), in the simulation and on robots.
3. The gyro's bias is measured at every stop (`imu_bias.py`), because an Ackermann robot cannot turn while its wheels stand still.
4. A team whose sensor does not look all round uses the cooperative allocation from the start instead of the hall's regions.

Rejected: visual odometry (rtabmap: a new dependency, CPU load for several robots on one computer; worth a later test);
gyro bias as an EKF state (robot_localization has none).

## Consequences

- Nothing corrects the drift of a camera robot. Long missions need landmarks, visual odometry or a wider sensor.
- Robots should stand still for about 10 s after power-up.
- If `imu_bias.py` stops, the filter gets no turning rate until it has restarted (respawn).
- LiDAR robots in the simulation are unchanged; physical LiDAR robots use the same odometry filter plus scan matching.
