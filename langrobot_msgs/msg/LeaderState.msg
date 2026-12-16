# State of the formation leader. Published by langrobot_formation/leader_state_publisher
# on /langrobot/leader_state at a fixed rate (default 20 Hz).
#
# Followers use header.stamp (sample time) + receive time for stale-data detection, and seq to
# detect dropped messages. The driven trajectory itself is published separately on
# /langrobot/leader_trajectory (langrobot_msgs/LeaderTrajectory, same frame, oldest -> newest).

uint8 STATUS_IDLE=0        # no active navigation goal, not moving
uint8 STATUS_NAVIGATING=1  # Nav2 NavigateToPose goal executing
uint8 STATUS_MOVING=2      # moving without an active Nav2 goal (teleop / manual)
uint8 STATUS_NOT_LOCALIZED=3  # localisation transform stale: followers must stop

std_msgs/Header header     # stamp = time the pose was sampled; frame_id = formation frame (map)
uint32 seq                 # incremented on every publish
uint8 robot_id             # permanent id of the leader (config/robots.yaml)

geometry_msgs/Pose pose    # leader base_footprint pose in header.frame_id
float64 yaw                # [rad], convenience copy of the pose orientation
float64 linear_velocity    # [m/s], forward speed from wheel odometry
float64 angular_velocity   # [rad/s]
float64 curvature          # [1/m], angular/linear (0 when nearly stopped)
float64 distance_travelled # [m], monotonic arc length driven since start

uint8 status
