# Leader state broadcast used by the column-formation followers.
# header.frame_id is the formation frame (the leader's odom frame, e.g. "leader/odom").
# All poses/paths are expressed in that frame.
std_msgs/Header header
uint32 seq                       # incremented by 1 per message; gaps indicate loss
geometry_msgs/Pose pose          # leader reference point (rear-axle odometry pose)
geometry_msgs/Twist twist        # linear.x = forward speed [m/s], angular.z = yaw rate [rad/s]
float32 steering_angle           # [rad], derived from v and yaw rate via the bicycle model
nav_msgs/Path trail              # executed path, oldest -> newest (last pose == leader)
nav_msgs/Path plan               # Nav2 global plan ahead of the leader (may be empty)
