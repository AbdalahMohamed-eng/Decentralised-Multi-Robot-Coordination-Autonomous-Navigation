# The leader's DRIVEN trajectory (actual poses, not the Nav2 plan), oldest -> newest.
# Published by leader_state_publisher on /langrobot/leader_trajectory (default 10 Hz).
#
# s[i] is the absolute arc length of point i, on the same scale as
# LeaderState.distance_travelled. Old points are trimmed from the front, so absolute arc
# lengths let followers keep a continuous along-path coordinate. Points with s < 0 are the
# straight "seed" segment behind the leader's start pose, which holds the initial formation.

std_msgs/Header header   # frame_id = formation frame (map)
uint32 seq
uint8 robot_id          # permanent id of the leader that drove this path
float64[] x
float64[] y
float64[] s
