# Slot offsets the followers track right now (ramped by formation_manager during a transition).
std_msgs/Header header
uint8[] robot_id
uint8[] slot
float32[] path_offset          # [m] behind the leader along its path
float32[] lateral_offset       # [m] left of the path
