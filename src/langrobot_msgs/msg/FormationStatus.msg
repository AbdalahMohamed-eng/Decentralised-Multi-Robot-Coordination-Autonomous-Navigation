# Published latched on /langrobot/formation_status by formation_manager.
std_msgs/Header header
uint32 request_id
uint8 requested_formation
uint8 current_formation        # last VERIFIED formation
string state                   # FORMATION_ACTIVE, TRANSITIONING, ..., TRANSITION_FAILED, SAFE_STOP
string reason
uint8[] robot_id
uint8[] slot
float32[] target_s             # [m] behind the leader along its path
float32[] target_d             # [m] left of the path
float32[] slot_error           # [m] against the offsets currently commanded (leader: 0)
