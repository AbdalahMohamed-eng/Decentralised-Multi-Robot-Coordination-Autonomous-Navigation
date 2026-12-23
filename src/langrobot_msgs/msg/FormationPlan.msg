# Map-level result and progress of a ConfigureFormation request (swarm_mission, latched on
# /langrobot/formation_plan). PLANNED values are not measurements.
std_msgs/Header header
uint32 request_id
string formation
string action                    # PREVIEW | EXECUTE
string state                     # PLANNING | PREVIEW_READY | REJECTED | EXECUTING | VERIFYING | STATIC_HOLD |
                                 # DRIVABLE_ACTIVE | FROZEN | FAILED
string level                     # GEOMETRY_INVALID | GEOMETRY_VALID | ASSEMBLABLE (| DRIVABLE)
bool drivable
string reason
float64 anchor_x                 # world frame pose of the leader's slot
float64 anchor_y
float64 anchor_yaw
float64 anchor_ahead_m
float64[] slot_x                 # world frame
float64[] slot_y
float64[] slot_yaw
uint8[] robot_id                 # assignment: robot_id[i] -> slot[i]
uint8[] slot
string[] problems
string[] alternatives
float64 progress                 # 0..1 during EXECUTING
string metrics_json              # informational (planned / measured metrics); never used as a command
