# State of one follower. Every follower publishes on the shared topic /langrobot/follower_states
# (robot_name identifies the sender). Used for inter-robot gap safety, the leader's
# teammate LiDAR filter, RViz markers and metrics.

uint8 STATUS_WAITING=0      # no leader state / trajectory received yet
uint8 STATUS_TRACKING=1     # tracking its slot on the leader's driven trajectory
uint8 STATUS_HOLDING=2      # at its slot, leader stopped -> holding position
uint8 STATUS_COMM_LOST=3    # leader data stale -> stopped
uint8 STATUS_SAFETY_STOP=4  # robot ahead too close or cross-track error too large -> stopped
uint8 STATUS_ASSEMBLING=5   # swarm mode: formation control not active yet (the assembly
                            # coordinator drives the robot); pose is still published
uint8 STATUS_RECOVERING=6   # swarm mode: coordinated column backup in progress (the mission
                            # coordinator drives the robot); pose is still published
uint8 STATUS_NOT_LOCALIZED=7  # no valid position: stopped; pose = last known good pose

std_msgs/Header header
uint8 robot_id                    # permanent id from config/robots.yaml (1..255)
string robot_name
uint8 slot_index                  # 1..N, position in the formation
uint8 status

geometry_msgs/Pose pose           # actual pose (odometry-based, in header.frame_id)
geometry_msgs/Point reference     # desired slot position on the leader's trajectory
float64 along_track_error         # [m] arc-length error, + = follower behind its slot
float64 cross_track_error         # [m] lateral distance from the (offset) trajectory, + = left
float64 gap_ahead                 # [m] centre distance to the closest robot ahead (inf if none)
float64 cmd_linear_velocity       # [m/s] commanded
float64 cmd_curvature             # [1/m] commanded
float64 leader_state_age          # [s] age of the last leader state on receipt
