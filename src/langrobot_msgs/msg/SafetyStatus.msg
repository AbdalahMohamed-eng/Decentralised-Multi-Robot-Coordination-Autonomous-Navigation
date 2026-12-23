# Output of one robot's ultrasonic safety supervisor (langrobot_formation/ultrasonic_safety),
# published on /<namespace>/safety_status at the supervision rate.
#
# The supervisor sits between the nominal controller and the Ackermann controller:
#   nominal cmd (/<ns>/cmd_vel_nominal) -> supervisor -> /<ns>/cmd_vel_stamped
# It can only slow down or stop the robot; it does not plan detours.

uint8 STATUS_CLEAR=0              # no valid return within detection range
uint8 STATUS_OBSTACLE_DETECTED=1  # something within detection range, nominal speed still safe
uint8 STATUS_SLOWING_DOWN=2       # obstacle in the swept path: speed reduced to stop in time
uint8 STATUS_EMERGENCY_STOP=3     # free distance <= stopping distance: commanded speed 0
uint8 STATUS_SENSOR_FAILURE=4     # a sensor is missing, stale or invalid: fail-safe stop
uint8 STATUS_REMOTE_STOP=5        # software E-stop, swarm hold, heartbeat lost or leader waiting

std_msgs/Header header
uint8 robot_id
string robot_name
uint8 status

float32[] ranges                  # filtered range per sensor [m], +inf = nothing detected, NaN = invalid
string[] sensor_names             # same order as ranges (front, front_left, front_right)
float32 free_distance             # [m] obstacle distance along the predicted swept path (inf if none)
float32 stopping_distance         # [m] needed at the current speed (latency + braking + margin)
float32 nominal_speed             # [m/s] requested by the nominal controller
float32 allowed_speed             # [m/s] sent to the Ackermann controller
bool reverse_unmonitored          # reverse was requested without healthy rear sensing (refused)
string detail

# software stop acknowledgement and sensor health (read by fleet_monitor)
bool stop_latched                 # E-stop / swarm hold / heartbeat loss latched on this robot
string stop_reason
uint32 authority_counter          # newest resume counter this robot has seen
bool front_sensors_ok
bool rear_sensors_ok
bool has_lidar                    # this supervisor requires a LiDAR stream
bool lidar_ok
string supervisor_instance        # changes when the supervisor process restarts
