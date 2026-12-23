"""Leader communication node.

Samples the leader pose in the formation frame (map, from SLAM via TF) and its wheel-odometry
velocity, records the DRIVEN trajectory, and publishes:

  /langrobot/leader_state             langrobot_msgs/LeaderState     (state_rate, default 20 Hz)
  /langrobot/leader_trajectory        langrobot_msgs/LeaderTrajectory (trajectory_rate, 10 Hz)
  /langrobot/leader_trajectory_path   nav_msgs/Path                  (same data, for RViz)

Parameter ``publish_enabled`` (dynamic) can be set to false to simulate a communication loss.
A message on /langrobot/reseed_trajectory (geometry_msgs/PoseStamped; only the yaw is used)
replaces the recorded history by a straight seed with that heading ending at the current leader
position (swarm mode: the assembled column), keeping the distance travelled continuous.
/langrobot/trajectory_control (std_msgs/String), swarm column backup:
  'pause'  : stop recording (the leader is about to reverse along its own path); the published
             distance_travelled stays at the last recorded sample
  'rewind' : project the leader onto its recorded path (last few metres), drop everything after
             that point, and resume recording from there
"""
import math

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener, TransformException

from langrobot_msgs.msg import LeaderState, LeaderTrajectory
from langrobot_formation.trajectory import Trajectory


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class LeaderStatePublisher(Node):

    def __init__(self):
        super().__init__('leader_state_publisher')
        self.leader = self.declare_parameter('leader_name', 'leader').value
        self.robot_id = int(self.declare_parameter('robot_id', 0).value)   # permanent id (robots.yaml)
        self.frame = self.declare_parameter('global_frame', 'map').value
        self.base_frame = self.declare_parameter('base_frame', f'{self.leader}/base_footprint').value
        self.state_rate = self.declare_parameter('state_rate', 20.0).value
        self.traj_every = max(1, int(round(self.state_rate / self.declare_parameter('trajectory_rate', 10.0).value)))
        self.sample_spacing = self.declare_parameter('sample_spacing', 0.05).value
        self.history_length = self.declare_parameter('history_length', 12.0).value
        self.seed_length = self.declare_parameter('seed_length', 6.0).value
        self.publish_enabled = self.declare_parameter('publish_enabled', True).value
        self.add_on_set_parameters_callback(self._on_params)
        self.tf_timeout = float(self.declare_parameter('localization_timeout', 1.0).value)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.state_pub = self.create_publisher(LeaderState, '/langrobot/leader_state', 10)
        self.traj_pub = self.create_publisher(LeaderTrajectory, '/langrobot/leader_trajectory', 10)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.path_pub = self.create_publisher(Path, '/langrobot/leader_trajectory_path', latched)

        self.v = 0.0
        self.w = 0.0
        self.nav_active = False
        self.create_subscription(Odometry, f'/{self.leader}/odom', self._on_odom, 20)
        self.create_subscription(GoalStatusArray, f'/{self.leader}/navigate_to_pose/_action/status',
                                 self._on_nav_status, 10)

        self.xs, self.ys, self.ss = [], [], []
        self.reseed = None
        self.create_subscription(PoseStamped, '/langrobot/reseed_trajectory', self._on_reseed, 10)
        self.paused = False
        self.rewind = False
        self.create_subscription(String, '/langrobot/trajectory_control', self._on_traj_control, 10)
        self.seq = 0
        self.tick = 0
        self.create_timer(1.0 / self.state_rate, self._on_timer)
        self.get_logger().info(
            f'Leader state publisher: {self.base_frame} in {self.frame}, {self.state_rate:.0f} Hz')

    def _on_params(self, params):
        for p in params:
            if p.name == 'publish_enabled':
                self.publish_enabled = bool(p.value)
                self.get_logger().warn(f'publish_enabled -> {self.publish_enabled}')
        return SetParametersResult(successful=True)

    def _on_odom(self, msg):
        self.v = msg.twist.twist.linear.x
        self.w = msg.twist.twist.angular.z

    def _on_nav_status(self, msg):
        self.nav_active = any(s.status == GoalStatus.STATUS_EXECUTING for s in msg.status_list)

    def _on_traj_control(self, msg):
        if msg.data == 'pause':
            self.paused = True
        elif msg.data == 'rewind':
            self.rewind = True
        self.get_logger().info(f'trajectory control: {msg.data}')

    def _do_rewind(self, x, y):
        tr = Trajectory(self.xs, self.ys, self.ss)
        s, lat, _ = tr.project(x, y, max(self.ss[-1] - 4.0, self.ss[0]), self.ss[-1])
        keep = [i for i, si in enumerate(self.ss) if si < s - 1e-6]
        px, py, _ = tr.sample(s)
        self.xs = [self.xs[i] for i in keep] + [px]
        self.ys = [self.ys[i] for i in keep] + [py]
        self.ss = [self.ss[i] for i in keep] + [s]
        self.paused = False
        self.get_logger().info(f'Trajectory rewound to s={s:.2f} (leader {lat:+.2f} m off the path)')

    def _on_reseed(self, msg):
        self.reseed = yaw_from_quat(msg.pose.orientation)

    def _seed(self, x, y, yaw, s0=0.0):
        """Straight segment behind the pose: holds the initial column formation."""
        self.xs, self.ys, self.ss = [], [], []
        n = int(self.seed_length / self.sample_spacing)
        for i in range(n, 0, -1):
            d = i * self.sample_spacing
            self.xs.append(x - d * math.cos(yaw))
            self.ys.append(y - d * math.sin(yaw))
            self.ss.append(s0 - d)
        self.xs.append(x)
        self.ys.append(y)
        self.ss.append(s0)
        self.get_logger().info(f'Trajectory seeded at ({x:.2f}, {y:.2f}, yaw {yaw:.2f})')

    def _on_timer(self):
        try:
            tf = self.tf_buffer.lookup_transform(self.frame, self.base_frame, rclpy.time.Time())
        except TransformException as e:
            self.get_logger().warn(f'No TF {self.frame}->{self.base_frame}: {e}',
                                   throttle_duration_sec=5.0)
            self._publish_not_localized()
            return
        t = tf.transform.translation
        q = tf.transform.rotation
        yaw = yaw_from_quat(q)
        if not self.xs:
            self._seed(t.x, t.y, yaw)
        elif self.reseed is not None:
            s0 = self.ss[-1] + math.hypot(t.x - self.xs[-1], t.y - self.ys[-1])
            self._seed(t.x, t.y, self.reseed, s0)
            self.reseed = None

        if self.rewind:
            self.rewind = False
            self._do_rewind(t.x, t.y)
        step = math.hypot(t.x - self.xs[-1], t.y - self.ys[-1])
        if self.paused:
            step = 0.0                       # reversing along the recorded path: do not record it
        elif step >= self.sample_spacing:
            self.xs.append(t.x)
            self.ys.append(t.y)
            self.ss.append(self.ss[-1] + step)
            step = 0.0
            # Trim history, always keeping enough points to cover every follower slot.
            while len(self.ss) > 2 and self.ss[1] < self.ss[-1] - self.history_length:
                del self.xs[0], self.ys[0], self.ss[0]
        distance = self.ss[-1] + step

        if not self.publish_enabled:
            return
        stamp = tf.header.stamp
        if stamp.sec == 0 and stamp.nanosec == 0:
            stamp = self.get_clock().now().to_msg()

        st = LeaderState()
        st.header.stamp = stamp
        st.header.frame_id = self.frame
        st.seq = self.seq
        st.robot_id = self.robot_id
        st.pose.position.x, st.pose.position.y, st.pose.position.z = t.x, t.y, 0.0
        st.pose.orientation = q
        st.yaw = yaw
        st.linear_velocity = self.v
        st.angular_velocity = self.w
        st.curvature = self.w / self.v if abs(self.v) > 0.02 else 0.0
        st.distance_travelled = distance
        age = (self.get_clock().now() - rclpy.time.Time.from_msg(stamp)).nanoseconds * 1e-9
        if age > self.tf_timeout:            # SLAM or odometry stopped: the pose is frozen, not valid
            st.status = LeaderState.STATUS_NOT_LOCALIZED
            st.header.stamp = self.get_clock().now().to_msg()
        elif self.nav_active:
            st.status = LeaderState.STATUS_NAVIGATING
        elif abs(self.v) > 0.02:
            st.status = LeaderState.STATUS_MOVING
        else:
            st.status = LeaderState.STATUS_IDLE
        self.state_pub.publish(st)

        if self.tick % self.traj_every == 0:
            tr = LeaderTrajectory()
            tr.header = st.header
            tr.seq = self.seq
            tr.robot_id = self.robot_id
            tr.x, tr.y, tr.s = list(self.xs), list(self.ys), list(self.ss)
            if not self.paused:               # paused (column backup): only the recorded path
                tr.x.append(t.x)
                tr.y.append(t.y)
                tr.s.append(distance)
            self.traj_pub.publish(tr)
            if self.tick % (self.traj_every * 5) == 0:
                path = Path()
                path.header = st.header
                for x, y in zip(tr.x, tr.y, strict=False):
                    ps = PoseStamped()
                    ps.header = st.header
                    ps.pose.position.x, ps.pose.position.y = x, y
                    ps.pose.orientation.w = 1.0
                    path.poses.append(ps)
                self.path_pub.publish(path)
        self.seq += 1
        self.tick += 1

    def _publish_not_localized(self):
        """B-26: the leader process is alive but has no pose (localisation stalled): keep the heartbeat
        and say NOT_LOCALIZED, so followers stop and the monitor reports LOCALISATION_INVALID instead of
        COMMUNICATION_LOST. Nothing is published before the first valid pose."""
        if not self.publish_enabled or not self.xs:
            return
        st = LeaderState()
        st.header.stamp = self.get_clock().now().to_msg()
        st.header.frame_id = self.frame
        st.seq = self.seq
        st.robot_id = self.robot_id
        st.pose.position.x, st.pose.position.y = self.xs[-1], self.ys[-1]
        st.pose.orientation.w = 1.0
        st.distance_travelled = self.ss[-1]
        st.status = LeaderState.STATUS_NOT_LOCALIZED
        self.state_pub.publish(st)
        self.seq += 1


def main(args=None):
    rclpy.init(args=args)
    node = LeaderStatePublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
