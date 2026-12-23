"""Per-robot ultrasonic safety supervisor and command arbiter (one instance in each /<ns>).

Command path (the ONLY publisher to the Ackermann controller's reference is this node):

    nominal controller ──/<ns>/cmd_vel_nominal──► ultrasonic_safety ──/<ns>/cmd_vel_stamped──► ackermann_controller
      (follower_controller, leader Nav2 via twist_stamper, swarm_mission during assembly/recovery)

Inputs : /<ns>/ultrasonic/{front,front_left,front_right} (sensor_msgs/Range)
         /<ns>/cmd_vel_nominal (geometry_msgs/TwistStamped), /<ns>/odom (nav_msgs/Odometry)
Outputs: /<ns>/cmd_vel_stamped (TwistStamped, possibly slowed down or zero)
         /<ns>/safety_status (langrobot_msgs/SafetyStatus, 20 Hz)

The decision logic is ultrasonic_logic.SafetySupervisor (unit-tested). This node only forwards
or reduces commands: it can slow down or stop the robot, never steer around an obstacle.
A nominal command older than ``nominal_timeout`` is not forwarded; the controller's reference
timeout then stops the robot. Reversing commands pass through flagged (front sensors only).
"""
import dataclasses
import math
import os
import random
import time

import rclpy
import yaml
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Range
from std_msgs.msg import Bool, String

from langrobot_msgs.msg import SafetyStatus
from langrobot_formation.fleet_logic import StopGate
from langrobot_formation.ultrasonic_logic import (EMERGENCY_STOP, SENSOR_FAILURE, STATUS_NAMES, SafetySupervisor,
                                                  SensorGeometry, params_from_dict)


class UltrasonicSafety(Node):

    def __init__(self):
        super().__init__('ultrasonic_safety')
        self.robot_id = int(self.declare_parameter('robot_id', 0).value)
        self.ns = self.declare_parameter('robot_name', 'leader').value
        cfg_file = self.declare_parameter('config_file', '').value
        self.nominal_timeout = float(self.declare_parameter('nominal_timeout', 0.25).value)
        with open(cfg_file) as fh:
            cfg = yaml.safe_load(fh)
        params = dict(cfg.get('defaults', {}))
        params.update((cfg.get('robots') or {}).get(self.robot_id, {}) or {})
        sensors = [SensorGeometry(**s) for s in cfg['sensors']]
        self.sup = SafetySupervisor(sensors, params_from_dict(params))
        self.names = [s.name for s in sensors]

        # Software stops (fleet_logic.StopGate; NOT safety-rated): /langrobot/estop acts directly;
        # with require_safety_authority the robot also stops whenever the fleet monitor's heartbeat
        # is lost and stays stopped until an explicit operator resume.
        self.gate = StopGate(require_heartbeat=bool(self.declare_parameter('require_safety_authority', False).value),
                             timeout=float(self.declare_parameter('heartbeat_timeout', 0.5).value))
        self.scan_topic = self.declare_parameter('required_scan_topic', '').value   # leader: its LiDAR
        self.scan_timeout = float(self.declare_parameter('scan_timeout', 0.5).value)
        wait_topic = self.declare_parameter('wait_topic', '').value                # leader: wait for column
        self.scan_rx = None
        self.wait_reason, self.wait_rx = '', None
        self.instance = f'{os.getpid()}-{time.time_ns()}'
        self.was_blocked = False
        # TEST HOOK: probability of losing inter-robot messages (1.0 = radio link down). The robot's
        # own sensors, odometry and command path are unaffected.
        self.declare_parameter('radio_loss', 0.0)
        self.cmd_pub = self.create_publisher(TwistStamped, f'/{self.ns}/cmd_vel_stamped', 10)
        self.create_subscription(Bool, '/langrobot/estop', self._on_estop, 10)
        self.create_subscription(String, '/langrobot/safety_state', self._on_safety_state, 10)
        if self.scan_topic:
            self.create_subscription(LaserScan, self.scan_topic, self._on_scan, qos_profile_sensor_data)
        if wait_topic:
            self.create_subscription(String, wait_topic, self._on_wait, 10)
        self.status_pub = self.create_publisher(SafetyStatus, f'/{self.ns}/safety_status', 10)
        for s in self.names:
            self.create_subscription(Range, f'/{self.ns}/ultrasonic/{s}',
                                     lambda m, s=s: self._on_range(s, m), qos_profile_sensor_data)
        self.create_subscription(TwistStamped, f'/{self.ns}/cmd_vel_nominal', self._on_nominal, 10)
        self.create_subscription(Odometry, f'/{self.ns}/odom', self._on_odom, 20)
        self.nominal = None          # (v, w, rx_time)
        self.v_meas = 0.0
        self.last_out_v = 0.0
        self.last = None
        self.prev_status = None
        self.create_timer(0.05, self._on_timer)
        self.get_logger().info(f'Ultrasonic safety for robot {self.robot_id} ({self.ns}): '
                               f'{self.names}, brake {self.sup.p.brake_decel} m/s^2, latency {self.sup.p.latency} s')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _radio_ok(self):
        loss = self.get_parameter('radio_loss').value
        return loss <= 0.0 or random.random() >= loss

    def _on_estop(self, msg):
        if msg.data and self._radio_ok():
            self.gate.estop()
            self._send(0.0, 0.0, '')

    def _on_safety_state(self, msg):
        if not self._radio_ok():
            return
        try:
            self.gate.on_state(msg.data, self.now())
        except ValueError as ex:
            self.get_logger().error(f'bad safety state {msg.data!r}: {ex}', throttle_duration_sec=2.0)

    def _on_scan(self, msg):
        self.scan_rx = self.now()

    def _on_wait(self, msg):
        if self._radio_ok():
            self.wait_reason, self.wait_rx = msg.data, self.now()

    def _override(self, d, now):
        """Stops that do not come from the ultrasonic sensors. They only ever remove motion."""
        stop = self.gate.blocked(now)
        if stop is None and self.was_blocked:
            self.nominal = None          # a command received while stopped is never replayed
        self.was_blocked = stop is not None
        status = SafetyStatus.STATUS_REMOTE_STOP
        if stop is None and not self._lidar_ok(now):
            stop, status = 'LiDAR stream missing or stale', SENSOR_FAILURE
        if stop is None and self.wait_reason:
            stop = 'waiting for column: ' + self.wait_reason
        if stop is None:
            return d
        if d.status in (SENSOR_FAILURE,):
            status = SENSOR_FAILURE
        return dataclasses.replace(d, v=0.0, w=0.0, status=status, allowed_speed=0.0, detail=stop)

    def _lidar_ok(self, now):
        return not self.scan_topic or (self.scan_rx is not None and now - self.scan_rx <= self.scan_timeout)

    def _on_range(self, name, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.sup.on_range(name, msg.range, self.now(), stamp if stamp > 0.0 else None)

    def _on_odom(self, msg):
        self.v_meas = msg.twist.twist.linear.x

    def _on_nominal(self, msg):
        self.nominal = (msg.twist.linear.x, msg.twist.angular.z, self.now())
        self._arbitrate(publish=True, frame=msg.header.frame_id)

    def _arbitrate(self, publish, frame=''):
        now = self.now()
        fresh = self.nominal is not None and now - self.nominal[2] <= self.nominal_timeout
        v_nom, w_nom = (self.nominal[0], self.nominal[1]) if fresh else (0.0, 0.0)
        d = self._override(self.sup.decide(v_nom, w_nom, self.v_meas, now), now)
        if self.nominal is None:
            fresh = False
        self.last = (d, v_nom)
        if publish and fresh:
            self._send(d.v, d.w, frame)
        elif d.v == 0.0 and abs(self.last_out_v) > 1e-6:
            self._send(0.0, 0.0, frame)          # stop now, not at the next nominal message
        if d.status != self.prev_status:
            text = f'robot {self.robot_id} ({self.ns}): {STATUS_NAMES.get(d.status, "REMOTE_STOP")} {d.detail}'
            # rclpy forbids changing the severity of one logging call site: separate calls.
            if d.status in (EMERGENCY_STOP, SENSOR_FAILURE, SafetyStatus.STATUS_REMOTE_STOP):
                self.get_logger().warn(text)
            else:
                self.get_logger().info(text)
            self.prev_status = d.status
        return d

    def _send(self, v, w, frame):
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = frame or f'{self.ns}/base_footprint'
        m.twist.linear.x, m.twist.angular.z = float(v), float(w)
        self.cmd_pub.publish(m)
        self.last_out_v = v

    def _on_timer(self):
        d = self._arbitrate(publish=False)
        v_nom = self.last[1]
        st = SafetyStatus()
        st.header.stamp = self.get_clock().now().to_msg()
        st.header.frame_id = f'{self.ns}/base_footprint'
        st.robot_id = self.robot_id
        st.robot_name = self.ns
        st.status = d.status
        st.sensor_names = list(self.names)
        st.ranges = [float(d.ranges[n]) for n in self.names]
        st.free_distance = float(d.free_distance) if not math.isnan(d.free_distance) else math.nan
        st.stopping_distance = float(d.stopping_distance) if not math.isnan(d.stopping_distance) else math.nan
        st.nominal_speed = float(v_nom)
        st.allowed_speed = float(d.allowed_speed) if math.isfinite(d.allowed_speed) else float(v_nom)
        st.reverse_unmonitored = bool(d.reverse_unmonitored)
        st.detail = d.detail
        st.stop_latched = self.gate.latch is not None
        st.stop_reason = self.gate.latch or ''
        st.authority_counter = int(self.gate.counter)
        st.front_sensors_ok = bool(d.front_ok)
        # rear health is evaluated every cycle, independent of the direction commanded
        st.rear_sensors_ok = bool(self.sup.rear) and not self.sup._failures(self.sup.rear, self.now())
        st.has_lidar = bool(self.scan_topic)
        st.lidar_ok = self._lidar_ok(self.now())
        st.supervisor_instance = self.instance
        if not self._radio_ok():
            return
        self.status_pub.publish(st)


def main(args=None):
    rclpy.init(args=args)
    node = UltrasonicSafety()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node._send(0.0, 0.0, '')
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
