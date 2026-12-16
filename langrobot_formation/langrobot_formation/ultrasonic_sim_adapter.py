"""SIMULATION ONLY: turns the Gazebo ultrasonic beams into sensor_msgs/Range.

Gazebo Fortress has no sonar sensor. Per robot two wide gpu_lidar beams are rendered
(ackermann_description/urdf/ultrasonic.xacro: front_array 180 deg x 3 rows, rear_array 170 deg),
bridged as LaserScan on /<ns>/ultrasonic/<array>/scan; each ultrasonic cone reading is the nearest
hit point inside that cone (ultrasonic_logic.virtual_ranges). This node publishes what a real ultrasonic driver would publish:
/<ns>/ultrasonic/<sensor> (sensor_msgs/Range, radiation ULTRASOUND), range = nearest valid
return, +inf when nothing is within [min_range, max_range] (REP 117). One node serves all robots.
On hardware this node is replaced by the sensor driver; the safety supervisor is unchanged.
"""
import math

import numpy as np
import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Range

from langrobot_formation.ultrasonic_logic import DEFAULT_SENSORS, REAR_SENSORS, SensorGeometry, virtual_ranges


class UltrasonicSimAdapter(Node):

    def __init__(self):
        super().__init__('ultrasonic_sim_adapter')
        robots = list(self.declare_parameter('robots', ['leader']).value)
        sensors = list(self.declare_parameter('sensors', ['front', 'front_left', 'front_right']).value)
        self.fov = float(self.declare_parameter('field_of_view', 0.2618).value)
        self.min_range = float(self.declare_parameter('min_range', 0.03).value)
        self.max_range = float(self.declare_parameter('max_range', 2.5).value)
        self.rear_fov = float(self.declare_parameter('rear_field_of_view', 0.5236).value)
        # TEST HOOKS (fault injection): keys like 'follower_1/rear'; empty strings are ignored.
        self.declare_parameter('drop', [''])      # stop publishing (disconnected / stale sensor)
        self.declare_parameter('invalid', [''])   # publish NaN (sensor reports garbage)
        self.declare_parameter('stuck_clear', [''])  # plausible but WRONG: always reports nothing
        self.declare_parameter('frozen', [''])    # repeats an old measurement time (stuck driver)
        self.old_stamp = {}
        # Cone readings are derived from two simulated wide beams per robot (ultrasonic.xacro).
        cfg_file = self.declare_parameter('config_file', '').value
        geometry = DEFAULT_SENSORS + REAR_SENSORS
        if cfg_file:
            with open(cfg_file) as fh:
                geometry = [SensorGeometry(**s) for s in yaml.safe_load(fh)['sensors']]
        geometry = [g for g in geometry if g.name in sensors]
        # array name -> (origin x in base_footprint, beam yaw, sensors it serves)
        self.arrays = {
            'front_array': (float(self.declare_parameter('front_array_x', 0.17).value), 0.0,
                            [g for g in geometry if not g.rear]),
            'rear_array': (float(self.declare_parameter('rear_array_x', -0.175).value), math.pi,
                           [g for g in geometry if g.rear])}
        self.pubs = {}
        for ns in robots:
            for s in sensors:
                key = f'/{ns}/ultrasonic/{s}'
                self.pubs[key] = self.create_publisher(Range, key, 10)
            for arr, (_, _, served) in self.arrays.items():
                if served:
                    self.create_subscription(LaserScan, f'/{ns}/ultrasonic/{arr}/scan',
                                             lambda m, ns=ns, arr=arr: self._on_array(ns, arr, m),
                                             qos_profile_sensor_data)
        self.get_logger().info(f'{len(self.pubs)} ultrasonic sensors ({len(robots)} robots x {len(sensors)})')

    def _on_array(self, ns, arr, scan):
        x0, yaw0, served = self.arrays[arr]
        r = np.asarray(scan.ranges, dtype=float)
        n = max(1, int(round((scan.angle_max - scan.angle_min) / scan.angle_increment)) + 1) \
            if scan.angle_increment > 0 else len(r)
        a = yaw0 + scan.angle_min + (np.arange(len(r)) % n) * scan.angle_increment   # all rows share angles
        ok = np.isfinite(r) & (r <= self.max_range)
        r, a = np.maximum(r[ok], 0.0), a[ok]
        ranges = virtual_ranges(x0 + r * np.cos(a), r * np.sin(a), served)
        for g in served:
            self._publish(f'/{ns}/ultrasonic/{g.name}', scan.header, ranges[g.name], f'{ns}/ultrasonic_{g.name}_link')

    def _on_scan(self, key, scan):
        valid = [r for r in scan.ranges if math.isfinite(r) and self.min_range <= r <= self.max_range]
        self._publish(key, scan.header, min(valid) if valid else math.inf)

    def _publish(self, key, header, value, frame=None):
        name = key.replace('/ultrasonic', '').lstrip('/')
        if name in self.get_parameter('drop').value:
            return
        out = Range()
        out.header.stamp = header.stamp
        out.header.frame_id = frame or header.frame_id
        out.radiation_type = Range.ULTRASOUND
        out.field_of_view = self.rear_fov if '/rear' in key else self.fov
        out.min_range = self.min_range
        out.max_range = self.max_range
        out.range = float(value)
        if name in self.get_parameter('invalid').value:
            out.range = math.nan
        if name in self.get_parameter('stuck_clear').value:
            out.range = math.inf
        if name in self.get_parameter('frozen').value:
            out.header.stamp = self.old_stamp.setdefault(key, out.header.stamp)
        else:
            self.old_stamp.pop(key, None)
        self.pubs[key].publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = UltrasonicSimAdapter()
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
