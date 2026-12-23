#!/usr/bin/env python3
"""Ultrasonic sensors of a physical robot: board on a serial port (usonic.py) -> sensor_msgs/Range for ultrasonic_safety. NOT TESTED ON A ROBOT.

  out: /<ns>/ultrasonic/<name>   stamped with the time of the measurement (now - age)
Parameters: port; names, fov, min_range, max_range (one entry per sensor, from ultrasonic.yaml, given by the launch file).
nothing in range -> inf, sensor broken -> nan. Port lost, board silent or repeating itself -> nothing is published: the supervisor then stops the
robot (SENSOR_FAILURE after stale_timeout). The port is opened again every second."""
import os
import termios

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Range

import usonic


def open_port(path):
    fd = os.open(path, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
    a = termios.tcgetattr(fd)
    a[0] = a[1] = a[3] = 0
    a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    a[4] = a[5] = termios.B115200
    termios.tcsetattr(fd, termios.TCSANOW, a)
    return fd


class UltrasonicSerial(Node):

    def __init__(self):
        super().__init__('ultrasonic_serial')
        self.port = str(self.declare_parameter('port', '').value)
        keys = ('names', 'fov', 'min_range', 'max_range')
        cols = [list(self.declare_parameter(k, d).value) for k, d in zip(keys, ([''], [0.0], [0.0], [0.0]), strict=True)]
        self.sensors = [dict(zip(('name', *keys[1:]), row, strict=True)) for row in zip(*cols, strict=True)]
        if [s['name'] for s in self.sensors] != usonic.NAMES:
            raise ValueError(f'the sensors of ultrasonic.yaml are not in the order of the protocol: {usonic.NAMES}')
        self.pubs = [self.create_publisher(Range, f"ultrasonic/{s['name']}", qos_profile_sensor_data) for s in self.sensors]
        self.fd, self.stream, self.told = None, usonic.Stream(), (0, 0)
        self.connect()
        self.create_timer(0.01, self.read)
        self.create_timer(1.0, self.watch)

    def connect(self):
        try:
            self.fd, self.stream = open_port(self.port), usonic.Stream()
            self.get_logger().info(f'ultrasonic board on {self.port}')
        except (OSError, termios.error) as ex:
            self.fd = None
            self.get_logger().error(f'ultrasonic board not reachable ({ex}): the robot stays stopped', throttle_duration_sec=5.0)

    def read(self):
        if self.fd is None:
            return
        try:
            data = os.read(self.fd, 4096)
        except BlockingIOError:
            return
        except OSError as ex:
            self.get_logger().error(f'ultrasonic board lost ({ex}): the robot stops')
            os.close(self.fd)
            self.fd = None
            return
        now = self.get_clock().now()
        for r in self.stream.feed(data):
            s, m = self.sensors[r.index], Range()
            m.header.stamp = (now - Duration(seconds=r.age_s)).to_msg()
            m.header.frame_id = f"{self.get_namespace().strip('/')}/ultrasonic_{s['name']}_link".lstrip('/')
            m.radiation_type = Range.ULTRASOUND
            m.field_of_view, m.min_range, m.max_range = float(s['fov']), float(s['min_range']), float(s['max_range'])
            m.range = r.range_m if not r.range_m > m.max_range else float('inf')
            self.pubs[r.index].publish(m)

    def watch(self):
        if self.fd is None:
            self.connect()
        now = (self.stream.bad, self.stream.repeated)
        if now != self.told and self.fd is not None:
            self.get_logger().warning(f'ultrasonic board: {now[0]} broken and {now[1]} repeated lines so far')
        self.told = now


def main():
    rclpy.init()
    try:
        rclpy.spin(UltrasonicSerial())
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
