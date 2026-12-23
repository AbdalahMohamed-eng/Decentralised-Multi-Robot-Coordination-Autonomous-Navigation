#!/usr/bin/env python3
"""IMU -> odometry filter with the gyro's yaw bias removed (gyrobias.GyroBias). Thin node.

  in : imu    sensor_msgs/Imu (imu_broadcaster), wheels nav_msgs/Odometry (ackermann_controller)
  out: imu_corrected  sensor_msgs/Imu, only angular_velocity.z changed
Without wheel odometry the IMU is passed on with the last bias. Reports the bias once it has 5 s of standing time."""
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

import gyrobias


class ImuBias(Node):

    def __init__(self):
        super().__init__('imu_bias')
        self.g = gyrobias.GyroBias()
        self.reported = False
        self.pub = self.create_publisher(Imu, 'imu_corrected', 10)
        self.create_subscription(Odometry, 'wheels', self.on_wheels, qos_profile_sensor_data)
        self.create_subscription(Imu, 'imu', self.on_imu, qos_profile_sensor_data)

    def on_wheels(self, msg):
        self.g.wheels(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, msg.twist.twist.linear.x)

    def on_imu(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        msg.angular_velocity.z = self.g.rate(t, msg.angular_velocity.z)
        self.pub.publish(msg)
        if not self.reported and self.g.learned_s >= gyrobias.AVERAGE_S:
            self.reported = True
            self.get_logger().info(f'gyro yaw bias {self.g.bias:.5f} rad/s removed')


def main():
    rclpy.init()
    try:
        rclpy.spin(ImuBias())
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
