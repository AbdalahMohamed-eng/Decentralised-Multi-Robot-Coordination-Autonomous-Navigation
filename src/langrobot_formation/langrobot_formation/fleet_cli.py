"""Operator tool for the SOFTWARE stop (not a substitute for a hardware emergency stop).

    ros2 run langrobot_formation fleet_cli status
    ros2 run langrobot_formation fleet_cli estop
    ros2 run langrobot_formation fleet_cli reset  <operator>
    ros2 run langrobot_formation fleet_cli resume <operator> <code shown by status>
    ros2 run langrobot_formation fleet_cli clear  <robot>      # after repairing a latched fault
    ros2 run langrobot_formation fleet_cli regoal <operator>   # send the preserved goal again
"""
import json
import sys
import time

import rclpy
from std_msgs.msg import Bool, String


def main(args=None):
    argv = sys.argv[1:]
    if not argv or argv[0] not in ('status', 'estop', 'reset', 'resume', 'clear', 'regoal'):
        print(__doc__)
        return 2
    rclpy.init(args=args)
    node = rclpy.create_node('fleet_cli')
    cmd_pub = node.create_publisher(String, '/langrobot/operator_command', 10)
    stop_pub = node.create_publisher(Bool, '/langrobot/estop', 10)
    status = {}
    node.create_subscription(String, '/langrobot/fleet_status', lambda m: status.update(json.loads(m.data)), 10)
    end = time.time() + 5.0
    while time.time() < end and (cmd_pub.get_subscription_count() == 0 or not status):
        if argv[0] == 'estop':
            stop_pub.publish(Bool(data=True))          # reaches the robots even without the monitor
        rclpy.spin_once(node, timeout_sec=0.1)
    if argv[0] == 'estop':
        for _ in range(10):
            stop_pub.publish(Bool(data=True))
            rclpy.spin_once(node, timeout_sec=0.05)
    elif argv[0] != 'status':
        cmd_pub.publish(String(data=' '.join(argv)))
    t0 = time.time()
    while time.time() - t0 < 1.5:
        rclpy.spin_once(node, timeout_sec=0.1)
    print(json.dumps(status, indent=1) if status else 'no fleet status received')
    node.destroy_node()
    rclpy.shutdown()
    return 0 if status else 1


if __name__ == '__main__':
    sys.exit(main())
