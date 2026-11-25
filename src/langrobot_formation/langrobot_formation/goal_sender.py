"""Send a list of Nav2 NavigateToPose goals (in the `map` frame) to the leader, one by one.

ros2 run langrobot_formation goal_sender --ros-args -p goals:="[4.0, 0.0, 0.0]" -p use_sim_time:=true
"""
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node


def main(args=None):
    rclpy.init(args=args)
    node = Node('goal_sender')
    node.declare_parameter('goals', [4.0, 0.0, 0.0])   # flat [x, y, yaw, x, y, yaw, ...]
    node.declare_parameter('frame', 'map')
    goals = list(node.get_parameter('goals').value)
    frame = node.get_parameter('frame').value
    client = ActionClient(node, NavigateToPose, 'navigate_to_pose')
    node.get_logger().info('waiting for navigate_to_pose ...')
    client.wait_for_server()
    for k in range(0, len(goals) - 2, 3):
        x, y, yaw = goals[k:k + 3]
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = frame
        goal.pose.header.stamp = node.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(x), float(y)
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        node.get_logger().info(f'goal {k // 3 + 1}: ({x:.2f}, {y:.2f}, {yaw:.2f})')
        send = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, send)
        handle = send.result()
        if not handle.accepted:
            node.get_logger().error('goal rejected')
            break
        res = handle.get_result_async()
        rclpy.spin_until_future_complete(node, res)
        node.get_logger().info(f'goal {k // 3 + 1} finished, status={res.result().status}')
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
