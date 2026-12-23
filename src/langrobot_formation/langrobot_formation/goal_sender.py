"""Send NavigateToPose goals to the leader's Nav2 (sequentially) and report the results.

Examples
  ros2 run langrobot_formation goal_sender --goal 3.0 0.0 0.0
  ros2 run langrobot_formation goal_sender --goal 2 0 0 --goal 4 2 1.57 --pause 3
  ros2 run langrobot_formation goal_sender --scenario left_turn
  ros2 run langrobot_formation goal_sender --scenario straight --cancel-after 6   # stop test
  ros2 run langrobot_formation goal_sender --cancel                               # cancel all

Scenarios are read from langrobot_bringup/config/test_scenarios.yaml (or --scenario-file).
"""
import argparse
import math
import os
import sys
import time

import rclpy
import yaml
from action_msgs.srv import CancelGoal
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from action_msgs.msg import GoalStatus


STATUS = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_ABORTED: 'ABORTED',
          GoalStatus.STATUS_CANCELED: 'CANCELED'}


def load_scenario(name, path):
    if path is None:
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory('langrobot_bringup'), 'config', 'test_scenarios.yaml')
    with open(path) as f:
        data = yaml.safe_load(f)
    if name not in data['scenarios']:
        sys.exit(f'Unknown scenario {name!r}; available: {", ".join(data["scenarios"])}')
    return [tuple(g) for g in data['scenarios'][name]['goals']]


class GoalSender(Node):

    def __init__(self, ns, frame):
        super().__init__('langrobot_goal_sender')
        self.frame = frame
        self.client = ActionClient(self, NavigateToPose, f'/{ns}/navigate_to_pose')
        self.cancel_cli = self.create_client(CancelGoal, f'/{ns}/navigate_to_pose/_action/cancel_goal')
        self.pose = None
        from geometry_msgs.msg import PoseStamped
        from rclpy.qos import QoSProfile, DurabilityPolicy
        from langrobot_msgs.msg import LeaderState
        self.goal_pub = self.create_publisher(
            PoseStamped, '/langrobot/leader_goal', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(LeaderState, '/langrobot/leader_state', self._on_state, 10)

    def _on_state(self, m):
        self.pose = (m.pose.position.x, m.pose.position.y, m.yaw, m.distance_travelled)

    def wait_server(self, timeout=60.0):
        if not self.client.wait_for_server(timeout_sec=timeout):
            sys.exit('navigate_to_pose action server not available')

    def cancel_all(self):
        if not self.cancel_cli.wait_for_service(timeout_sec=5.0):
            self.get_logger().error('cancel service not available')
            return
        fut = self.cancel_cli.call_async(CancelGoal.Request())
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        self.get_logger().info('Cancel request sent (all goals)')

    def go(self, x, y, yaw, cancel_after=None):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self.frame
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        start_pose = self.pose
        t0 = time.time()
        self.get_logger().info(f'GOAL -> ({x:.2f}, {y:.2f}, yaw {yaw:.2f}) from {fmt(start_pose)}')
        self.goal_pub.publish(goal.pose)
        fut = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut)
        handle = fut.result()
        if not handle.accepted:
            self.get_logger().error('Goal REJECTED')
            return 'REJECTED'
        res_fut = handle.get_result_async()
        while not res_fut.done():
            rclpy.spin_once(self, timeout_sec=0.1)
            if cancel_after is not None and time.time() - t0 > cancel_after:
                self.get_logger().warn(f'Cancelling goal after {cancel_after:.1f} s (stop test)')
                cf = handle.cancel_goal_async()
                rclpy.spin_until_future_complete(self, cf)
                cancel_after = None
        status = STATUS.get(res_fut.result().status, str(res_fut.result().status))
        dt = time.time() - t0
        end = self.pose
        err = math.hypot(end[0] - x, end[1] - y) if end else float('nan')
        driven = (end[3] - start_pose[3]) if (end and start_pose) else float('nan')
        self.get_logger().info(
            f'RESULT {status} in {dt:.1f} s wall | final {fmt(end)} | dist to goal {err:.2f} m | '
            f'driven {driven:.2f} m')
        return status


def fmt(p):
    return 'unknown' if p is None else f'({p[0]:.2f}, {p[1]:.2f}, yaw {p[2]:.2f})'


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--goal', nargs=3, type=float, action='append', metavar=('X', 'Y', 'YAW'))
    ap.add_argument('--scenario')
    ap.add_argument('--scenario-file')
    ap.add_argument('--pause', type=float, default=2.0, help='seconds between sequential goals')
    ap.add_argument('--cancel-after', type=float, help='cancel the first goal after N s (stop test)')
    ap.add_argument('--cancel', action='store_true', help='cancel all active goals and exit')
    ap.add_argument('--namespace', default='leader')
    ap.add_argument('--frame', default='map')
    args, ros_args = ap.parse_known_args()
    rclpy.init(args=ros_args)
    node = GoalSender(args.namespace, args.frame)
    try:
        if args.cancel:
            node.cancel_all()
            return
        goals = list(args.goal or [])
        if args.scenario:
            goals += load_scenario(args.scenario, args.scenario_file)
        if not goals:
            ap.error('give --goal X Y YAW, --scenario NAME or --cancel')
        node.wait_server()
        t_end = time.time() + 3.0
        while node.pose is None and time.time() < t_end:
            rclpy.spin_once(node, timeout_sec=0.1)
        results = []
        for i, g in enumerate(goals):
            results.append(node.go(*g, cancel_after=args.cancel_after if i == 0 else None))
            if i + 1 < len(goals):
                t_end = time.time() + args.pause
                while time.time() < t_end:
                    rclpy.spin_once(node, timeout_sec=0.1)
        node.get_logger().info(f'ALL RESULTS: {results}')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
