#!/usr/bin/env python3
"""Frontier explorer for one robot on an unknown map.

Inputs: /map (SLAM Toolbox), TF map -> <robot>/base_footprint, Nav2 actions. Nothing else: no world
file, no prior map, no ground truth.

BOOT (short DriveOnHeading, so SLAM has something to grow from) -> IDLE -> PLAN (the Nav2 plan must
stay in known free space) -> DRIVE -> SETTLE -> IDLE, until a stop condition fires (logic.py).
Writes <out_dir>/map.pgm, map.yaml and exploration.json.
"""
import json
import math
import os

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose, DriveOnHeading, NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from langrobot_formation.frontiers import ExploreParams, OccGrid, frontier_key, path_is_safe, select_goal, write_map
from langrobot_formation.mission_logic import ExplorationSupervisor
from logic import stop_condition

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
STATUS = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_ABORTED: 'ABORTED',
          GoalStatus.STATUS_CANCELED: 'CANCELED'}


class Explorer(Node):

    def __init__(self):
        super().__init__('mapping_explorer')
        d = self.declare_parameter
        ns = d('robot_name', 'leader').value
        self.base_frame = f'{ns}/base_footprint'
        self.out_dir = os.path.expanduser(d('out_dir', '~/.ros/langrobot_stage1').value)
        self.limit = float(d('time_limit', 1200.0).value)             # [sim s] of exploration
        self.settle = float(d('settle_time', 3.0).value)
        self.goal_timeout = float(d('goal_timeout', 150.0).value)
        self.checks = int(d('completion_checks', 3).value)
        self.path_clearance = float(d('path_clearance', 0.28).value)
        self.boot_distance = float(d('bootstrap_distance', 2.0).value)
        self.boot_speed = float(d('bootstrap_speed', 0.15).value)
        # same values as the exploration section of swarm_factory.yaml
        self.xp = ExploreParams(min_frontier_size=0.5, goal_clearance=0.6, corridor_clearance=0.35,
                                view_distance=8.0, min_goal_distance=1.5, loop_margin=0.3, loop_max_unknown=0.7,
                                turn_radius=0.8)
        self.sup = ExplorationSupervisor(max_consecutive_failures=8, max_observations=2, recovery_enabled=False)
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.map_msg = None
        self.create_subscription(OccupancyGrid, '/map', lambda m: setattr(self, 'map_msg', m), LATCHED)
        self.state_pub = self.create_publisher(String, '/stage1/state', LATCHED)
        self.nav = ActionClient(self, NavigateToPose, f'/{ns}/navigate_to_pose')
        self.planner = ActionClient(self, ComputePathToPose, f'/{ns}/compute_path_to_pose')
        self.boot = ActionClient(self, DriveOnHeading, f'/{ns}/drive_on_heading')
        self.state, self.since, self.t_start, self.result = 'BOOT', 0.0, None, ''
        self.goal = self.key = self.future = self.goal_handle = self.grid = self.sel = self.entry = None
        self.goals, self.empty, self.boot_attempts, self.boot_result = [], 0, 0, ''
        self.create_timer(0.5, self.tick)
        self.publish('WAITING')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def publish(self, text):
        self.state_pub.publish(String(data=text))
        self.get_logger().info(text)

    def set(self, state):
        self.state, self.since = state, self.now()

    def pose(self):
        try:
            t = self.tf.lookup_transform('map', self.base_frame, rclpy.time.Time()).transform
        except TransformException:
            return None
        q = t.rotation
        return (t.translation.x, t.translation.y,
                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def stamped(self, x, y, yaw):
        p = PoseStamped()
        p.header.frame_id, p.header.stamp = 'map', self.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = float(x), float(y)
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return p

    # ------------------------------------------------------------ main loop
    def tick(self):
        if self.result:
            return
        now, pose = self.now(), self.pose()
        if self.t_start is None:
            if now <= 0.0 or self.map_msg is None or pose is None or not all(
                    c.server_is_ready() for c in (self.nav, self.planner, self.boot)):
                return
            self.t_start = self.since = now
            self.publish('BOOT')
        if now - self.t_start > self.limit:
            self.finish('TIME_LIMIT')
        elif self.state == 'BOOT':
            self.step_boot(now)
        elif self.state == 'SETTLE' and now - self.since >= self.settle:
            self.set('IDLE')
        elif self.state == 'IDLE' and pose is not None:
            self.step_idle(now, pose)
        elif self.state == 'PLAN':
            self.step_plan(now)
        elif self.state == 'DRIVE':
            self.step_drive(now)

    def step_boot(self, now):
        if self.future is None:
            if now - self.since < 2.0 and self.boot_attempts:
                return
            goal = DriveOnHeading.Goal()
            goal.target.x, goal.speed = self.boot_distance, self.boot_speed
            goal.time_allowance.sec = 90
            self.boot_attempts += 1
            self.future, self.goal_handle = self.boot.send_goal_async(goal), None
        elif self.future.done():
            answer = self.future.result()
            if self.goal_handle is None:
                if answer.accepted:
                    self.goal_handle, self.future = answer, answer.get_result_async()
                elif self.boot_attempts < 60:     # Nav2 lifecycle not active yet
                    self.future = None
                    self.since = now
                else:
                    self.boot_result = 'REJECTED'
                    self.future = None
                    self.set('SETTLE')
                return
            self.boot_result = STATUS.get(answer.status, 'UNKNOWN')
            self.future = self.goal_handle = None
            self.publish(f'start-up drive {self.boot_result} after {self.boot_attempts} attempt(s)')
            self.set('SETTLE')

    def select(self, grid, pose, blacklist):
        return select_goal(grid, pose, [], self.xp, blacklist,
                           skip=lambda f: self.sup.is_exhausted(frontier_key(f)))

    def step_idle(self, now, pose):
        m = self.map_msg
        grid = OccGrid.from_msg_data(m.data, m.info.width, m.info.height, m.info.resolution,
                                     m.info.origin.position.x, m.info.origin.position.y,
                                     self.xp.free_threshold, self.xp.occupied_threshold)
        sel = self.select(grid, pose, self.sup.plan_blacklist)
        # ignoring every Nav2 failure decides whether work is left
        unblocked = sel if not self.sup.plan_blacklist else self.select(grid, pose, [])
        left = unblocked.goal is not None
        self.empty = 0 if left else self.empty + 1
        fired = stop_condition(now - self.t_start, self.limit, left, sel.goal is None or self.sup.blocked(),
                               self.empty, self.checks, any(g['result'] == 'SUCCEEDED' for g in self.goals))
        if fired:
            reasons = {}
            for f in unblocked.frontiers:
                reasons[f.reason] = reasons.get(f.reason, 0) + 1
            self.publish(f'frontiers left unserved: {reasons}')
            self.finish(fired, reasons)
        elif not left:
            self.publish(f'no reachable unexplored frontier ({self.empty}/{self.checks})')
            self.set('SETTLE')
        else:
            self.goal, self.key, self.sel, self.grid = sel.goal, frontier_key(sel.frontier), sel, grid
            self.entry = {'goal_map': [round(v, 2) for v in sel.goal], 't_start': round(now, 1)}
            req = ComputePathToPose.Goal()
            req.goal, req.planner_id, req.use_start = self.stamped(*sel.goal), 'GridBased', False
            self.goal_handle, self.future = None, self.planner.send_goal_async(req)
            self.set('PLAN')

    def step_plan(self, now):
        if not self.future.done():
            if now - self.since > 15.0:
                self.reject('planner timeout')
            return
        answer = self.future.result()
        if self.goal_handle is None:
            if not answer.accepted:
                self.reject('planner rejected the request')
                return
            self.goal_handle, self.future = answer, answer.get_result_async()
            return
        poses = [(p.pose.position.x, p.pose.position.y) for p in answer.result.path.poses]
        if answer.status != GoalStatus.STATUS_SUCCEEDED or len(poses) < 2:
            self.reject('no Nav2 path')
            return
        ok, bad = path_is_safe(self.grid, self.sel.clearance, poses, self.path_clearance,
                               free_like=self.sel.free_like)
        if not ok:
            self.reject(f'path too narrow or through unknown at ({bad[0]:.2f}, {bad[1]:.2f})')
            return
        goal = NavigateToPose.Goal()
        goal.pose = self.stamped(*self.goal)
        self.goal_handle, self.future = None, self.nav.send_goal_async(goal)
        self.publish(f'goal {len(self.goals) + 1} ({self.goal[0]:.2f}, {self.goal[1]:.2f})')
        self.set('DRIVE')

    def step_drive(self, now):
        if self.goal_handle is None:
            if not self.future.done():
                return
            answer = self.future.result()
            if not answer.accepted:
                self.reject('NavigateToPose rejected')
                return
            self.goal_handle, self.future = answer, answer.get_result_async()
        elif self.future.done():
            result = STATUS.get(self.future.result().status, 'UNKNOWN')
            self.sup.on_nav_result(self.goal, self.key, result)
            self.record(result)
            self.set('SETTLE')
        elif now - self.since > self.goal_timeout and not self.entry.get('timeout'):
            self.entry['timeout'] = True
            self.goal_handle.cancel_goal_async()

    def reject(self, why):
        self.sup.on_plan_rejected(self.goal, why)
        self.record('REJECTED', why)
        self.set('IDLE')

    def record(self, result, reason=''):
        self.entry.update(result=result, t_end=round(self.now(), 1))
        if reason:
            self.entry['reason'] = reason
        self.goals.append(self.entry)
        self.publish(f'goal {len(self.goals)} {result} {reason}')
        self.goal = self.goal_handle = self.future = self.entry = None
        self.write_report()

    # ------------------------------------------------------------ end
    def finish(self, result, reasons=None):
        if self.goal_handle is not None and self.state in ('BOOT', 'DRIVE'):
            self.goal_handle.cancel_goal_async()
        if self.state == 'DRIVE' and self.entry:
            self.record('CUT_OFF', result)
        self.result = result
        m = self.map_msg
        write_map(os.path.join(self.out_dir, 'map'), m.data, m.info.width, m.info.height, m.info.resolution,
                  (m.info.origin.position.x, m.info.origin.position.y))
        self.write_report(reasons)
        self.publish(f'FINISHED {result}: {len(self.goals)} goals')

    def write_report(self, reasons=None):
        os.makedirs(self.out_dir, exist_ok=True)
        data = {'result': self.result, 't_start': self.t_start, 't_end': round(self.now(), 1),
                'time_limit_s': self.limit, 'boot': {'result': self.boot_result, 'attempts': self.boot_attempts},
                'goals': self.goals, 'supervisor': self.sup.summary(), 'frontiers_left': reasons or {}}
        path = os.path.join(self.out_dir, 'exploration.json')
        with open(path + '.tmp', 'w') as fh:
            json.dump(data, fh, indent=1)
        os.replace(path + '.tmp', path)


def main():
    rclpy.init()
    node = Explorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
