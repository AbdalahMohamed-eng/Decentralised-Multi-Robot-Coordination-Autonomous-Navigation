#!/usr/bin/env python3
"""Drive one robot through a narrow passage in Gazebo with the explorer's own Nav2 calls, and check the track.

    drive_through.py <out_dir> <world> <passage>      (launched by eval/drive_through.sh with explorer:=false)

The robot drives in legs, as the explorer does in short hops: a goal must lie inside the global costmap, which only
covers the robot's own SLAM map (a goal 8 m ahead of a robot that has not moved is "out of costmap"). Each leg goes to
the farthest point of the centre line start -> through -> goal that is known and not lethal in
/robot1/global_costmap/costmap, along a run of such points from the robot; the last leg goes to the goal itself.
Each leg: ComputePathToPose (planner GridBased) then FollowPath (controller FollowPath, goal checker
general_goal_checker), the same actions and ids as scripts/explorer.py. The track is map -> robot1/base_footprint from
TF at TRACK_HZ (sim time), over all legs. eval/check_worlds.check_passage() scores the planned path
and the track on the true map; the result is eval/check_worlds.drive_through_verdict() (crossed, clearance >= 0.5 m,
end within 0.25 m of the last planned path's end; the distance to the requested goal is logged, not judged).
The drive stops after the final leg's FollowPath succeeds. Writes drive_through.json; exit status 0 only if the drive
succeeded and the verdict passes.
"""
import json
import math
import os
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from nav2_msgs.action import ComputePathToPose, FollowPath
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import check_worlds  # noqa: E402

NS = 'robot1'
TRACK_HZ = 10.0           # [Hz] TF samples of the driven track
SERVER_WAIT_S = 900.0     # [wall s] Nav2 comes up 5 s after SLAM, slower under load
# re-checks of a too-short leg before 'no progress': 5 x 2 s covers two slam.yaml map_update_interval (5.0 s) updates
NO_PROGRESS_WAITS = 5
NO_PROGRESS_WAIT_SIM_S = 2.0  # [sim s] between those re-checks
SETTLE_SIM_S = 10.0       # [sim s] scans into SLAM before the first plan (explorer.py waits for a map the same way)
DRIVE_TIMEOUT_SIM_S = 240.0   # per leg
MAX_LEGS = 10
# [m] explorer.py BOOT length: a straight first leg along the start heading, driven by the FollowPath controller (no
# planner), so the robot leaves its own unseen footprint; check_worlds.check_layout checks this lane on the true map
FIRST_LEG_M = 2.0
MIN_LEG_M = 0.8           # [m] a leg shorter than this (not the last) means no progress: the map did not grow
LETHAL_COST = 99          # nav2 OccupancyGrid costmap: 100 lethal, 99 inscribed, -1 unknown
LINE_STEP_M = 0.05
STATUS = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_ABORTED: 'ABORTED',
          GoalStatus.STATUS_CANCELED: 'CANCELED'}


class DriveThrough(Node):
    def __init__(self):
        super().__init__('drive_through', parameter_overrides=[rclpy.parameter.Parameter(
            'use_sim_time', rclpy.Parameter.Type.BOOL, True)])
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.planner = ActionClient(self, ComputePathToPose, f'/{NS}/compute_path_to_pose')
        self.follow = ActionClient(self, FollowPath, f'/{NS}/follow_path')
        self.costmap = None
        self.create_subscription(OccupancyGrid, f'/{NS}/global_costmap/costmap', self.on_costmap, 1)

    def on_costmap(self, msg):
        self.costmap = msg

    def passable(self, x, y):
        m = self.costmap
        if m is None or m.header.frame_id != 'map':
            return False
        c = int((x - m.info.origin.position.x) / m.info.resolution)
        r = int((y - m.info.origin.position.y) / m.info.resolution)
        if not (0 <= c < m.info.width and 0 <= r < m.info.height):
            return False
        v = m.data[r * m.info.width + c]
        return 0 <= v < LETHAL_COST

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def spin_until(self, cond, wall_s):
        end = time.monotonic() + wall_s
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if cond():
                return True
        return False

    def sleep_sim(self, s):
        t0 = self.now()
        self.spin_until(lambda: self.now() - t0 >= s, 3600.0)

    def pose(self):
        try:
            tr = self.tf.lookup_transform('map', f'{NS}/base_footprint', Time())
        except Exception:   # noqa: BLE001 - TF not there yet: no pose
            return None
        q = tr.transform.rotation
        return (tr.transform.translation.x, tr.transform.translation.y,
                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def stamped(self, x, y, yaw):
        p = PoseStamped()
        p.header.frame_id, p.header.stamp = 'map', self.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = float(x), float(y)
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return p

    def call(self, client, goal, sim_timeout, during=None):
        fut = client.send_goal_async(goal)
        if not self.spin_until(fut.done, 60.0):
            return 'NO_ANSWER', None
        handle = fut.result()
        if not handle.accepted:
            return 'REJECTED', None
        res, t0 = handle.get_result_async(), self.now()
        while not res.done():
            rclpy.spin_once(self, timeout_sec=0.02)
            if during:
                during()
            if self.now() - t0 > sim_timeout:
                handle.cancel_goal_async()
                self.spin_until(res.done, 10.0)
                return 'TIMEOUT', None
        r = res.result()
        return STATUS.get(r.status, f'STATUS_{r.status}'), r.result


def main():
    out, world, name = sys.argv[1:4]
    worlds = check_worlds.layouts.load(os.path.join(PKG, 'config', 'worlds.yaml'))
    cfg = worlds[world]
    passage = next(p for p in cfg['passages'] if p['name'] == name)
    truth = check_worlds.w.true_map(check_worlds.world_path(world, cfg))
    rclpy.init()
    node = DriveThrough()
    log = node.get_logger()
    rec = {'passage': passage, 'world': world, 'kind': 'FUNCTIONAL CHECK (drive-through), not a measurement'}
    ok = node.planner.wait_for_server(timeout_sec=SERVER_WAIT_S) and node.follow.wait_for_server(timeout_sec=60.0)
    ok = ok and node.spin_until(lambda: node.pose() is not None, 120.0)
    if not ok:
        rec['result'] = 'Nav2 action servers or TF not available'
    else:
        node.sleep_sim(SETTLE_SIM_S)
        rec['start_pose'] = [round(v, 3) for v in node.pose()]
        line = check_worlds.straight([rec['start_pose'][:2], passage['through'], passage['goal'][:2]], LINE_STEP_M)
        goal_yaw = passage['goal'][2]
        track, last, legs, planned = [], [-1.0], [], []

        def sample():
            t = node.now()
            if t - last[0] >= 1.0 / TRACK_HZ:
                p = node.pose()
                if p is not None:
                    track.append([round(t, 2), round(p[0], 3), round(p[1], 3), round(p[2], 3)])
                    last[0] = t
        node.spin_until(lambda: node.costmap is not None, 60.0)
        rec['result'] = None
        sx, sy, syaw = rec['start_pose']
        first = Path()
        first.header.frame_id, first.header.stamp = 'map', node.get_clock().now().to_msg()
        first.poses = [node.stamped(sx + s * math.cos(syaw), sy + s * math.sin(syaw), syaw)
                       for s in [k * LINE_STEP_M for k in range(int(FIRST_LEG_M / LINE_STEP_M) + 1)]]
        goal = FollowPath.Goal()
        goal.path, goal.controller_id, goal.goal_checker_id = first, 'FollowPath', 'general_goal_checker'
        status, _ = node.call(node.follow, goal, DRIVE_TIMEOUT_SIM_S, during=sample)
        sample()
        legs.append({'leg': 'first (straight, no planner)', 'length_m': FIRST_LEG_M, 'follow': status})
        if status != 'SUCCEEDED':
            rec['result'] = 'FAILED'
            legs[-1]['why'] = f'FollowPath {status}'
        node.sleep_sim(2.0)
        waits = 0
        for leg in range(MAX_LEGS + NO_PROGRESS_WAITS if rec['result'] is None else 0):
            p = node.pose()
            k1 = check_worlds.next_leg(line, p[:2], node.passable)
            final = k1 == len(line) - 1
            target = line[k1]
            leg_m = math.dist(target, p[:2])
            entry = {'leg': leg, 't_sim': round(node.now(), 1), 'from': [round(v, 3) for v in p],
                     'to': [round(v, 3) for v in target], 'final': final, 'length_m': round(leg_m, 2)}
            legs.append(entry)
            if final and math.dist(p[:2], target) <= check_worlds.GOAL_TOLERANCE:
                break
            if not final and leg_m < MIN_LEG_M:
                if waits < NO_PROGRESS_WAITS:
                    # the SLAM map / costmap may not have caught up with the last drive yet (phase2_final rack_door:
                    # checked 0.6 s after the first leg under load 15): wait for it before calling it no progress
                    waits += 1
                    entry['why'] = f'waiting for the map ({waits}/{NO_PROGRESS_WAITS}): passable line ends {leg_m:.2f} m ahead'
                    node.sleep_sim(NO_PROGRESS_WAIT_SIM_S)
                    continue
                rec['result'] = 'FAILED'
                entry['why'] = f'no progress: known passable line ends {leg_m:.2f} m ahead'
                break
            waits = 0
            nxt = line[k1 + 1] if not final else None   # heading at a leg end: along the line
            yaw = goal_yaw if final else math.atan2(nxt[1] - target[1], nxt[0] - target[0])
            req = ComputePathToPose.Goal()
            req.goal, req.planner_id, req.use_start = node.stamped(target[0], target[1], yaw), 'GridBased', False
            status, res = node.call(node.planner, req, 30.0)
            entry['plan'] = status
            if status != 'SUCCEEDED' or res is None or len(res.path.poses) < 2:
                rec['result'] = 'FAILED'
                entry['why'] = 'no Nav2 path'
                break
            pts = [(q.pose.position.x, q.pose.position.y) for q in res.path.poses]
            planned += [[round(x, 3), round(y, 3)] for x, y in pts]
            # the controller's goal checker tests the path's LAST pose (nav2_controller controller_server.cpp:455,
            # isGoalReached :589-607), not the requested goal; Smac Hybrid may end within its tolerance of the goal
            end = res.path.poses[-1].pose
            entry['path_end'] = [round(end.position.x, 3), round(end.position.y, 3),
                                 round(math.atan2(2 * end.orientation.w * end.orientation.z,
                                                  1 - 2 * end.orientation.z ** 2), 3)]
            entry['path_end_to_target_m'] = round(math.dist(entry['path_end'][:2], target), 3)
            goal = FollowPath.Goal()
            goal.path, goal.controller_id, goal.goal_checker_id = res.path, 'FollowPath', 'general_goal_checker'
            t0 = node.now()
            status, _ = node.call(node.follow, goal, DRIVE_TIMEOUT_SIM_S, during=sample)
            sample()
            entry['follow'], entry['drive_sim_s'] = status, round(node.now() - t0, 1)
            q = node.pose()
            if q is not None:
                entry['end_pose'] = [round(v, 3) for v in q]
                entry['end_to_path_end_m'] = round(math.dist(q[:2], entry['path_end'][:2]), 3)
                entry['end_to_target_m'] = round(math.dist(q[:2], target), 3)
            if status != 'SUCCEEDED':
                rec['result'] = 'FAILED'
                entry['why'] = f'FollowPath {status}'
                break
            if final:     # the goal checker accepted the end of the path to the goal: nothing left to drive
                break
            node.sleep_sim(1.0)   # SLAM map and costmap catch up with the new pose
        rec['legs'] = legs
        rec['planned_path'] = planned
        rec['planned_check'] = check_worlds.check_passage(truth, [tuple(q) for q in planned], passage) if planned \
            else None
        rec['track_t_x_y_yaw'] = track
        rec['track_check'] = check_worlds.check_passage(truth, [(q[1], q[2]) for q in track], passage)
        last = next((lg for lg in reversed(legs) if 'end_to_path_end_m' in lg), None)
        rec['verdict'] = check_worlds.drive_through_verdict(rec['track_check'], passage,
                                                            last['end_to_path_end_m'] if last else None)
        if rec['result'] is None:
            rec['result'] = 'PASSED' if rec['verdict']['ok'] else 'FAILED'
    with open(os.path.join(out, 'drive_through.json'), 'w') as fh:
        json.dump(rec, fh, indent=1)
    problems = rec.get('verdict', {}).get('problems', '')
    log.info(f"{name}: {rec['result']} legs {len(rec.get('legs', []))} {problems}")
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if rec['result'] == 'PASSED' else 1)


if __name__ == '__main__':
    main()
