"""Mapping coordinator: divides the frontiers of the merged map between the team leaders.

Uses langrobot_formation.frontiers and mission_logic.ExplorationSupervisor unchanged. The map is
unknown: everything comes from /langrobot/merged_map and the robots' own estimated poses.

Per team: BOOT -> IDLE -> PLAN (Nav2 plan must stay in known free space) -> DRIVE -> SETTLE -> IDLE.
BOOT: a standing robot maps only a couple of metres around itself (SLAM needs two beams per cell and
adds scans only after moving), which leaves no frontier goal. Each leader therefore first drives a
short straight line with Nav2's DriveOnHeading, which checks the live LiDAR costmap for collisions.
The run ends when no team has a goal in `completion_checks` cycles, or on the time limit; the merged
map is then saved and a JSON report written. There is no column backup in v1 (decision D7).

Publishes one heartbeat per team for its fleet monitor: if this node dies, every team holds.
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
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from langrobot_formation.frontiers import ExploreParams, OccGrid, frontier_key, path_is_safe, select_goal, write_map
from langrobot_formation.mission_logic import ExplorationSupervisor
from langrobot_msgs.msg import FollowerState, LeaderState

from langrobot_mapping.mapping_logic import assign

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
BOOT, IDLE, PLAN, DRIVE, SETTLE, STUCK = 'boot', 'idle', 'plan', 'drive', 'settle', 'stuck'
STATUS = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_ABORTED: 'ABORTED',
          GoalStatus.STATUS_CANCELED: 'CANCELED'}


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def team_topic(index, teams, name):
    """One team keeps today's topic names; with more, each team gets its own namespace."""
    return f'/langrobot/{name}' if teams == 1 else f'/langrobot/team_{index + 1}/{name}'


class Team:

    def __init__(self, index, leader, max_failures, max_observations):
        self.index, self.leader = index, leader
        self.sup = ExplorationSupervisor(max_consecutive_failures=max_failures,
                                         max_observations=max_observations, recovery_enabled=False)
        self.state, self.since = BOOT, 0.0
        self.pose = self.pose_t = None
        self.safety, self.wait, self.lead = None, '', ''
        self.members, self.first = [], {}
        self.released = False
        self.goal = self.key = self.handle = self.future = self.entry = self.sel = self.grid = None
        self.waited, self.resends = False, 0


class MappingCoordinator(Node):

    def __init__(self):
        super().__init__('mapping_coordinator')
        d = self.declare_parameter
        leaders = list(d('leaders', ['leader']).value)
        self.explore = bool(d('explore', True).value)
        self.settle = float(d('settle_time', 3.0).value)
        self.goal_timeout = float(d('goal_timeout', 150.0).value)
        self.limit = float(d('time_limit', 1200.0).value)            # [sim s] of exploration
        self.checks = int(d('completion_checks', 3).value)
        self.min_sep = float(d('min_goal_separation', 4.0).value)
        self.path_clearance = float(d('path_clearance', 0.28).value)
        self.boot_distance = float(d('bootstrap_distance', 2.0).value)
        self.boot_speed = float(d('bootstrap_speed', 0.15).value)
        self.out_dir = os.path.expanduser(d('out_dir', '~/.ros/langrobot_mapping').value)
        xp = {k: d(k, getattr(ExploreParams, k)).value for k in ExploreParams.__dataclass_fields__}
        self.xp = ExploreParams(**xp)
        max_fail = int(d('max_consecutive_failures', 8).value)
        max_obs = int(d('max_observations_per_frontier', 2).value)
        self.teams = [Team(i, ns, max_fail, max_obs) for i, ns in enumerate(leaders)]
        members = list(d('members', ['']).value)                 # per team: 'follower_1,follower_2'
        for t in self.teams:
            own = members[t.index] if t.index < len(members) else ''
            t.members = [t.leader] + [n for n in own.split(',') if n]
        self.release_gap = float(d('release_distance', 1.5).value)
        self.others = {}                  # robot -> (x, y) of every robot that reports a pose
        self.localised = set()            # followers that have a position of their own
        self.map_msg, self.t_start, self.done_count, self.result = None, None, 0, ''
        self.log = []
        self.create_subscription(OccupancyGrid, '/langrobot/merged_map',
                                 lambda m: setattr(self, 'map_msg', m), LATCHED)
        self.phase_pub = self.create_publisher(String, '/langrobot/mission_phase', LATCHED)
        self.beats = []
        for t in self.teams:
            topic = lambda n, t=t: team_topic(t.index, len(leaders), n)      # noqa: E731
            self.create_subscription(LeaderState, topic('leader_state'), lambda m, t=t: self._on_leader(t, m), 10)
            self.create_subscription(FollowerState, topic('follower_states'), self._on_follower, 50)
            self.create_subscription(String, topic('safety_state'),
                                     lambda m, t=t: setattr(t, 'safety', m.data.split('|')[0]), 10)
            self.create_subscription(String, topic('leadership'),
                                     lambda m, t=t: setattr(t, 'lead', m.data.split('|')[-1]), 10)
            self.create_subscription(String, topic('leader_wait'),
                                     lambda m, t=t: setattr(t, 'wait', m.data), 10)
            self.beats.append(self.create_publisher(String, topic('coordinator_heartbeat'), 10))
            t.nav = ActionClient(self, NavigateToPose, f'/{t.leader}/navigate_to_pose')
            t.planner = ActionClient(self, ComputePathToPose, f'/{t.leader}/compute_path_to_pose')
            t.boot = ActionClient(self, DriveOnHeading, f'/{t.leader}/drive_on_heading')
        self._phase('WAITING', 'for Nav2, the merged map and the leader poses')
        self.create_timer(0.2, self._beat)
        self.create_timer(0.5, self._tick)

    # ------------------------------------------------------------ inputs
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_leader(self, t, m):
        if m.status == LeaderState.STATUS_NOT_LOCALIZED:
            return
        p = m.pose.position
        t.pose, t.pose_t = (p.x, p.y, yaw_of(m.pose.orientation)), self.now()
        self.others[t.leader] = (p.x, p.y)

    def _on_follower(self, m):
        if m.status == FollowerState.STATUS_NOT_LOCALIZED:
            self.localised.discard(m.robot_name)
        else:
            self.localised.add(m.robot_name)
        self.others[m.robot_name] = (m.pose.position.x, m.pose.position.y)

    def _beat(self):
        for pub in self.beats:
            pub.publish(String(data=self.result or 'EXPLORING'))

    def _phase(self, phase, detail=''):
        self.phase_pub.publish(String(data=phase))
        self.get_logger().info(f'{phase}: {detail}')

    # ------------------------------------------------------------ main loop
    def _ready(self):
        # Every follower must be localised first: it has to follow from the leader's first metre.
        return self.map_msg is not None and all(
            t.pose is not None and t.safety is not None and t.lead == 'ACTIVE' and t.nav.server_is_ready()
            and t.planner.server_is_ready() and t.boot.server_is_ready()
            and set(t.members[1:]) <= self.localised for t in self.teams)

    def _tick(self):
        if self.result or not self.explore:
            return
        now = self.now()
        if self.t_start is None:
            if now <= 0.0 or not self._ready():
                return
            self.t_start = now
            self._phase('EXPLORING', f'{len(self.teams)} team(s)')
        if now - self.t_start > self.limit:
            self._finish('TIME_LIMIT')
            return
        for t in self.teams:
            self._step(t, now)
        self._assign(now)
        if all(t.state == STUCK for t in self.teams):
            self._finish('STUCK')

    def _set(self, t, state):
        t.state, t.since = state, self.now()

    def _step(self, t, now):
        if t.safety != 'RUN':             # the fleet monitor cancels goals; wait for the operator
            if t.state == BOOT:
                self._cancel(t)
            elif t.state in (PLAN, DRIVE):
                self._cancel(t)
                self._set(t, SETTLE)
            return
        if t.state == BOOT:
            self._step_boot(t, now)
        elif t.state == SETTLE and now - t.since >= self.settle:
            self._set(t, IDLE)
        elif t.state == PLAN:
            self._step_plan(t, now)
        elif t.state == DRIVE:
            self._step_drive(t, now)

    def _step_boot(self, t, now):
        if self.boot_distance <= 0.0:
            self._set(t, IDLE)
        elif not self._released(t):
            return
        elif t.future is None:
            goal = DriveOnHeading.Goal()
            goal.target.x, goal.speed = self.boot_distance, self.boot_speed
            goal.time_allowance.sec = 90
            t.future, t.handle = t.boot.send_goal_async(goal), None
        elif t.future.done():
            answer = t.future.result()
            if t.handle is None and answer.accepted:
                t.handle, t.future = answer, answer.get_result_async()
                return
            ok = t.handle is not None and answer.status == GoalStatus.STATUS_SUCCEEDED
            self.get_logger().info(f'{t.leader}: start-up drive {"done" if ok else "FAILED"}')
            self.log.append({'team': t.index + 1, 'leader': t.leader, 'result': 'BOOT_OK' if ok else 'BOOT_FAILED',
                             't_end': round(now, 1)})
            t.handle, t.future = None, None
            self._set(t, SETTLE)

    def _step_plan(self, t, now):
        if not t.future.done():
            if now - t.since > 15.0:
                self._reject(t, 'planner timeout')
            return
        answer = t.future.result()
        if t.handle is None:
            if not answer.accepted:
                self._reject(t, 'planner rejected the request')
                return
            t.handle, t.future = answer, answer.get_result_async()
            return
        t.handle = None
        poses = [(p.pose.position.x, p.pose.position.y) for p in answer.result.path.poses]
        if answer.status != GoalStatus.STATUS_SUCCEEDED or len(poses) < 2:
            self._reject(t, 'no Nav2 path')
            return
        ok, bad = path_is_safe(t.grid, t.sel.clearance, poses, self.path_clearance, free_like=t.sel.free_like)
        if not ok:
            self._reject(t, f'Nav2 path too narrow / through unknown at ({bad[0]:.2f}, {bad[1]:.2f})')
            return
        t.entry = {'team': t.index + 1, 'leader': t.leader, 'goal_map': [round(v, 2) for v in t.goal],
                   't_start': round(now, 1),
                   'plan_length_m': round(sum(math.dist(a, b) for a, b in zip(poses, poses[1:])), 2)}
        self._drive(t)

    def _drive(self, t):
        goal = NavigateToPose.Goal()
        goal.pose = self._pose(*t.goal)
        t.future, t.handle, t.waited = t.nav.send_goal_async(goal), None, False
        self._set(t, DRIVE)

    def _step_drive(self, t, now):
        t.waited = t.waited or bool(t.wait)
        if t.future is None:
            return
        if t.handle is None:
            if not t.future.done():
                return
            gh = t.future.result()
            if not gh.accepted:
                self._reject(t, 'NavigateToPose rejected')
                return
            t.handle, t.future = gh, gh.get_result_async()
            return
        if t.future.done():
            result = STATUS.get(t.future.result().status, 'UNKNOWN')
            t.handle = None
            # Nav2 gives up when the leader stands still waiting for its column: not the frontier's fault.
            if result == 'ABORTED' and (t.waited or t.wait) and t.resends < 3:
                t.resends += 1
                if not t.wait:
                    self._drive(t)
                else:
                    t.future = None       # send again once the column is back
                return
            self._finished(t, result)
        elif now - t.since > self.goal_timeout and not t.entry.get('timeout'):
            t.entry['timeout'] = True
            t.handle.cancel_goal_async()

    def _finished(self, t, result):
        t.entry.update(result=result, t_end=round(self.now(), 1))
        self.log.append(t.entry)
        self.get_logger().info(f'{t.leader}: goal {result}')
        t.sup.on_nav_result(t.goal, t.key, result)
        t.goal, t.resends = None, 0
        self._write_report()
        self._set(t, SETTLE)

    def _reject(self, t, why):
        self.get_logger().warn(f'{t.leader}: goal ({t.goal[0]:.2f}, {t.goal[1]:.2f}) rejected: {why}')
        self.log.append({'team': t.index + 1, 'goal_map': [round(v, 2) for v in t.goal], 'result': 'REJECTED',
                         'reason': why, 't_start': round(self.now(), 1)})
        t.sup.on_plan_rejected(t.goal, why)
        t.goal, t.handle = None, None
        self._set(t, IDLE)

    def _cancel(self, t):
        if t.state in (BOOT, DRIVE) and t.handle is not None:
            t.handle.cancel_goal_async()
        t.goal, t.handle, t.future = None, None, None

    # ------------------------------------------------------------ assignment
    def _released(self, t):
        """Teams start front to back: each once the tail ahead has left its start by release_distance."""
        if t.released or t.index == 0:
            t.released = True
            return True
        ahead = self.teams[t.index - 1]
        tail = ahead.members[-1]
        if tail in self.others:
            ahead.first.setdefault(tail, self.others[tail])
            moved = math.dist(self.others[tail], ahead.first[tail]) >= self.release_gap
            t.released = ahead.released and (moved or ahead.state == STUCK)
        return t.released

    def _select(self, t, grid, blacklist):
        mates = [xy for name, xy in self.others.items() if name != t.leader]
        return select_goal(grid, t.pose, mates, self.xp, blacklist,
                           skip=lambda f: t.sup.is_exhausted(frontier_key(f)))

    def _assign(self, now):
        # A waiting column: re-send the goal that Nav2 gave up on once the leader may move again.
        for t in self.teams:
            if t.state == DRIVE and t.future is None and not t.wait and t.safety == 'RUN':
                self._drive(t)
        free = [t for t in self.teams
                if self._released(t) and t.state == IDLE and t.safety == 'RUN' and now - t.pose_t < 1.0]
        if not free:
            return
        m = self.map_msg
        grid = OccGrid.from_msg_data(m.data, m.info.width, m.info.height, m.info.resolution,
                                     m.info.origin.position.x, m.info.origin.position.y,
                                     self.xp.free_threshold, self.xp.occupied_threshold)
        costs, goals, sels, left = [], [], [], []
        for t in free:
            sel = self._select(t, grid, t.sup.plan_blacklist)
            sels.append(sel)
            costs.append([f.cost if f.goal else math.inf for f in sel.frontiers])
            goals.append([f.goal for f in sel.frontiers])
            # The frontier algorithm alone, ignoring Nav2 failures, decides whether work is left.
            unblocked = sel if not t.sup.plan_blacklist else self._select(t, grid, [])
            left.append(unblocked.goal is not None)
            if unblocked.goal is not None and (sel.goal is None or t.sup.blocked()):
                self.get_logger().error(f'{t.leader}: frontiers remain but Nav2 cannot reach them (stuck)')
                self._set(t, STUCK)
        busy = [t.goal for t in self.teams if t.goal is not None]
        usable = [j for j, t in enumerate(free) if t.state == IDLE]
        chosen = assign([costs[j] for j in usable], [goals[j] for j in usable], busy, self.min_sep)
        for row, i in chosen.items():
            t, sel = free[usable[row]], sels[usable[row]]
            f = sel.frontiers[i]
            t.goal, t.key, t.sel, t.grid = f.goal, frontier_key(f), sel, grid
            req = ComputePathToPose.Goal()
            req.goal, req.planner_id, req.use_start = self._pose(*t.goal), 'GridBased', False
            t.handle, t.future = None, t.planner.send_goal_async(req)
            self._set(t, PLAN)
        active = any(t.state in (BOOT, PLAN, DRIVE, SETTLE) or (t.state == IDLE and not t.released)
                     for t in self.teams)
        if active or any(left):
            self.done_count = 0
            return
        self.done_count += 1
        self.get_logger().info(f'No reachable unexplored frontier ({self.done_count}/{self.checks})')
        if self.done_count >= self.checks:
            # "completed" means something was explored; otherwise there was never anything to go to
            self._finish('COMPLETED' if any(g.get('result') == 'SUCCEEDED' for g in self.log) else 'NO_FRONTIER')
        else:
            for t in free:
                if t.state == IDLE:
                    self._set(t, SETTLE)      # let SLAM update the maps, then look again

    # ------------------------------------------------------------ end
    def _pose(self, x, y, yaw):
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.header.stamp = self.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = float(x), float(y)
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return p

    def _finish(self, result):
        for t in self.teams:
            self._cancel(t)
        self.result = result
        if self.map_msg is not None:
            m = self.map_msg
            write_map(os.path.join(self.out_dir, 'merged_map'), m.data, m.info.width, m.info.height,
                      m.info.resolution, (m.info.origin.position.x, m.info.origin.position.y))
        self._write_report()
        self._phase(result, f'{len(self.log)} goals; report in {self.out_dir}')

    def _write_report(self):
        os.makedirs(self.out_dir, exist_ok=True)
        data = {'result': self.result, 't_start': self.t_start, 't': round(self.now(), 1), 'goals': self.log,
                'teams': [{'leader': t.leader, 'state': t.state, 'supervisor': t.sup.summary()} for t in self.teams]}
        with open(os.path.join(self.out_dir, 'exploration.json'), 'w') as fh:
            json.dump(data, fh, indent=1)


def main(args=None):
    rclpy.init(args=args)
    node = MappingCoordinator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:          # shutdown can also surface as RCLError
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
