"""LangRobot swarm mission: DEPLOYMENT -> ASSEMBLING -> NAVIGATING (operator goals) or EXPLORING.

One node owns the mission phase (/langrobot/mission_phase, std_msgs/String, latched) so there is
exactly one source of truth for the phase shown in RViz and logged by metrics_logger.

DEPLOYMENT  The robots were spawned at random poses by the launch file (prior_map.deployment,
            seeded). Wait until SLAM, the leader state and every follower pose are available.
ASSEMBLING  Fill the column slots front to back, ONE ROBOT MOVING AT A TIME (Hybrid A* on the
            SIMULATION-ONLY prior map, every other robot an obstacle; dynamic slot assignment).
            Then reseed the leader trajectory, activate the follower controllers and wait until
            every follower reports HOLDING.
NAVIGATING  (explore:=false) Goal-driven formation navigation: the operator gives goals with
            RViz '2D Goal Pose' (/leader/goal_pose -> the leader's Nav2 bt_navigator); the six
            followers track the leader's driven path with their formation controllers. This node
            only DISPLAYS the state: READY (no goal) -> NAVIGATING -> ARRIVED (goal reached and all
            seven robots stopped) and records per-goal formation statistics (navigation.json).
EXPLORING   Frontier exploration with the leader only (frontiers.select_goal on the SLAM /map);
            every Nav2 plan is checked for clearance before NavigateToPose is sent. Nav2 failures
            (plan rejected, goal aborted) only black-list goal areas (mission_logic).
RECOVERING  Frontiers exist but Nav2 cannot reach any of them (leader boxed in by walls and its
            own column): the Nav2 goal is cancelled, the followers are handed to this node and
            the whole column reverses ~1 m along the leader's DRIVEN path (reverse_recovery);
            then the formation is re-activated and verified, and exploration resumes.
End states (each saves the partial/final map + <map>_mission.json with status, reason, coverage,
failed goals and recovery attempts):
  COMPLETED  the frontier algorithm itself (all Nav2 failures ignored) finds no reachable
             unexplored frontier, confirmed in ``completion_checks`` consecutive cycles
  STUCK      blocked and recovery disabled, unavailable, failed or used up; time limit
  FAILED     critical failure (assembly impossible, Nav2 missing, internal error)
/langrobot/mission_command (std_msgs/String): 'recover [param=value ...]' forces a column backup
(testing), 'resume' restarts exploration from STUCK.

Ground truth (/langrobot/ground_truth) is used ONLY for the report (slot errors, spawn poses).
"""
import json
import math
import os
import time

import rclpy
import yaml
from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import Point, PoseStamped, TwistStamped
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker, MarkerArray

from langrobot_msgs.msg import FollowerState, LeaderState, LeaderTrajectory
from langrobot_formation.assembly_planner import (AssemblyPlanner, PathTracker, PlannerParams,
                                                  TrackerParams, path_length, wrap)
from langrobot_formation.frontiers import (ExploreParams, OccGrid, coverage, frontier_key,
                                           path_is_safe, select_goal, write_map)
from langrobot_formation.leader_state_publisher import yaw_from_quat
from langrobot_formation.mission_logic import COMPLETED, GOAL, RECOVER, ExplorationSupervisor
from langrobot_formation.reverse_recovery import DONE, RUNNING, RecoveryParams, ReverseController, plan_reverse
from langrobot_formation.trajectory import Trajectory
from langrobot_formation.prior_map import column_slots, load_prior_map, reachable_mask

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
PHASE_COLOR = {'DEPLOYMENT': (0.9, 0.9, 0.9), 'ASSEMBLING': (0.8, 0.4, 1.0), 'EXPLORING': (0.2, 0.7, 1.0),
               'READY': (0.9, 0.9, 0.9), 'NAVIGATING': (0.2, 0.7, 1.0), 'ARRIVED': (0.2, 1.0, 0.3),
               'RECOVERING': (1.0, 0.85, 0.0), 'STUCK': (1.0, 0.45, 0.0), 'COMPLETED': (0.2, 1.0, 0.3),
               'FAILED': (1.0, 0.2, 0.2)}


class SwarmMission(Node):

    def __init__(self, **kwargs):
        super().__init__('swarm_mission', **kwargs)
        cfg_file = self.declare_parameter('config_file', '').value
        self.world = self.declare_parameter('world_file', '').value
        sx, sy, syaw = self.declare_parameter('leader_spawn', [0.0, 0.0, 0.0]).value
        self.spawn = (float(sx), float(sy), float(syaw))       # world pose of the map origin
        self.seed = int(self.declare_parameter('seed', 0).value)
        self.explore_enabled = bool(self.declare_parameter('explore', True).value)
        self.max_explore_time = float(self.declare_parameter('max_exploration_time', 2400.0).value)
        out_root = os.path.expanduser(self.declare_parameter('report_dir', '~/.ros/langrobot_missions').value)
        with open(cfg_file) as fh:
            self.cfg = yaml.safe_load(fh)
        self.n_f = int(self.cfg.get('num_followers', 6))
        self.followers = [f'follower_{i}' for i in range(1, self.n_f + 1)]
        self.robots = ['leader'] + self.followers
        a = self.cfg['assembly']
        self.a = a
        self.spacing = float(a['spacing'])
        self.slots_world = column_slots(tuple(a['rendezvous']), self.n_f, self.spacing)
        pm = self.cfg['prior_map']
        self.prior = load_prior_map(self.world, pm['bounds'], pm.get('resolution', 0.05),
                                    [tuple(b) for b in pm.get('extra_obstacles', [])])
        self.prior_reach = reachable_mask(self.prior, self.slots_world[0][:2], float(a['plan_clearance']))
        self.planner = AssemblyPlanner(self.prior, PlannerParams(
            margin=float(a['plan_clearance']) - PlannerParams.circle_radius))
        e = self.cfg['exploration']
        self.e = e
        self.xp = ExploreParams(**{k: type(getattr(ExploreParams, k))(e[k])
                                   for k in ExploreParams.__dataclass_fields__ if k in e})
        self.path_clearance = float(e.get('path_clearance', 0.28))
        r = self.cfg.get('recovery', {})
        self.rcfg = r
        self.rp_base = {k: float(r[k]) for k in RecoveryParams.__dataclass_fields__ if k in r}
        self.rp = RecoveryParams(**self.rp_base)
        self.sup = ExplorationSupervisor(
            max_consecutive_failures=int(e.get('max_consecutive_failures', 8)),
            max_recoveries_in_row=int(r.get('max_recoveries_in_row', 3)),
            max_observations=int(e.get('max_observations_per_frontier', e.get('max_attempts_per_frontier', 2))),
            recovery_enabled=bool(r.get('enabled', True)))
        self.run_id = time.strftime('%Y%m%d_%H%M%S')
        self.out_dir = os.path.join(out_root, self.run_id)
        os.makedirs(self.out_dir, exist_ok=True)

        # ------------------------------------------------ ROS interfaces
        self.phase_pub = self.create_publisher(String, '/langrobot/mission_phase', LATCHED)
        self.act_pub = self.create_publisher(String, '/langrobot/formation_activation', LATCHED)
        self.reseed_pub = self.create_publisher(PoseStamped, '/langrobot/reseed_trajectory', 10)
        self.traj_ctl_pub = self.create_publisher(String, '/langrobot/trajectory_control', 10)
        self.create_subscription(LeaderTrajectory, '/langrobot/leader_trajectory', self._on_traj, 10)
        self.create_subscription(String, '/langrobot/mission_command', self._on_command, 10)
        self.create_subscription(GoalStatusArray, '/leader/navigate_to_pose/_action/status', self._on_nav_status, 10)
        self.create_subscription(PoseStamped, '/leader/goal_pose', self._on_goal_pose, 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/langrobot/mission_markers', 10)
        self.cmd_pubs = {r: self.create_publisher(TwistStamped, f'/{r}/cmd_vel_stamped', 10)
                         for r in self.robots}
        self.create_subscription(LeaderState, '/langrobot/leader_state', self._on_leader, 10)
        self.create_subscription(FollowerState, '/langrobot/follower_states', self._on_follower, 50)
        self.create_subscription(TFMessage, '/langrobot/ground_truth', self._on_gt, 20)
        self.create_subscription(OccupancyGrid, e.get('map_topic', '/map'), self._on_map, LATCHED)
        self.nav = ActionClient(self, NavigateToPose, '/leader/navigate_to_pose')
        self.planner_client = ActionClient(self, ComputePathToPose, '/leader/compute_path_to_pose')

        self.est = {}          # robot -> (x, y, yaw, rx_time) in MAP frame
        self.fstate = {}       # follower -> FollowerState
        self.gt = {}           # robot -> (x, y, yaw) WORLD (report only)
        self.map_msg = None
        self.phase = None
        self.detail = ''
        self.t_phase = None
        self.sub = 'wait'
        self.t_sub = None
        # assembly
        self.slot_of = {}      # robot -> slot index
        self.slot_k = 0
        self.mover = None
        self.tracker = None
        self.path = None
        self.replans = 0
        self.t_move = None
        self.asm_log = []
        self.spawn_report = {}
        # exploration
        self.goal = None
        self.goal_frontier = None
        self.goal_handle = None
        self.nav_future = None
        self.plan_future = None
        self.completion_checks = 0
        self.explore_log = []
        self.last_sel = None
        self.last_grid = None
        # recovery
        self.traj_msg = None
        self.rev = None
        self.rec = {}
        self.recoveries = []
        # goal-driven navigation (explore:=false)
        self.nav_goal_status = None     # (goal id bytes, status) of the newest NavigateToPose goal
        self.user_goal = None
        self.nav_run = None
        self.nav_log = []
        self.leader_v = 0.0
        self.t_goal = None
        self.t_explore = None
        self.dist_at_explore = None
        self.leader_dist = 0.0

        self._set_phase('DEPLOYMENT', 'waiting for robots, SLAM and Nav2')
        self.create_timer(0.05, self._tick)
        self.create_timer(0.5, self._draw)
        self.get_logger().info(f'Swarm mission (seed {self.seed}); reports in {self.out_dir}')

    # ================================================================ frames
    def to_world(self, x, y, yaw=0.0):
        sx, sy, syaw = self.spawn
        c, s = math.cos(syaw), math.sin(syaw)
        return sx + c * x - s * y, sy + s * x + c * y, wrap(yaw + syaw)

    def to_map(self, x, y, yaw=0.0):
        sx, sy, syaw = self.spawn
        c, s = math.cos(-syaw), math.sin(-syaw)
        dx, dy = x - sx, y - sy
        return c * dx - s * dy, s * dx + c * dy, wrap(yaw - syaw)

    def world_pose(self, robot):
        e = self.est.get(robot)
        return None if e is None else self.to_world(e[0], e[1], e[2])

    # ================================================================ callbacks
    def _on_leader(self, m):
        self.est['leader'] = (m.pose.position.x, m.pose.position.y, m.yaw, self.get_clock().now())
        self.leader_v = m.linear_velocity
        self.leader_dist = m.distance_travelled

    def _on_follower(self, m):
        self.est[m.robot_name] = (m.pose.position.x, m.pose.position.y,
                                  yaw_from_quat(m.pose.orientation), self.get_clock().now())
        self.fstate[m.robot_name] = m

    def _on_gt(self, m):
        for t in m.transforms:
            self.gt[t.child_frame_id] = (t.transform.translation.x, t.transform.translation.y,
                                         yaw_from_quat(t.transform.rotation))

    def _on_map(self, m):
        self.map_msg = m

    def _on_traj(self, m):
        self.traj_msg = m

    def _on_nav_status(self, m):
        if m.status_list:
            newest = max(m.status_list, key=lambda s: (s.goal_info.stamp.sec, s.goal_info.stamp.nanosec))
            self.nav_goal_status = (bytes(newest.goal_info.goal_id.uuid), newest.status)

    def _on_goal_pose(self, m):
        self.user_goal = (m.pose.position.x, m.pose.position.y)

    # ================================================================ helpers
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _set_phase(self, phase, detail=''):
        if phase != self.phase:
            self.get_logger().info(f'===== PHASE {phase} ===== {detail}')
            self.t_phase = self.now()
        self.phase, self.detail = phase, detail
        self.phase_pub.publish(String(data=f'{phase}: {detail}' if detail else phase))

    def _set_sub(self, s):
        self.sub, self.t_sub = s, self.now()

    def _fresh(self, robot, age=1.0):
        e = self.est.get(robot)
        return e is not None and (self.get_clock().now() - e[3]).nanoseconds * 1e-9 < age

    def _cmd(self, robot, v, w):
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = f'{robot}/base_footprint'
        m.twist.linear.x, m.twist.angular.z = float(v), float(w)
        self.cmd_pubs[robot].publish(m)

    def _write_json(self, name, data):
        with open(os.path.join(self.out_dir, name), 'w') as fh:
            json.dump(data, fh, indent=2)

    # ================================================================ state machine
    def _tick(self):
        try:
            if self.phase == 'DEPLOYMENT':
                self._deployment()
            elif self.phase == 'ASSEMBLING':
                self._assembly()
            elif self.phase == 'EXPLORING':
                if not self._resume():
                    self._exploring()
            elif self.phase == 'RECOVERING':
                self._recovering()
            elif self.phase in ('READY', 'NAVIGATING', 'ARRIVED'):
                self._navigation()
        except Exception as ex:  # never leave a robot driving on an exception: FAILED (critical)
            import traceback
            self.get_logger().error(f'mission error: {ex!r}\n{traceback.format_exc()}')
            for r in self.robots:
                self._cmd(r, 0.0, 0.0)
            self._fail(f'internal error: {ex!r}')

    # ---------------------------------------------------------------- DEPLOYMENT
    def _deployment(self):
        ready = all(self._fresh(r) for r in self.robots) and self.map_msg is not None
        if not ready:
            missing = [r for r in self.robots if not self._fresh(r)]
            self._set_phase('DEPLOYMENT', f'waiting for {missing or "SLAM map"}')
            return
        if self.sub != 'settle':
            self._set_sub('settle')
            return
        if self.now() - self.t_sub < 3.0:
            return
        self.spawn_report = {r: {'estimate_world': [round(v, 3) for v in self.world_pose(r)],
                                 'ground_truth_world': [round(v, 3) for v in self.gt[r]] if r in self.gt else None}
                             for r in self.robots}
        self._write_json('deployment.json', {'seed': self.seed, 'world': self.world, 'robots': self.spawn_report,
                                             'rendezvous': self.a['rendezvous']})
        self.get_logger().info('Deployment: ' + ', '.join(
            f'{r} ({p[0]:.2f}, {p[1]:.2f}, {p[2]:+.2f})' for r, p in
            ((r, self.world_pose(r)) for r in self.robots)))
        self._set_phase('ASSEMBLING', f'slot 0/{self.n_f}')
        self._set_sub('plan')

    # ---------------------------------------------------------------- ASSEMBLY
    def _obstacles_except(self, robot):
        r = float(self.a['teammate_radius'])
        out = []
        for o in self.robots:
            if o != robot:
                p = self.world_pose(o)
                if p is not None:
                    out.append((p[0], p[1], r))
        return out

    def _plan_for(self, robot, slot):
        start = self.world_pose(robot)
        t = time.time()
        path = self.planner.plan(start, self.slots_world[slot], self._obstacles_except(robot))
        self.get_logger().info(
            f'Assembly plan {robot} -> slot {slot}: '
            f'{"none" if path is None else f"{path_length(path):.1f} m"} ({time.time() - t:.1f} s CPU)')
        return path

    def _assembly(self):
        if self.sub == 'plan':
            k = self.slot_k
            if k == 0:
                candidates = ['leader']
            else:
                tx, ty, _ = self.slots_world[k]
                rest = [f for f in self.followers if f not in self.slot_of]
                candidates = sorted(rest, key=lambda f: math.hypot(self.world_pose(f)[0] - tx,
                                                                    self.world_pose(f)[1] - ty))
            for robot in candidates:
                path = self._plan_for(robot, k)
                if path is not None:
                    self.mover, self.path = robot, path
                    self.tracker = PathTracker(path, TrackerParams(v_max=float(self.a['v_max'])))
                    self.t_move = self.now()
                    self.asm_entry = {'slot': k, 'robot': robot, 'start_world': [round(v, 3) for v in self.world_pose(robot)],
                                      'path_length_m': round(path_length(path), 2), 'replans': self.replans,
                                      't_start': round(self.now(), 2)}
                    self._set_phase('ASSEMBLING', f'slot {k}/{self.n_f}: {robot} moving ({path_length(path):.1f} m)')
                    self._set_sub('drive')
                    return
            self.replans += 1
            if self.replans > int(self.a['max_replans']):
                self._fail(f'no feasible assembly path for slot {k} (candidates {candidates})')
            else:
                self.get_logger().warn(f'No path for slot {k}; retrying ({self.replans})')
                self._set_sub('wait_replan')
            return
        if self.sub == 'wait_replan':
            if self.now() - self.t_sub > 3.0:
                self._set_sub('plan')
            return
        if self.sub == 'drive':
            robot = self.mover
            pose = self.world_pose(robot)
            if not self._fresh(robot):
                self._cmd(robot, 0.0, 0.0)
                return
            # Safety monitor: other robots stand still; stop and replan if we get too close.
            close = min((math.hypot(pose[0] - o[0], pose[1] - o[1]) for o in
                         (self.world_pose(r) for r in self.robots if r != robot) if o), default=math.inf)
            reason = None
            if close < 0.40:
                reason = f'proximity {close:.2f} m'
            elif abs(self.tracker.cross_track) > 0.30:
                reason = f'cross-track {self.tracker.cross_track:+.2f} m'
            elif self.now() - self.t_move > float(self.a['robot_timeout']):
                reason = 'timeout'
            if reason:
                self._cmd(robot, 0.0, 0.0)
                self.replans += 1
                self.get_logger().warn(f'Assembly {robot}: {reason} -> replan ({self.replans})')
                if self.replans > int(self.a['max_replans']):
                    self._fail(f'assembly of {robot} failed: {reason}')
                    return
                self._set_sub('wait_replan')
                return
            v, w = self.tracker.step(pose)
            self._cmd(robot, v, w)
            if self.tracker.done:
                self._set_sub('arrive')
            return
        if self.sub == 'arrive':
            robot = self.mover
            self._cmd(robot, 0.0, 0.0)
            if self.now() - self.t_sub < 1.0:   # let it come to rest
                return
            pose = self.world_pose(robot)
            sx, sy, syaw = self.slots_world[self.slot_k]
            err, eyaw = math.hypot(pose[0] - sx, pose[1] - sy), abs(wrap(pose[2] - syaw))
            if err > float(self.a['position_tolerance']) or eyaw > float(self.a['yaw_tolerance']):
                self.replans += 1
                self.get_logger().warn(f'{robot} off slot ({err:.2f} m, {eyaw:.2f} rad) -> replan')
                if self.replans > int(self.a['max_replans']):
                    self._fail(f'{robot} could not reach slot {self.slot_k}')
                    return
                self._set_sub('plan')
                return
            self.asm_entry.update({'t_end': round(self.now(), 2), 'slot_error_estimate_m': round(err, 3),
                                   'slot_yaw_error_rad': round(eyaw, 3), 'replans': self.replans})
            gt = self.gt.get(robot)
            if gt:
                self.asm_entry['slot_error_ground_truth_m'] = round(math.hypot(gt[0] - sx, gt[1] - sy), 3)
            self.asm_log.append(self.asm_entry)
            self.slot_of[robot] = self.slot_k
            self.get_logger().info(f'Slot {self.slot_k} filled by {robot} (error {err:.3f} m, {eyaw:.3f} rad)')
            self.mover, self.tracker, self.path, self.replans = None, None, None, 0
            self.slot_k += 1
            self._set_sub('plan' if self.slot_k <= self.n_f else 'reseed')
            return
        if self.sub == 'reseed':
            # Column heading = principal axis of the 7 estimated positions (map frame), so the
            # seeded reference matches where the robots actually stand, not the leader's own yaw.
            pts = [self.est[r][:2] for r in sorted(self.robots, key=lambda r: self.slot_of[r])]
            xs = [p[0] for p in pts]
            ys = [p[1] for p in pts]
            mx, my = sum(xs) / len(xs), sum(ys) / len(ys)
            sxx = sum((x - mx) ** 2 for x in xs)
            syy = sum((y - my) ** 2 for y in ys)
            sxy = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
            yaw = 0.5 * math.atan2(2 * sxy, sxx - syy)
            if math.cos(yaw) * (xs[0] - xs[-1]) + math.sin(yaw) * (ys[0] - ys[-1]) < 0:
                yaw = wrap(yaw + math.pi)                      # tail -> leader
            self.get_logger().info(f'Column heading {yaw:+.3f} rad (leader yaw {self.est["leader"][2]:+.3f})')
            self.reseed_pub.publish(self._pose_stamped(self.est['leader'][0], self.est['leader'][1], yaw))
            self._set_phase('ASSEMBLING', 'all slots filled; activating formation control')
            self._set_sub('activate')
            return
        if self.sub == 'activate':
            if self.now() - self.t_sub < 1.5:   # the reseeded trajectory reaches the followers
                return
            slots = {r: s for r, s in self.slot_of.items() if r != 'leader'}
            self.act_pub.publish(String(data=json.dumps({'active': True, 'spacing': self.spacing, 'slots': slots})))
            self._set_sub('verify')
            return
        if self.sub == 'verify':
            st = [self.fstate.get(f) for f in self.followers]
            ok = all(s is not None and s.status == FollowerState.STATUS_HOLDING and
                     abs(s.along_track_error) < 0.2 and abs(s.cross_track_error) < 0.15 for s in st)
            if ok and self.now() - self.t_sub > 3.0:
                self._assembly_done()
            elif self.now() - self.t_sub > 30.0:
                bad = {f: (s.status if s else None) for f, s in zip(self.followers, st)}
                self._fail(f'followers did not settle into HOLDING after activation: {bad}')
            return

    def _assembly_done(self):
        duration = self.now() - self.t_phase
        report = {'seed': self.seed, 'duration_s': round(duration, 1), 'slots': self.asm_log,
                  'slot_assignment': self.slot_of,
                  'final_follower_status': {f: {'status': int(self.fstate[f].status),
                                                'along_error_m': round(self.fstate[f].along_track_error, 3),
                                                'cross_error_m': round(self.fstate[f].cross_track_error, 3)}
                                            for f in self.followers}}
        self._write_json('assembly.json', report)
        self.get_logger().info(f'ASSEMBLY COMPLETE in {duration:.1f} s: slots {self.slot_of}')
        if not self.explore_enabled:
            self._set_phase('READY', 'assembled: give a 2D Goal Pose in RViz')
            self._set_sub('nav_ready')
            return
        self._set_phase('EXPLORING', 'waiting for Nav2')
        self._set_sub('wait_nav')

    def _fail(self, why):
        """Critical failure (assembly impossible, Nav2 missing, internal error): stop and save."""
        self._stop('FAILED', why)

    # ---------------------------------------------------------------- EXPLORING
    def _grid(self):
        m = self.map_msg
        return OccGrid.from_msg_data(m.data, m.info.width, m.info.height, m.info.resolution,
                                     m.info.origin.position.x, m.info.origin.position.y,
                                     self.xp.free_threshold, self.xp.occupied_threshold)

    def _select(self, blacklist):
        lx, ly, lyaw, _ = self.est['leader']
        mates = [(self.est[f][0], self.est[f][1]) for f in self.followers if f in self.est]
        return select_goal(self.last_grid, (lx, ly, lyaw), mates, self.xp, blacklist,
                           skip=lambda f: self.sup.is_exhausted(frontier_key(f)))

    def _exploring(self):
        if self.sub == 'wait_nav':
            if self.nav.server_is_ready() and self.planner_client.server_is_ready():
                if self.t_explore is None:
                    self.t_explore = self.now()
                    self.dist_at_explore = self.leader_dist
                self._set_phase('EXPLORING', 'selecting frontier')
                self._set_sub('select')
            elif self.now() - self.t_sub > float(self.e.get('nav_wait_timeout', 180.0)):
                self._fail('Nav2 action servers not available')
            return
        if self.now() - (self.t_explore or self.now()) > self.max_explore_time and self.sub != 'navigate':
            self._stop('STUCK', 'exploration time limit reached')
            return
        if self.sub == 'settle':
            if self.now() - self.t_sub >= float(self.e['settle_time']):
                self._set_sub('select')
            return
        if self.sub == 'select':
            if not self._fresh('leader') or self.map_msg is None:
                return
            self.last_grid = self._grid()
            sel = self._select(self.sup.plan_blacklist)
            self.last_sel = sel
            has_goal = sel.goal is not None
            # The frontier algorithm alone (every Nav2 failure ignored) decides about completion.
            free_sel = sel if not self.sup.plan_blacklist else self._select([])
            decision = self.sup.decide(has_goal, free_sel.goal is not None)
            if decision == GOAL:
                self.completion_checks = 0
                self._request_plan(sel)
                return
            if decision == COMPLETED:
                self.completion_checks += 1
                self.get_logger().info(
                    f'No reachable unexplored frontier ({self.completion_checks}/{self.e["completion_checks"]}); '
                    f'{len(sel.frontiers)} clusters: '
                    + '; '.join(f'({f.centroid[0]:.1f}, {f.centroid[1]:.1f}) {f.reason}' for f in sel.frontiers[:8]))
                if self.completion_checks >= int(self.e['completion_checks']):
                    self.last_sel = free_sel
                    self._stop('COMPLETED', 'no reachable unexplored frontier remains')
                else:
                    self._set_sub('settle')     # let SLAM update the map, then verify again
                return
            self.completion_checks = 0
            why = (f'Nav2 cannot reach any frontier goal ({self.sup.consecutive_failures} failures in a row, '
                   f'{len(self.sup.plan_blacklist)} goal areas black-listed)')
            if decision == RECOVER:
                self._start_recovery(why)
            else:
                self._stop('STUCK', why + ('; recovery disabled' if not self.sup.recovery_enabled else
                                           f'; {self.sup.recoveries_in_row} recoveries without progress'))
            return
        if self.sub == 'validate_wait_accept':
            if not self.plan_future.done():
                return
            gh = self.plan_future.result()
            if not gh.accepted:
                self._reject('planner rejected the request')
                return
            self.plan_future = gh.get_result_async()
            self._set_sub('validate_wait_result')
            return
        if self.sub == 'validate_wait_result':
            if not self.plan_future.done():
                if self.now() - self.t_sub > 15.0:
                    self._reject('planner timeout')
                return
            res = self.plan_future.result()
            poses = [(p.pose.position.x, p.pose.position.y) for p in res.result.path.poses]
            if res.status != GoalStatus.STATUS_SUCCEEDED or len(poses) < 2:
                self._reject('no Nav2 path')
                return
            ok, bad = path_is_safe(self.last_grid, self.last_sel.clearance, poses, self.path_clearance,
                                   free_like=self.last_sel.free_like)
            if not ok:
                self._reject(f'Nav2 path too narrow / through unknown at ({bad[0]:.2f}, {bad[1]:.2f})')
                return
            goal = NavigateToPose.Goal()
            goal.pose = self._pose_stamped(*self.goal)
            self.nav_future = self.nav.send_goal_async(goal)
            self.t_goal = self.now()
            self.goal_entry = {'goal_map': [round(v, 2) for v in self.goal],
                               'frontier_map': [round(v, 2) for v in self.goal_frontier.centroid],
                               'frontier_size_m': round(self.goal_frontier.size_m, 2),
                               't_start': round(self.now(), 1), 'plan_length_m': round(sum(
                                   math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(poses, poses[1:])), 2)}
            n = sum(1 for x in self.explore_log if x.get('result') != 'REJECTED') + 1
            self._set_phase('EXPLORING', f'goal {n} -> ({self.goal[0]:.1f}, {self.goal[1]:.1f})')
            self._set_sub('navigate')
            return
        if self.sub == 'navigate':
            if self.goal_handle is None:
                if not self.nav_future.done():
                    return
                gh = self.nav_future.result()
                if not gh.accepted:
                    self._reject('NavigateToPose rejected')
                    return
                self.goal_handle = gh
                self.nav_future = gh.get_result_async()
                return
            if self.nav_future.done():
                status = self.nav_future.result().status
                self.goal_handle = None
                self._goal_finished({GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_ABORTED: 'ABORTED',
                                     GoalStatus.STATUS_CANCELED: 'CANCELED'}.get(status, str(status)))
                return
            if self.now() - self.t_goal > float(self.e['goal_timeout']):
                self.get_logger().warn('Exploration goal timeout: cancelling')
                self.goal_handle.cancel_goal_async()
                self.goal_entry['timeout'] = True
                self.t_goal = math.inf     # wait for the cancel result
            return

    def _request_plan(self, sel):
        self.goal, self.goal_frontier = sel.goal, sel.frontier
        req = ComputePathToPose.Goal()
        req.goal = self._pose_stamped(*self.goal)
        req.planner_id = 'GridBased'
        req.use_start = False
        self.plan_future = self.planner_client.send_goal_async(req)
        self._set_sub('validate_wait_accept')

    def _goal_finished(self, result):
        self.goal_entry.update({'result': result, 't_end': round(self.now(), 1)})
        self.explore_log.append(self.goal_entry)
        self.get_logger().info(f'Exploration goal: {result}')
        self.sup.on_nav_result(self.goal, frontier_key(self.goal_frontier), result)
        self._write_json('exploration_progress.json', self.explore_log)
        self._set_sub('settle')

    def _reject(self, why):
        self.get_logger().warn(f'Goal ({self.goal[0]:.2f}, {self.goal[1]:.2f}) rejected: {why}')
        self.explore_log.append({'goal_map': [round(v, 2) for v in self.goal], 'result': 'REJECTED', 'reason': why,
                                 't': round(self.now(), 1)})
        self.sup.on_plan_rejected(self.goal, why)
        self.goal = None
        self._set_sub('select')

    def _pose_stamped(self, x, y, yaw):
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.header.stamp = self.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = float(x), float(y)
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return p

    # ---------------------------------------------------------------- RECOVERING (column backup)
    def _activation(self, active, reason=''):
        slots = {r: s for r, s in self.slot_of.items() if r != 'leader'}
        self.act_pub.publish(String(data=json.dumps({'active': active, 'reason': reason,
                                                     'spacing': self.spacing, 'slots': slots})))

    def _start_recovery(self, why, overrides=None):
        rp = dict(self.rp_base)
        rp.update(overrides or {})
        self.rp = RecoveryParams(**rp)
        self.rec = {'start': round(self.now(), 1), 'trigger': why, 'params': rp}
        self.get_logger().warn(f'RECOVERY: {why}')
        self._set_phase('RECOVERING', 'stopping Nav2')
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
            self.goal_handle = None
        self.goal = None
        self._set_sub('rec_cancel')

    def _recovering(self):
        if self.sub == 'rec_cancel':
            # No new Nav2 goal is sent while RECOVERING; wait for the Nav2 command stream to stop.
            if self.now() - self.t_sub >= 2.5:
                self.traj_ctl_pub.publish(String(data='pause'))
                self._activation(False, 'recovery')
                self._set_sub('rec_plan')
            return
        if self.sub == 'rec_plan':
            if self.now() - self.t_sub < 1.0 or self.traj_msg is None:
                return
            order = sorted(self.robots, key=lambda r: self.slot_of[r])
            if not all(self._fresh(r, self.rp.comm_timeout) for r in order):
                self._recovery_failed('communication lost before recovery start')
                return
            traj = Trajectory(self.traj_msg.x, self.traj_msg.y, self.traj_msg.s)
            plan, why = plan_reverse(traj, [(r, *self.est[r][:3]) for r in order], self.spacing, self.rp)
            if plan is None:
                self._recovery_failed(f'no safe reverse segment: {why}')
                return
            self.rec.update({'distance_planned_m': round(plan.distance, 3), 'robots': plan.names})
            self.rev = ReverseController(traj, plan, self.rp)
            self.rev_start = {r: self.est[r][:2] for r in order}
            self.t_last = self.now()
            self._set_phase('RECOVERING', f'column reversing {plan.distance:.2f} m along the driven path')
            self._set_sub('rec_reverse')
            return
        if self.sub == 'rec_reverse':
            now = self.now()
            dt, self.t_last = max(now - self.t_last, 1e-3), now
            poses = {r: (*self.est[r][:3], (self.get_clock().now() - self.est[r][3]).nanoseconds * 1e-9)
                     for r in self.robots if r in self.est}
            cmds, status = self.rev.step(poses, dt)
            for r, (v, w) in cmds.items():
                self._cmd(r, v, w)
            self.detail = f'column reversing {self.rev.sigma:.2f}/{self.rev.plan.distance:.2f} m'
            if status == DONE:
                self._set_sub('rec_stop_ok')
            elif status != RUNNING:
                self.get_logger().error(f'RECOVERY ABORTED: {status} -> all robots stopped')
                self.rec['abort'] = status
                self._set_sub('rec_stop_fail')
            return
        if self.sub in ('rec_stop_ok', 'rec_stop_fail'):
            for r in self.robots:                      # every robot stops, repeatedly for 1 s
                self._cmd(r, 0.0, 0.0)
            if self.now() - self.t_sub < 1.0:
                return
            self.rec.update({'max_lateral_error_m': round(self.rev.max_lateral, 3),
                             'max_along_error_m': round(self.rev.max_along, 3),
                             'min_robot_distance_m': round(self.rev.min_pair, 3),
                             'reversed_m': {r: round(math.hypot(self.est[r][0] - self.rev_start[r][0],
                                                                 self.est[r][1] - self.rev_start[r][1]), 3)
                                            for r in self.robots},
                             'spacing_min_max_m': [round(min(min(g) for g in self.rev.spacing_log), 3),
                                                   round(max(max(g) for g in self.rev.spacing_log), 3)]
                             if self.rev.spacing_log else None})
            self.traj_ctl_pub.publish(String(data='rewind'))
            if self.sub == 'rec_stop_fail':
                self._recovery_failed(self.rec.get('abort', 'aborted'), stopped=True)
                return
            self._set_sub('rec_activate')
            return
        if self.sub == 'rec_activate':
            if self.now() - self.t_sub >= 1.0:
                self._activation(True)
                self._set_sub('rec_verify')
            return
        if self.sub == 'rec_verify':
            if self._formation_ok() and self.now() - self.t_sub > 3.0:
                self.rec['result'] = 'SUCCEEDED'
                self.rec['end'] = round(self.now(), 1)
                self.recoveries.append(self.rec)
                self.get_logger().info(f'RECOVERY SUCCEEDED: {self.rec.get("reversed_m")}')
                self.sup.on_recovery_finished(True)
                self._write_json('recoveries.json', self.recoveries)
                self._set_phase('EXPLORING', 'recovered; selecting a new frontier goal')
                self._set_sub('settle')
            elif self.now() - self.t_sub > float(self.rcfg.get('verify_timeout', 20.0)):
                self._recovery_failed('formation not re-established after recovery', stopped=True)
            return

    def _formation_ok(self):
        st = [self.fstate.get(f) for f in self.followers]
        return all(s is not None and s.status == FollowerState.STATUS_HOLDING and
                   abs(s.along_track_error) < 0.25 and abs(s.cross_track_error) < 0.2 for s in st)

    def _recovery_failed(self, why, stopped=False):
        for r in self.robots:
            self._cmd(r, 0.0, 0.0)
        if not stopped:
            self.traj_ctl_pub.publish(String(data='rewind'))
        self.rec.update({'result': 'FAILED', 'reason': why, 'end': round(self.now(), 1)})
        self.recoveries.append(self.rec)
        self._write_json('recoveries.json', self.recoveries)
        self.sup.on_recovery_finished(False)
        # Followers stay inactive (no command -> stopped by the controller timeout); the leader
        # has no Nav2 goal. 'resume' on /langrobot/mission_command re-activates the formation.
        self._stop('STUCK', f'recovery failed: {why}')

    # ---------------------------------------------------------------- operator commands
    def _on_command(self, msg):
        """'recover [key=value ...]' : start a column backup now (testing / operator)
           'resume'                   : from STUCK, re-activate the formation and explore again"""
        words = msg.data.split()
        if not words:
            return
        if words[0] == 'recover' and self.phase == 'EXPLORING' and self.sub != 'wait_nav':
            overrides = {}
            for w in words[1:]:
                k, _, v = w.partition('=')
                if k in RecoveryParams.__dataclass_fields__:
                    overrides[k] = float(v)
            self._start_recovery('operator command', overrides)
        elif words[0] == 'resume' and self.phase == 'STUCK':
            self.get_logger().info('RESUME requested: re-activating the formation')
            self.sup.recoveries_in_row = 0
            self.sup.consecutive_failures = 0
            self.sup.plan_blacklist = []
            self.traj_ctl_pub.publish(String(data='rewind'))
            self._set_phase('EXPLORING', 'resuming: verifying formation')
            self._set_sub('resume_activate')
        else:
            self.get_logger().warn(f'command {msg.data!r} ignored in phase {self.phase}/{self.sub}')

    def _resume(self):
        if self.sub == 'resume_activate':
            if self.now() - self.t_sub >= 1.0:
                self._activation(True)
                self._set_sub('resume_verify')
            return True
        if self.sub == 'resume_verify':
            if self._formation_ok() and self.now() - self.t_sub > 3.0:
                self._set_sub('select')
            elif self.now() - self.t_sub > 30.0:
                self._stop('STUCK', 'formation not re-established after resume')
            return True
        return False

    # ---------------------------------------------------------------- NAVIGATING (2D Goal Pose)
    def _navigation(self):
        """Display-only state machine for operator goals; the robots are driven by Nav2 (leader)
        and the follower formation controllers, exactly as in the original formation demo."""
        if self.nav_goal_status is None:
            return
        gid, status = self.nav_goal_status
        goal_txt = f'({self.user_goal[0]:.1f}, {self.user_goal[1]:.1f})' if self.user_goal else ''
        if status in (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING):
            if self.nav_run is None or self.nav_run['id'] != gid:
                self.nav_run = {'id': gid, 'goal_map': self.user_goal, 't_start': self.now(),
                                'leader_s0': self.leader_dist, 'min_gap_m': math.inf, 'max_cross_m': 0.0,
                                'max_along_m': 0.0, 'safety_stops': 0, 'comm_lost': 0}
            r = self.nav_run
            for f in self.followers:
                s = self.fstate.get(f)
                if s is None:
                    continue
                r['min_gap_m'] = min(r['min_gap_m'], s.gap_ahead)
                r['max_cross_m'] = max(r['max_cross_m'], abs(s.cross_track_error))
                r['max_along_m'] = max(r['max_along_m'], abs(s.along_track_error))
                r['safety_stops'] += s.status == FollowerState.STATUS_SAFETY_STOP
                r['comm_lost'] += s.status == FollowerState.STATUS_COMM_LOST
            gaps = [self.fstate[f].gap_ahead for f in self.followers if f in self.fstate]
            self._set_phase('NAVIGATING', f'goal {goal_txt}: leader on Nav2, 6 followers on its path; '
                                          f'min gap {min(gaps):.2f} m' if gaps else f'goal {goal_txt}')
            return
        if self.nav_run is not None and self.nav_run['id'] == gid and 'result' not in self.nav_run:
            r = self.nav_run
            result = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_ABORTED: 'ABORTED',
                      GoalStatus.STATUS_CANCELED: 'CANCELED'}.get(status, str(status))
            stopped = abs(self.leader_v) < 0.02 and all(
                self.fstate.get(f) is not None and self.fstate[f].status == FollowerState.STATUS_HOLDING
                for f in self.followers)
            if result == 'SUCCEEDED' and not stopped:
                self._set_phase('NAVIGATING', f'goal {goal_txt} reached by the leader; followers closing up')
                return
            r.update({'result': result, 't_end': self.now(),
                      'duration_s': round(self.now() - r['t_start'], 1),
                      'leader_distance_m': round(self.leader_dist - r['leader_s0'], 2),
                      'all_stopped_holding': stopped})
            self.nav_log.append({k: (round(v, 3) if isinstance(v, float) else v)
                                 for k, v in r.items() if k not in ('id', 'leader_s0', 't_start', 't_end')})
            self._write_json('navigation.json', self.nav_log)
            self.get_logger().info(f'NAVIGATION GOAL {len(self.nav_log)} {result}: {self.nav_log[-1]}')
            if result == 'SUCCEEDED':
                self._set_phase('ARRIVED', f'goal {goal_txt} reached; all 7 robots stopped. Give another goal.')
            else:
                self._set_phase('READY', f'last goal {result}; give a 2D Goal Pose in RViz')

    # ---------------------------------------------------------------- mission end (any state)
    def _stop(self, status, why):
        """Terminal state COMPLETED / STUCK / FAILED: stop, save the (partial) map + status."""
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
            self.goal_handle = None
        if self.phase in ('ASSEMBLING', 'RECOVERING'):
            for r in self.robots:
                self._cmd(r, 0.0, 0.0)
        report = {'status': status, 'reason': why, 'seed': self.seed, 'world': self.world,
                  'phase_before': self.phase, 'sim_time_s': round(self.now(), 1),
                  'exploration_duration_s': round(self.now() - self.t_explore, 1) if self.t_explore else 0.0,
                  'leader_distance_m': round(self.leader_dist - (self.dist_at_explore or self.leader_dist), 2),
                  'goals_sent': sum(1 for x in self.explore_log if x.get('result') != 'REJECTED'),
                  'goals_succeeded': sum(1 for x in self.explore_log if x.get('result') == 'SUCCEEDED'),
                  'goals_rejected_before_sending': sum(1 for x in self.explore_log if x.get('result') == 'REJECTED'),
                  'failed_goals': self.sup.failed_goals, 'recovery_attempts': self.recoveries,
                  'supervisor': {k: v for k, v in self.sup.summary().items() if k != 'failed_goals'},
                  'assembly': self.asm_log, 'goals': self.explore_log}
        try:
            if self.map_msg is not None:
                m = self.map_msg
                base = os.path.expanduser(self.e['map_save_path']) + f'_{self.run_id}'
                report['map_yaml'] = write_map(base, m.data, m.info.width, m.info.height, m.info.resolution,
                                               (m.info.origin.position.x, m.info.origin.position.y))
                g = self._grid()
                report['coverage_of_reachable_free_space'] = round(coverage(
                    g, self.prior, self.prior_reach, lambda x, y: self._world_to_map_arrays(x, y)), 3)
                report['coverage_note'] = ('fraction of the prior-map free cells reachable by a robot (planner '
                                           'clearance) that are known (free or occupied) in the saved SLAM map')
                report['mapped_area_m2'] = round(int((g.state != 0).sum()) * g.res ** 2, 1)
                sel = self.last_sel
                report['remaining_frontiers'] = [
                    {'centroid_map': [round(v, 2) for v in f.centroid], 'size_m': round(f.size_m, 2),
                     'reason': f.reason or 'goal available (not reached)'} for f in (sel.frontiers if sel else [])]
                with open(base + '_mission.json', 'w') as fh:
                    json.dump(report, fh, indent=2)
            else:
                report['map_yaml'] = None
                report['map_note'] = 'no SLAM map received; nothing to save'
        except Exception as ex:  # saving must never hide the stop itself
            report['map_error'] = repr(ex)
        self._write_json('mission.json', report)
        cov = report.get('coverage_of_reachable_free_space')
        self.get_logger().info(f'MISSION {status}: {why}; coverage '
                               f'{"n/a" if cov is None else f"{cov:.1%}"}; map {report.get("map_yaml")}')
        detail = f'{why}; coverage {"n/a" if cov is None else f"{cov:.0%}"}'
        self._set_phase(status, detail)

    def _world_to_map_arrays(self, x, y):
        sx, sy, syaw = self.spawn
        c, s = math.cos(-syaw), math.sin(-syaw)
        dx, dy = x - sx, y - sy
        return c * dx - s * dy, s * dx + c * dy

    # ================================================================ RViz markers
    def _marker(self, ns, mid, mtype, rgb, a=1.0):
        m = Marker()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = ns, mid, mtype, Marker.ADD
        m.color.r, m.color.g, m.color.b, m.color.a = float(rgb[0]), float(rgb[1]), float(rgb[2]), float(a)
        m.pose.orientation.w = 1.0
        return m

    def _draw(self):
        arr = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        rgb = PHASE_COLOR.get(self.phase, (1, 1, 1))
        lead = self.est.get('leader')
        txt = self._marker('phase', 0, Marker.TEXT_VIEW_FACING, rgb)
        txt.text = f'{self.phase}  {self.detail}'[:90]
        txt.scale.z = 0.35
        if lead:
            txt.pose.position.x, txt.pose.position.y = lead[0], lead[1]
        txt.pose.position.z = 1.4
        arr.markers.append(txt)
        big = self._marker('phase', 1, Marker.TEXT_VIEW_FACING, rgb)
        big.text = f'LangRobot: {self.phase}'
        big.scale.z = 0.7
        rx, ry, _ = self.to_map(*self.slots_world[0])
        big.pose.position.x, big.pose.position.y, big.pose.position.z = rx, ry + 2.5, 2.0
        arr.markers.append(big)
        if self.phase in ('DEPLOYMENT', 'ASSEMBLING'):
            for k, (x, y, yaw) in enumerate(self.slots_world):
                mx, my, _ = self.to_map(x, y, yaw)
                filled = k < self.slot_k
                m = self._marker('assembly_slots', k, Marker.CUBE, (0.2, 1.0, 0.2) if filled else (0.8, 0.4, 1.0), 0.35)
                m.pose.position.x, m.pose.position.y, m.pose.position.z = mx, my, 0.02
                m.scale.x, m.scale.y, m.scale.z = 0.34, 0.2, 0.04
                arr.markers.append(m)
            if self.path:
                m = self._marker('assembly_path', 0, Marker.LINE_STRIP, (0.8, 0.4, 1.0))
                m.scale.x = 0.04
                for q in self.path[::2]:
                    mx, my, _ = self.to_map(q[0], q[1])
                    m.points.append(Point(x=mx, y=my, z=0.05))
                arr.markers.append(m)
        sel = self.last_sel
        if sel is not None and self.phase in ('EXPLORING', 'RECOVERING', 'COMPLETED', 'STUCK'):
            g = self.last_grid
            for i, f in enumerate(sel.frontiers):
                m = self._marker('frontiers', i, Marker.POINTS,
                                 (0.0, 1.0, 0.3) if f is sel.frontier else
                                 ((0.0, 0.8, 1.0) if not f.reason else (1.0, 0.3, 0.3)), 0.9)
                m.scale.x = m.scale.y = 0.06
                for r, c in f.cells[::2]:
                    x, y = g.to_xy(r, c)
                    m.points.append(Point(x=x, y=y, z=0.03))
                arr.markers.append(m)
        if self.goal is not None and self.phase == 'EXPLORING':
            m = self._marker('exploration_goal', 0, Marker.ARROW, (0.0, 1.0, 0.3))
            m.pose.position.x, m.pose.position.y, m.pose.position.z = self.goal[0], self.goal[1], 0.1
            m.pose.orientation.z, m.pose.orientation.w = math.sin(self.goal[2] / 2), math.cos(self.goal[2] / 2)
            m.scale.x, m.scale.y, m.scale.z = 0.6, 0.1, 0.1
            arr.markers.append(m)
        for i, (bx, by) in enumerate(self.sup.plan_blacklist):
            m = self._marker('rejected_goals', i, Marker.SPHERE, (1.0, 0.2, 0.2), 0.6)
            m.pose.position.x, m.pose.position.y, m.pose.position.z = bx, by, 0.1
            m.scale.x = m.scale.y = m.scale.z = 0.2
            arr.markers.append(m)
        self.marker_pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = SwarmMission()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if node.mover:
                node._cmd(node.mover, 0.0, 0.0)
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
