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
import threading
import time

import numpy as np
import rclpy
import yaml
from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import Point, PoseStamped, TwistStamped
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker, MarkerArray

from langrobot_msgs.msg import FollowerState, FormationPlan, LeaderState, LeaderTrajectory, SafetyStatus
from langrobot_msgs.srv import ConfigureFormation
from langrobot_formation import formation_catalog as fcat
from langrobot_formation import formation_feasibility as ffeas
from langrobot_formation.formation_request import shape_to_response, to_spec
from langrobot_formation.assembly_planner import (AssemblyPlanner, PathTracker, PlannerParams,
                                                  TrackerParams, path_length, wrap)
from langrobot_formation.frontiers import (ExploreParams, OccGrid, coverage, frontier_key,
                                           path_is_safe, select_goal, write_map)
from langrobot_formation.leader_state_publisher import yaw_from_quat
from langrobot_formation.mission_logic import COMPLETED, GOAL, RECOVER, ExplorationSupervisor
from langrobot_formation.reverse_recovery import DONE, RUNNING, RecoveryParams, ReverseController, plan_reverse
from langrobot_formation.trajectory import Trajectory
from langrobot_formation.planning.candidates import plan_candidates
from langrobot_formation.planning.robust_input import PoseWindow, average_pose, split_sets
from langrobot_formation.prior_map import column_slots, load_prior_map, reachable_mask
from langrobot_formation.multi_robot_assembly import (MultiParams, ScheduledTracker, _discs, _min_disc_distance,
                                                     clock_rate, plan_assembly, schedule_record)
from langrobot_formation.robot_registry import load_registry
from langrobot_formation.formation_geometry import REGISTRY as FORMATIONS, FormationError, build as build_formation
from langrobot_formation.prior_map import validate_rendezvous

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
PHASE_COLOR = {'AWAITING_FORMATION': (0.9, 0.9, 0.9), 'AWAITING_CONFIRMATION': (1.0, 0.85, 0.0),
               'EXPLORATION_PAUSED': (1.0, 0.85, 0.0), 'EXPLORATION_STOPPED': (0.9, 0.9, 0.9),
               'DEPLOYMENT': (0.9, 0.9, 0.9), 'ASSEMBLING': (0.8, 0.4, 1.0), 'EXPLORING': (0.2, 0.7, 1.0),
               'GLOBAL_ASSEMBLY_PLANNING': (0.8, 0.4, 1.0), 'ASSEMBLY_EXECUTION': (0.8, 0.4, 1.0),
               'ASSEMBLY_RECOVERY': (1.0, 0.45, 0.0), 'FORMATION_VERIFICATION': (0.4, 0.8, 1.0),
               'READY': (0.9, 0.9, 0.9), 'NAVIGATING': (0.2, 0.7, 1.0), 'ARRIVED': (0.2, 1.0, 0.3),
               'RECOVERING': (1.0, 0.85, 0.0), 'STUCK': (1.0, 0.45, 0.0), 'COMPLETED': (0.2, 1.0, 0.3),
               'FAILED': (1.0, 0.2, 0.2), 'FORMATION_PLANNING': (0.8, 0.4, 1.0),
               'TRANSITION_EXECUTION': (0.8, 0.4, 1.0), 'TRANSITION_VERIFICATION': (0.4, 0.8, 1.0),
               'STATIC_HOLD': (0.2, 1.0, 0.3), 'TRANSITION_FROZEN': (1.0, 0.45, 0.0)}
# Universal formations (docs/formations/FORMATION_DESIGN_PROPOSAL.md, approved 2026-12-04 with amendments)
FT_ACTIVE = ('FORMATION_PLANNING', 'TRANSITION_EXECUTION', 'TRANSITION_VERIFICATION')
FT_EXECUTE_FROM = ('AWAITING_FORMATION', 'READY', 'ARRIVED', 'STATIC_HOLD', 'TRANSITION_FROZEN')
FT_PREVIEW_FROM = FT_EXECUTE_FROM + ('AWAITING_CONFIRMATION', 'NAVIGATING', 'COMPLETED', 'EXPLORATION_STOPPED')


class SwarmMission(Node):

    def __init__(self, **kwargs):
        super().__init__('swarm_mission', **kwargs)
        cfg_file = self.declare_parameter('config_file', '').value
        self.world = self.declare_parameter('world_file', '').value
        sx, sy, syaw = self.declare_parameter('leader_spawn', [0.0, 0.0, 0.0]).value
        self.spawn = (float(sx), float(sy), float(syaw))       # world pose of the map origin
        self.seed = int(self.declare_parameter('seed', 0).value)
        self.explore_enabled = bool(self.declare_parameter('explore', True).value)
        # Operator flow: formation selection + confirmation before assembly, then operator goals and
        # operator-started exploration ('mission_cli' / 'exploration_cli'). False = the original
        # automatic deployment -> assembly -> exploration.
        self.operator_flow = bool(self.declare_parameter('operator_flow', False).value)
        self.max_explore_time = float(self.declare_parameter('max_exploration_time', 2400.0).value)
        out_root = os.path.expanduser(self.declare_parameter('report_dir', '~/.ros/langrobot_missions').value)
        with open(cfg_file) as fh:
            self.cfg = yaml.safe_load(fh)
        # Permanent identities (config/robots.yaml): never derived from order, colour or name.
        self.reg = load_registry(self.declare_parameter('registry_file', '').value)
        self.leader_ns = self.reg.leader.namespace
        self.followers = [r.namespace for r in self.reg.followers]
        self.robots = [self.leader_ns] + self.followers
        self.n_f = len(self.followers)
        self.assembly_mode = self.declare_parameter('assembly_mode', 'simultaneous').value
        if self.assembly_mode not in ('simultaneous', 'sequential'):
            raise ValueError('assembly_mode must be simultaneous or sequential')
        self.cmd_topic = self.declare_parameter('cmd_topic', 'cmd_vel_stamped').value
        self.safety_enabled = bool(self.declare_parameter('safety_enabled', False).value)
        a = self.cfg['assembly']
        self.a = a
        self.spacing = float(a['spacing'])
        self.slots_world = column_slots(tuple(a['rendezvous']), self.n_f, self.spacing)
        self.formation_id, self.formation_params = 0, {'spacing': self.spacing}
        self.offsets = [self.spacing * k for k in range(self.n_f + 1)]     # metres behind slot 0
        self.preview = None            # planned assembly waiting for the operator's confirmation
        self.previewing = False        # planning a preview: NOTHING may move until 'confirm'
        self.fv_creep = self.fv_creep_tried = False   # formation creep correction (see _creep_check)
        self.explore_bounds = [float(v) for v in self.cfg['exploration'].get('bounds', []) or []]
        pm = self.cfg['prior_map']
        self.prior = load_prior_map(self.world, pm['bounds'], pm.get('resolution', 0.05),
                                    [tuple(b) for b in pm.get('extra_obstacles', [])])
        self.prior_reach = reachable_mask(self.prior, self.slots_world[0][:2], float(a['plan_clearance']))
        self.planner = AssemblyPlanner(self.prior, PlannerParams(
            margin=float(a['plan_clearance']) - PlannerParams.circle_radius))
        sim = a.get('simultaneous', {}) or {}
        self.mp = MultiParams(**{k: type(getattr(MultiParams, k))(v) for k, v in sim.items()
                                 if k in MultiParams.__dataclass_fields__})
        self.asm_cfg = {'stall_timeout': float(sim.get('stall_timeout', 25.0)),
                        'runtime_min_disc_distance': float(sim.get('runtime_min_disc_distance', 0.38)),
                        'max_recoveries': int(sim.get('max_recoveries', 2)),
                        'max_planning_attempts': int(sim.get('max_planning_attempts', 2)),
                        'fallback_sequential': bool(sim.get('fallback_sequential', True)),
                        'pose_timeout': float(sim.get('pose_timeout', 0.5))}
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
        self.beat_pub = self.create_publisher(String, '/langrobot/coordinator_heartbeat', 10)
        self.create_subscription(String, '/langrobot/safety_state', self._on_safety_state, 10)
        self.swarm_stop = ''           # fleet monitor state other than RUN
        self.held_since = None
        self.act_pub = self.create_publisher(String, '/langrobot/formation_activation', LATCHED)
        self.reseed_pub = self.create_publisher(PoseStamped, '/langrobot/reseed_trajectory', 10)
        self.traj_ctl_pub = self.create_publisher(String, '/langrobot/trajectory_control', 10)
        self.create_subscription(LeaderTrajectory, '/langrobot/leader_trajectory', self._on_traj, 10)
        self.create_subscription(String, '/langrobot/mission_command', self._on_command, 10)
        self.explore_pub = self.create_publisher(String, '/langrobot/exploration_status', 10)
        self.preview_pub = self.create_publisher(String, '/langrobot/assembly_preview', LATCHED)
        self.create_timer(1.0, self._publish_exploration_status)
        self.create_subscription(GoalStatusArray, f'/{self.leader_ns}/navigate_to_pose/_action/status', self._on_nav_status, 10)
        self.create_subscription(PoseStamped, f'/{self.leader_ns}/goal_pose', self._on_goal_pose, 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/langrobot/mission_markers', 10)
        # Nominal commands: with the ultrasonic supervisor this is /<ns>/cmd_vel_nominal and the
        # supervisor is the only publisher to the Ackermann controller.
        self.cmd_pubs = {r: self.create_publisher(TwistStamped, f'/{r}/{self.cmd_topic}', 10)
                         for r in self.robots}
        self.safety = {}       # robot -> (SafetyStatus, rx time)
        self.safety_events = []
        for r in self.robots:
            self.create_subscription(SafetyStatus, f'/{r}/safety_status', self._on_safety, 10)
        self.create_subscription(LeaderState, '/langrobot/leader_state', self._on_leader, 10)
        self.create_subscription(FollowerState, '/langrobot/follower_states', self._on_follower, 50)
        self.create_subscription(TFMessage, '/langrobot/ground_truth', self._on_gt, 20)
        self.create_subscription(OccupancyGrid, e.get('map_topic', '/map'), self._on_map, LATCHED)
        self.nav = ActionClient(self, NavigateToPose, f'/{self.leader_ns}/navigate_to_pose')
        self.planner_client = ActionClient(self, ComputePathToPose, f'/{self.leader_ns}/compute_path_to_pose')
        # ---- universal formations: stationary re-assembly into catalogue formations (static or drivable)
        self.fplan_pub = self.create_publisher(FormationPlan, '/langrobot/formation_plan', LATCHED)
        self.create_service(ConfigureFormation, '/langrobot/mission/configure_formation', self._on_configure)
        self.nav_cancel = self.create_client(CancelGoal, f'/{self.leader_ns}/navigate_to_pose/_action/cancel_goal')
        self.fleet_robots, self.t_fleet = {}, None
        self.create_subscription(String, '/langrobot/fleet_status', self._on_fleet_status, 10)
        self.ft = None                 # running universal-formation request (dict)
        self.ft_result = None          # background planning result
        self.ft_gen = 0
        self.pose_hist = {}            # robot -> [(t, x, y)] pose estimates of the last 3 s (noisy: coarse check only)
        plan_cfg = a.get('planning', {}) or {}      # robust planner input: see planning/robust_input.py
        self.plan_candidates = max(1, int(plan_cfg.get('candidates', 1)))
        self.pose_window = PoseWindow(int(plan_cfg.get('pose_samples', 10)) * self.plan_candidates,
                                      float(plan_cfg.get('pose_window_s', 1.0)) * self.plan_candidates)
        self.fv_samples = []           # [(t, [(x, y) per robot])] window of the stand-still check (_column_still)
        self.last_cmd_t = {}           # robot -> time of the last NON-zero FINAL command (supervisor output)
        if self.safety_enabled:        # read-only: the supervisors' output to the Ackermann controllers
            for r in self.robots:
                self.create_subscription(TwistStamped, f'/{r}/cmd_vel_stamped',
                                         lambda m, r=r: self._on_final_cmd(r, m), 10)
        self.ft_fp = ffeas.FeasibilityParams(slot_clearance=float(a['plan_clearance']))
        self.ft_mp = ffeas.transition_multi_params(self.mp)        # 0.35 m reserved gap (disc distance 0.58 m)
        # static formations: heading is formation quality, not collision safety; a robot whose heading cannot be
        # corrected in place is accepted up to this error IF the actual footprints keep the required gaps
        self.static_yaw_tol = float(a.get('static_yaw_tolerance', 0.6))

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
        self.asm_stats = {'planning_cpu_s': 0.0, 'planning_failures': 0, 'recoveries': 0, 'corrections': 0}
        self.t_asm_start = None
        self.sched, self.trackers, self.plan_result = None, {}, None
        self.tau = 0.0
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
        self.create_timer(0.2, lambda: self.beat_pub.publish(String(data=self.phase or '')))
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
        if m.status == LeaderState.STATUS_NOT_LOCALIZED:
            return                       # the pose goes stale, which every phase treats as unsafe
        self.est[self.leader_ns] = (m.pose.position.x, m.pose.position.y, m.yaw, self.get_clock().now())
        self.leader_v = m.linear_velocity
        self.leader_dist = m.distance_travelled

    def _on_follower(self, m):
        if m.status == FollowerState.STATUS_NOT_LOCALIZED:
            self.fstate[m.robot_name] = m
            return
        self.est[m.robot_name] = (m.pose.position.x, m.pose.position.y,
                                  yaw_from_quat(m.pose.orientation), self.get_clock().now())
        self.fstate[m.robot_name] = m

    def _on_gt(self, m):
        for t in m.transforms:
            self.gt[t.child_frame_id] = (t.transform.translation.x, t.transform.translation.y,
                                         yaw_from_quat(t.transform.rotation))

    def _on_map(self, m):
        self.map_msg = m

    def _on_safety_state(self, m):
        parts = m.data.split('|', 3)
        self.swarm_stop = '' if parts[0] == 'RUN' else m.data

    def _paused(self):
        """While the fleet monitor holds the swarm: command zero, run no timeouts, keep the state.
        Returns True while paused. On release, interrupted goals are not continued blindly."""
        if self.swarm_stop and self.phase not in ('COMPLETED', 'STUCK', 'FAILED'):
            if self.held_since is None:
                self.held_since = self.now()
                self.get_logger().warn(f'MISSION PAUSED in {self.phase}: {self.swarm_stop}')
                if self.goal_handle is not None:
                    self.goal_handle.cancel_goal_async()
                    self.goal_handle = None
                    self.goal = None
            for r in self.robots:
                self._cmd(r, 0.0, 0.0)
            return True
        if self.held_since is not None:
            d = self.now() - self.held_since
            self.held_since = None
            self.get_logger().info(f'MISSION RESUMED after {d:.1f} s in {self.phase}/{self.sub}')
            for name in ('t_sub', 't_move', 't_exec', 't_goal', 't_explore'):
                if getattr(self, name, None) is not None:
                    setattr(self, name, getattr(self, name) + d)
            self.t_last, self.stall = self.now(), 0.0
            if self.phase in FT_ACTIVE:
                self._ft_freeze(f'interrupted by a swarm stop ({d:.0f} s); nothing continues by itself: '
                                'formation_cli set ... --execute replans from where the robots stand')
                return False
            if self.operator_flow and self.phase in ('GLOBAL_ASSEMBLY_PLANNING', 'ASSEMBLY_EXECUTION',
                                                     'ASSEMBLY_RECOVERY', 'ASSEMBLING', 'FORMATION_VERIFICATION'):
                # Nothing continues by itself: plan again from where the robots stand, then confirm.
                self._activation(False, 'assembly')
                self.get_logger().warn('assembly interrupted: new preview, confirm to continue')
                self._start_preview()
            elif self.operator_flow and self.phase == 'EXPLORING' and self.sub != 'wait_nav':
                self._set_phase('EXPLORATION_PAUSED', 'interrupted by a swarm stop: exploration_cli resume')
                self._set_sub('paused')
            elif self.phase == 'EXPLORING' and self.sub != 'wait_nav':
                self._set_sub('settle')
            elif self.phase == 'RECOVERING':
                self._recovery_failed('interrupted by a swarm stop')
        return False

    def _on_safety(self, m):
        prev = self.safety.get(m.robot_name)
        if m.status == SafetyStatus.STATUS_EMERGENCY_STOP and (prev is None or prev[0].status != m.status):
            self.safety_events.append({'t': round(self.now(), 1), 'robot_id': int(m.robot_id),
                                       'robot': m.robot_name, 'phase': self.phase, 'detail': m.detail})
        self.safety[m.robot_name] = (m, self.get_clock().now())

    def _safety_blocked(self):
        """Robots whose supervisor reports EMERGENCY_STOP / SENSOR_FAILURE (or no status at all)."""
        if not self.safety_enabled:
            return []
        out = []
        for r in self.robots:
            st = self.safety.get(r)
            if st is None or (self.get_clock().now() - st[1]).nanoseconds * 1e-9 > 1.0 or \
                    st[0].status in (SafetyStatus.STATUS_EMERGENCY_STOP, SafetyStatus.STATUS_SENSOR_FAILURE,
                                     SafetyStatus.STATUS_REMOTE_STOP):
                out.append(r)
        return out

    def rid(self, ns):
        return self.reg.id_of(ns)

    def who(self, ns):
        return f'ID {self.rid(ns)} ({ns})'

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
            self._update_speeds()
            if self._paused():
                return
            self._ft_poll()
            if self.phase == 'FORMATION_PLANNING':
                self._ft_planning_hold()
            elif self.phase == 'TRANSITION_EXECUTION':
                self._transition_execution()
            elif self.phase == 'TRANSITION_VERIFICATION':
                self._transition_verification()
            elif self.phase in ('STATIC_HOLD', 'TRANSITION_FROZEN'):
                self._static_hold()
            elif self.phase == 'DEPLOYMENT':
                self._deployment()
            elif self.phase == 'ASSEMBLING':
                self._assembly()
            elif self.phase == 'GLOBAL_ASSEMBLY_PLANNING':
                self._global_planning()
            elif self.phase == 'ASSEMBLY_EXECUTION':
                self._assembly_execution()
            elif self.phase == 'ASSEMBLY_RECOVERY':
                self._assembly_recovery()
            elif self.phase == 'FORMATION_VERIFICATION':
                self._formation_verification()
            elif self.phase == 'EXPLORING':
                if not self._resume():
                    self._exploring()
            elif self.phase == 'RECOVERING':
                self._recovering()
            elif self.phase in ('READY', 'NAVIGATING', 'ARRIVED') or (
                    self.operator_flow and self.phase in ('COMPLETED', 'EXPLORATION_STOPPED')):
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
        self.t_asm_start = self.now()
        if self.operator_flow:
            self._set_phase('AWAITING_FORMATION', 'select a formation: mission_cli assemble <number>')
            self._set_sub('idle')
            return
        if self.assembly_mode == 'simultaneous':
            self._start_global_planning()
        else:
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
                candidates = [self.leader_ns]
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
            self._enter_verification()      # common formation verification for both assembly modes
            return

    # ---------------------------------------------------------------- GLOBAL_ASSEMBLY_PLANNING
    def _start_preview(self):
        """Operator flow: plan the selected formation, show it, execute only after 'confirm'."""
        self.asm_stats = {'planning_cpu_s': 0.0, 'planning_failures': 0, 'recoveries': 0, 'corrections': 0}
        self.slot_of, self.preview = {}, None
        self.fv_creep = self.fv_creep_tried = False
        if self.assembly_mode == 'sequential':
            self._publish_preview(None, 0.0)
            self._set_phase('AWAITING_CONFIRMATION', f'{FORMATIONS[self.formation_id][0]}: sequential assembly, '
                            'confirm with: mission_cli confirm')
            return
        self.previewing = True
        self._start_global_planning()

    def _creep_check(self, robots):
        """'' if the whole formation may creep forward to correct residual slot errors, else why not.
        Used when a robot ends outside the slot tolerance and cannot be re-planned between its
        neighbours: with formation control active the column drives slowly straight ahead and the
        off-slot follower steers onto its slot (pure pursuit), as a column does while driving."""
        if self.fv_creep_tried:
            return 'creep correction already tried'
        a = self.a
        max_pos, max_yaw = float(a.get('creep_max_position_error', 0.45)), float(a.get('creep_max_yaw_error', 0.8))
        for r in robots:
            e, y = self._slot_errors(r)
            if e > max_pos or y > max_yaw:
                return f'{self.who(r)} too far off its slot for a creep correction ({e:.2f} m, {y:.2f} rad)'
        x, y, yaw = self.world_pose(self.leader_ns)
        dist, need = float(a.get('creep_distance', 1.6)), float(a['plan_clearance'])
        for k in range(int((dist + 0.5) / 0.05) + 1):
            px, py = x + 0.05 * k * math.cos(yaw), y + 0.05 * k * math.sin(yaw)
            if self.prior.clearance_at(px, py) < need:
                return f'no clear straight {dist:.1f} m ahead of the leader for a creep correction'
        return ''

    def _publish_preview(self, sch, cpu):
        p = {'formation_id': self.formation_id, 'formation': FORMATIONS[self.formation_id][0],
             'parameters': self.formation_params, 'mode': self.assembly_mode,
             'slots_behind_leader_m': [round(o, 2) for o in self.offsets], 'planning_cpu_s': round(cpu, 1)}
        if sch is not None:
            p.update({'planned_makespan_s': round(sch.makespan, 1), 'one_by_one_s': round(sch.sequential_time, 1),
                      'max_moving_together': sch.concurrency(),
                      'planned_min_disc_distance_m': round(sch.min_separation, 3),
                      'assignment': {f'ID {rid} {self.reg.by_id(rid).namespace}': sch.assignment[rid]
                                     for rid in sch.order}})
        self.preview_pub.publish(String(data=json.dumps(p)))
        self.get_logger().info(f'ASSEMBLY PREVIEW {p}')

    def _confirm(self):
        moved = max((math.hypot(self.world_pose(r)[0] - self.preview['starts'][r][0],
                                self.world_pose(r)[1] - self.preview['starts'][r][1]) for r in self.robots),
                    default=0.0) if self.preview else 0.0
        if self.assembly_mode == 'sequential':
            self.t_asm_start = self.now()
            self._set_phase('ASSEMBLING', f'slot 0/{self.n_f}')
            self._set_sub('plan')
            return
        if self.preview is None or moved > 0.1:
            self.get_logger().warn('robots moved since the preview: planning again')
            self._start_preview()
            return
        self.previewing = False
        self.t_asm_start = self.now()         # assembly time counts from the operator's confirmation
        self.plan_result = ('ok', self.preview['sched'], self.preview['cpu'])
        self.asm_stats['planning_cpu_s'] = 0.0
        self.phase = 'GLOBAL_ASSEMBLY_PLANNING'
        self._global_planning()

    def _select_formation(self, number, params):
        """Validate a formation for ASSEMBLY. Only formations without side lanes can be assembled and
        driven today; the others are reported as dry-run only."""
        shape = build_formation(number, params)
        if shape.has_lanes:
            raise FormationError(f'{shape.name} is valid geometry, but only formations 0 (column) and '
                                 '3 (two teams, longitudinal) can be assembled and driven')
        offsets = [q.s for q in shape.slots]
        a = self.a
        rx, ry, ryaw = a['rendezvous']
        slots = [(rx - s * math.cos(ryaw), ry - s * math.sin(ryaw), ryaw) for s in offsets]
        try:
            validate_rendezvous(self.prior, slots, float(a['column_clearance']))
        except ValueError as ex:
            raise FormationError(f'{shape.name} does not fit at the rendezvous: {ex}') from ex
        self.formation_id, self.formation_params, self.offsets, self.slots_world = number, shape.params, offsets, slots
        return shape

    def _start_global_planning(self, keep_assignment=False):
        """Plan all robots at once (background thread: the node keeps spinning meanwhile)."""
        starts = {self.rid(r): self.world_pose(r) for r in self.robots}
        assignment = ({self.rid(r): k for r, k in self.slot_of.items()}
                      if keep_assignment and self.slot_of else None)
        self.plan_result = None
        self.plan_gen = getattr(self, 'plan_gen', 0) + 1
        gen, slots = self.plan_gen, list(self.slots_world)

        def work():
            t = time.time()
            try:
                sch = plan_assembly(self.planner, starts, slots, self.reg.leader.id, self.mp, assignment)
                out = ('ok', sch, time.time() - t)
            except Exception as ex:   # noqa: BLE001  reported, never crashes the node
                out = ('error', repr(ex), time.time() - t)
            if gen == self.plan_gen:   # a cancelled / superseded plan is dropped
                self.plan_result = out
        threading.Thread(target=work, daemon=True).start()
        for r in self.robots:
            self._cmd(r, 0.0, 0.0)
        self._set_phase('GLOBAL_ASSEMBLY_PLANNING', f'planning {len(starts)} robots (Hybrid A* + space-time reservation)')
        self._set_sub('planning')

    def _global_planning(self):
        if self.plan_result is None:
            return
        kind, res, cpu = self.plan_result
        self.asm_stats['planning_cpu_s'] += round(cpu, 1)
        if kind == 'error':
            self.asm_stats['planning_failures'] += 1
            self.get_logger().error(f'Global assembly planning failed ({cpu:.1f} s): {res}')
            if self.previewing:
                self.previewing = False
                self._set_phase('AWAITING_FORMATION', f'no feasible assembly plan: {res}')
                return
            if self.asm_stats['planning_failures'] < self.asm_cfg['max_planning_attempts']:
                self._start_global_planning(keep_assignment=False)
            else:
                self._fallback_or_fail(f'global planning failed: {res}')
            return
        sch = res
        if self.previewing:
            self.preview = {'sched': sch, 'starts': {r: self.world_pose(r) for r in self.robots}, 'cpu': cpu}
            self._publish_preview(sch, cpu)
            self._set_phase('AWAITING_CONFIRMATION', f'{FORMATIONS[self.formation_id][0]}: planned '
                            f'{sch.makespan:.0f} s, confirm with: mission_cli confirm')
            return
        self.sched = sch
        self.slot_of = {self.reg.by_id(rid).namespace: k for rid, k in sch.assignment.items()}
        self.trackers = {self.reg.by_id(rid).namespace: ScheduledTracker(sch.timed[rid], sch.delay[rid], self.mp)
                         for rid in sch.order}
        self.tau, self.t_last, self.t_exec, self.stall = 0.0, self.now(), self.now(), 0.0
        st = self.asm_stats
        st.setdefault('plans', []).append({
            'planning_cpu_s': round(cpu, 1), 'planned_makespan_s': round(sch.makespan, 1),
            'same_paths_one_by_one_s': round(sch.sequential_time, 1),
            'planned_max_concurrent': sch.concurrency(), 'planned_min_disc_distance_m': round(sch.min_separation, 3),
            'robots': {f'ID {rid}': {'namespace': self.reg.by_id(rid).namespace, 'slot': sch.assignment[rid],
                                     'path_length_m': round(path_length(sch.paths[rid]), 2) if len(sch.paths[rid]) > 1 else 0.0,
                                     'start_delay_s': round(sch.delay[rid], 1),
                                     'duration_s': round(sch.timed[rid].duration, 1)} for rid in sch.order}})
        self.get_logger().info(
            f'GLOBAL PLAN ({cpu:.1f} s CPU): makespan {sch.makespan:.1f} s (one-by-one {sch.sequential_time:.1f} s), '
            f'max {sch.concurrency()} robots moving together, planned min disc distance {sch.min_separation:.2f} m; ' +
            '; '.join(f'ID {rid}->slot {sch.assignment[rid]} delay {sch.delay[rid]:.1f}s' for rid in sch.order))
        self._set_phase('ASSEMBLY_EXECUTION', f'0/{sch.makespan:.0f} s')
        self._set_sub('run')

    # ---------------------------------------------------------------- ASSEMBLY_EXECUTION
    def _pairwise_min_disc(self, poses):
        names = [r for r in self.robots if poses.get(r) is not None]
        arr = {r: _discs(np.array([poses[r]]), self.mp) for r in names}
        best, pair = math.inf, None
        for i, a in enumerate(names):
            for b in names[i + 1:]:
                d = float(_min_disc_distance(arr[a], arr[b])[0])
                if d < best:
                    best, pair = d, (a, b)
        return best, pair

    def _assembly_execution(self):
        now = self.now()
        dt, self.t_last = max(now - self.t_last, 0.0), now
        poses = {r: self.world_pose(r) for r in self.robots}
        stale = [r for r in self.robots if not self._fresh(r, self.asm_cfg['pose_timeout'])]
        blocked = self._safety_blocked()
        sep, pair = self._pairwise_min_disc(poses)
        st = self.asm_stats
        st['min_disc_distance_observed_m'] = min(st.get('min_disc_distance_observed_m', math.inf), sep)
        too_close = sep < self.asm_cfg['runtime_min_disc_distance']
        cmds = {}
        for r in self.robots:
            if r in stale or too_close:
                cmds[r] = (0.0, 0.0)              # hold everybody: no reliable picture / unsafe
            else:
                cmds[r] = self.trackers[r].step_scheduled(poses[r], self.tau)
        for r, (v, w) in cmds.items():
            self._cmd(r, v, w)
        moving = sum(1 for v, _ in cmds.values() if abs(v) > 0.02)
        st['max_concurrent_moving'] = max(st.get('max_concurrent_moving', 0), moving)
        rate = 0.0 if (stale or blocked or too_close) else clock_rate([t.lag for t in self.trackers.values()], self.mp)
        self.tau += rate * dt
        self.stall = self.stall + dt if rate == 0.0 else 0.0
        why = ('stale pose ' + ', '.join(self.who(r) for r in stale) if stale else
               'safety stop ' + ', '.join(self.who(r) for r in blocked) if blocked else
               f'separation {sep:.2f} m {self.who(pair[0])}-{self.who(pair[1])}' if too_close else '')
        self.detail = (f'tau {self.tau:.0f}/{self.sched.makespan:.0f} s, {moving} moving'
                       + (f', HOLD: {why}' if why else ''))
        if all(t.done for t in self.trackers.values()) and self.tau >= self.sched.makespan - 0.5:
            for r in self.robots:
                self._cmd(r, 0.0, 0.0)
            st['execution_s'] = round(st.get('execution_s', 0.0) + now - self.t_exec, 1)
            self._enter_verification()
            return
        if self.stall > self.asm_cfg['stall_timeout'] or now - self.t_exec > 2.0 * self.sched.makespan + 60.0:
            self._start_assembly_recovery(why or 'execution timeout')

    # ---------------------------------------------------------------- ASSEMBLY_RECOVERY
    def _start_assembly_recovery(self, why):
        self.asm_stats['recoveries'] += 1
        self.asm_stats.setdefault('recovery_reasons', []).append(why)
        self.asm_stats['execution_s'] = round(self.asm_stats.get('execution_s', 0.0) + self.now() - self.t_exec, 1)
        self.get_logger().warn(f'ASSEMBLY RECOVERY ({self.asm_stats["recoveries"]}): {why}')
        self._set_phase('ASSEMBLY_RECOVERY', why)
        self._set_sub('stop')

    def _assembly_recovery(self):
        for r in self.robots:
            self._cmd(r, 0.0, 0.0)
        if self.now() - self.t_sub < 1.0:
            return
        if self.asm_stats['recoveries'] > self.asm_cfg['max_recoveries']:
            self._fallback_or_fail(f'{self.asm_stats["recoveries"]} assembly recoveries')
            return
        if not all(self._fresh(r) for r in self.robots):
            if self.now() - self.t_sub > 30.0:
                self._fail('robot poses unavailable during assembly recovery')
            return
        self._start_global_planning(keep_assignment=True)   # replan from where the robots stand

    def _fallback_or_fail(self, why):
        if self.asm_cfg['fallback_sequential'] and self.assembly_mode == 'simultaneous':
            self.get_logger().error(f'Simultaneous assembly abandoned ({why}): falling back to SEQUENTIAL assembly')
            self.asm_stats['fallback_to_sequential'] = why
            self.assembly_mode = 'sequential'
            self.slot_of, self.slot_k, self.replans = {}, 0, 0
            self._set_phase('ASSEMBLING', f'fallback: slot 0/{self.n_f}')
            self._set_sub('plan')
        else:
            self._fail(f'assembly failed: {why}')

    # ---------------------------------------------------------------- FORMATION_VERIFICATION
    def _enter_verification(self):
        self.fv_samples = []
        self.fv_queue, self.fv_tracker, self.fv_robot, self.fv_attempts = [], None, None, {}
        self._set_phase('FORMATION_VERIFICATION', 'waiting for all robots to stand still')
        self._set_sub('fv_settle')

    def _slot_errors(self, r):
        p, (sx, sy, syaw) = self.world_pose(r), self.slots_world[self.slot_of[r]]
        return math.hypot(p[0] - sx, p[1] - sy), abs(wrap(p[2] - syaw))

    def _column_still(self):
        """True once no robot has moved for settle_window seconds. Single samples cannot tell: positioning
        noise (sigma 2 cm, filtered) makes a standing follower's estimate jump ~1 cm from second to second. So:
        _not_still() (final commands, leader odometry) must be clear, every pose fresh, and the speed fitted
        (least squares) to each robot's estimates over the whole window must not exceed settle_speed."""
        window = float(self.a.get('settle_window', 4.0))
        limit = float(self.a.get('settle_speed', 0.008))
        now = self.now()
        moving = self._not_still() + [f'{self.who(r)} pose stale' for r in self.robots if not self._fresh(r)]
        if moving:
            self.fv_samples = []                 # the window starts again
        else:
            if not self.fv_samples or now - self.fv_samples[-1][0] >= 0.1:
                self.fv_samples.append((now, [self.world_pose(r)[:2] for r in self.robots]))
            while len(self.fv_samples) > 2 and now - self.fv_samples[1][0] >= window:
                del self.fv_samples[0]
            if now - self.fv_samples[0][0] < window:
                return False
            t = np.array([s[0] for s in self.fv_samples]) - self.fv_samples[0][0]
            xy = np.array([s[1] for s in self.fv_samples]).reshape(len(t), -1)
            speed = np.hypot(*np.polyfit(t, xy, 1)[0].reshape(-1, 2).T)
            moving = [f'{self.who(r)} {v:.3f} m/s' for r, v in zip(self.robots, speed, strict=False) if v > limit]
            if not moving:
                return True
        if now - self.t_sub > 30.0:
            self.detail = 'waiting to stand still: ' + ', '.join(moving)
            self.get_logger().warn(self.detail, throttle_duration_sec=30.0)
        return False

    def _formation_verification(self):
        tol_p, tol_y = float(self.a['position_tolerance']), float(self.a['yaw_tolerance'])
        if self.sub == 'fv_settle':
            for r in self.robots:
                self._cmd(r, 0.0, 0.0)
            if self._column_still():
                self._set_sub('fv_check')
            return
        if self.sub == 'fv_check':
            bad = [r for r in sorted(self.robots, key=lambda r: self.slot_of[r])
                   if self._slot_errors(r)[0] > tol_p or self._slot_errors(r)[1] > tol_y]
            if bad:
                self.fv_queue = bad
                self.get_logger().warn('Outside slot tolerance: ' + ', '.join(
                    f'{self.who(r)} {self._slot_errors(r)[0]:.2f} m {self._slot_errors(r)[1]:.2f} rad' for r in bad))
                self._set_phase('FORMATION_VERIFICATION', f'correcting {len(bad)} robot(s) one at a time')
                self._set_sub('fv_corr_plan')
                return
            order = sorted(self.robots, key=lambda r: self.slot_of[r])
            gaps = [math.hypot(self.world_pose(a)[0] - self.world_pose(b)[0], self.world_pose(a)[1] - self.world_pose(b)[1])
                    for a, b in zip(order, order[1:], strict=False)]
            want = [b - a for a, b in zip(self.offsets, self.offsets[1:], strict=False)]
            if any(abs(g - w) > 0.15 for g, w in zip(gaps, want, strict=False)) and not self.fv_creep:
                why = self._creep_check(self.robots)
                if why:
                    self._fail(f'spacing outside +/- 0.15 m of {[round(w, 2) for w in want]}: '
                               f'{[round(g, 2) for g in gaps]}; {why}')
                    return
                self._set_sub('fv_creep_start')
                return
            blocked = self._safety_blocked()
            if blocked:
                self.detail = 'waiting: safety stop ' + ', '.join(self.who(r) for r in blocked)
                if self.now() - self.t_sub > 15.0:
                    self._fail('active safety stop at formation verification: ' + ', '.join(self.who(r) for r in blocked))
                return
            self.asm_stats['final_spacing_m'] = [round(g, 3) for g in gaps]
            self.asm_stats['final_errors'] = {self.who(r): [round(v, 3) for v in self._slot_errors(r)] for r in order}
            self._set_sub('reseed_fv')
            return
        if self.sub == 'fv_corr_plan':
            if not self.fv_queue:
                self._enter_verification()
                return
            r = self.fv_queue[0]
            self.fv_attempts[r] = self.fv_attempts.get(r, 0) + 1
            path = None if self.fv_attempts[r] > int(self.a['max_replans']) else self._plan_for(r, self.slot_of[r])
            if path is None:
                why = self._creep_check(self.fv_queue)
                if why:
                    self._fail(f'{self.who(r)} cannot be corrected in place (no path between its neighbours); {why}')
                    return
                self.get_logger().warn(f'{self.who(r)}: no correction path between its neighbours: '
                                       'formation creep correction')
                self._set_sub('fv_creep_start')
                return
            self.asm_stats['corrections'] += 1
            self.fv_robot, self.path = r, path
            self.fv_tracker = PathTracker(path, TrackerParams(v_max=0.2))
            self._set_sub('fv_corr_drive')
            return
        if self.sub == 'fv_corr_drive':
            r = self.fv_robot
            pose = self.world_pose(r)
            close = min(math.hypot(pose[0] - o[0], pose[1] - o[1]) for o in
                        (self.world_pose(q) for q in self.robots if q != r))
            if not self._fresh(r) or close < 0.40 or abs(self.fv_tracker.cross_track) > 0.30 or \
                    self.now() - self.t_sub > float(self.a['robot_timeout']):
                self._cmd(r, 0.0, 0.0)
                self._set_sub('fv_corr_plan')
                return
            v, w = self.fv_tracker.step(pose)
            self._cmd(r, v, w)
            if self.fv_tracker.done:
                self._cmd(r, 0.0, 0.0)
                self.fv_queue.pop(0)
                self.path = None
                self._set_sub('fv_corr_plan')
            return
        if self.sub == 'fv_creep_start':
            self.fv_creep = self.fv_creep_tried = True
            self.asm_stats['creep_corrections'] = self.asm_stats.get('creep_corrections', 0) + 1
            self.asm_stats['creep_errors_before'] = {self.who(r): [round(v, 3) for v in self._slot_errors(r)]
                                                     for r in self.robots}
            self._set_phase('FORMATION_VERIFICATION', 'creep correction: formation drives slowly forward')
            self._set_sub('reseed_fv')
            return
        if self.sub == 'reseed_fv':
            # Column heading = principal axis of the estimated positions (map frame), so the
            # seeded reference matches where the robots actually stand, not the leader's own yaw.
            pts = [self.est[r][:2] for r in sorted(self.robots, key=lambda r: self.slot_of[r])]
            xs = [p[0] for p in pts]
            ys = [p[1] for p in pts]
            mx, my = sum(xs) / len(xs), sum(ys) / len(ys)
            sxx = sum((x - mx) ** 2 for x in xs)
            syy = sum((y - my) ** 2 for y in ys)
            sxy = sum((x - mx) * (y - my) for x, y in zip(xs, ys, strict=False))
            yaw = 0.5 * math.atan2(2 * sxy, sxx - syy)
            if math.cos(yaw) * (xs[0] - xs[-1]) + math.sin(yaw) * (ys[0] - ys[-1]) < 0:
                yaw = wrap(yaw + math.pi)                      # tail -> leader
            self.get_logger().info(f'Column heading {yaw:+.3f} rad (leader yaw {self.est[self.leader_ns][2]:+.3f})')
            self.reseed_pub.publish(self._pose_stamped(self.est[self.leader_ns][0], self.est[self.leader_ns][1], yaw))
            self._set_phase('FORMATION_VERIFICATION', 'formation valid; activating leader-follower control')
            self._set_sub('fv_activate')
            return
        if self.sub == 'fv_activate':
            if self.now() - self.t_sub < 1.5:   # the reseeded trajectory reaches the followers
                return
            self._activation(True)
            if self.fv_creep:
                x, y, yaw = self.world_pose(self.leader_ns)
                dist = float(self.a.get('creep_distance', 1.6))
                path = [(x + d * math.cos(yaw), y + d * math.sin(yaw), yaw, 1)
                        for d in np.arange(0.0, dist + 1e-9, 0.05)]
                self.fv_tracker = PathTracker(path, TrackerParams(v_max=float(self.a.get('creep_speed', 0.15))))
                self._set_sub('fv_creep_drive')
                return
            self._set_sub('fv_verify')
            return
        if self.sub == 'fv_creep_drive':
            # The leader only: followers track it with their formation controllers. Every command
            # still passes the robots' safety supervisors.
            if not self._fresh(self.leader_ns) or self.now() - self.t_sub > 90.0:
                self._cmd(self.leader_ns, 0.0, 0.0)
                if self.now() - self.t_sub > 90.0:
                    self._fail('creep correction did not finish within 90 s')
                return
            v, w = self.fv_tracker.step(self.world_pose(self.leader_ns))
            self._cmd(self.leader_ns, v, w)
            if self.fv_tracker.done:
                self._cmd(self.leader_ns, 0.0, 0.0)
                self._set_sub('fv_verify')
            return
        if self.sub == 'fv_verify':
            st = [self.fstate.get(f) for f in self.followers]
            ok = all(s is not None and s.status == FollowerState.STATUS_HOLDING and
                     abs(s.along_track_error) < 0.2 and abs(s.cross_track_error) < 0.15 for s in st)
            if ok and self.now() - self.t_sub > 3.0:
                self._assembly_done()
            elif self.now() - self.t_sub > (60.0 if self.fv_creep else 30.0):
                bad = {self.who(f): (s.status if s else None) for f, s in zip(self.followers, st, strict=False)}
                self._fail(f'followers did not settle into HOLDING after activation: {bad}')
            return

    def _assembly_done(self):
        duration = self.now() - self.t_asm_start
        st = self.asm_stats
        st.update({'mode': self.assembly_mode, 'seed': self.seed, 'world': self.world,
                   'total_assembly_s': round(duration, 1),
                   'safety_stop_events': len([e for e in self.safety_events if e['t'] >= self.t_asm_start]),
                   'slot_assignment': {self.who(r): k for r, k in sorted(self.slot_of.items(), key=lambda x: x[1])},
                   'sequential_slots': self.asm_log,
                   'final_follower_status': {self.who(f): {'status': int(self.fstate[f].status),
                                                           'along_error_m': round(self.fstate[f].along_track_error, 3),
                                                           'cross_error_m': round(self.fstate[f].cross_track_error, 3)}
                                             for f in self.followers}})
        if 'min_disc_distance_observed_m' in st and math.isfinite(st['min_disc_distance_observed_m']):
            st['min_disc_distance_observed_m'] = round(st['min_disc_distance_observed_m'], 3)
        gt = {}
        for r in self.robots:
            if r in self.gt:
                sx, sy, syaw = self.slots_world[self.slot_of[r]]
                g = self.gt[r]
                gt[self.who(r)] = [round(math.hypot(g[0] - sx, g[1] - sy), 3), round(abs(wrap(g[2] - syaw)), 3)]
        st['final_errors_ground_truth'] = gt
        self._write_json('assembly.json', st)
        self.get_logger().info(f'ASSEMBLY COMPLETE ({self.assembly_mode}) in {duration:.1f} s: ' +
                               ', '.join(f'{self.who(r)}->slot {k}' for r, k in sorted(self.slot_of.items(), key=lambda x: x[1])))
        if not self.explore_enabled or self.operator_flow:
            self._set_phase('READY', f'{FORMATIONS[self.formation_id][0]} assembled: 2D Goal Pose, '
                            'or exploration_cli start')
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
        lx, ly, lyaw, _ = self.est[self.leader_ns]
        mates = [(self.est[f][0], self.est[f][1]) for f in self.followers if f in self.est]
        b = self.explore_bounds

        def skip(f):
            if len(b) == 4 and not (b[0] <= f.centroid[0] <= b[2] and b[1] <= f.centroid[1] <= b[3]):
                return True
            return self.sup.is_exhausted(frontier_key(f))
        sel = select_goal(self.last_grid, (lx, ly, lyaw), mates, self.xp, blacklist, skip=skip)
        for f in sel.frontiers:
            if len(b) == 4 and f.reason == 'max attempts reached' and \
                    not (b[0] <= f.centroid[0] <= b[2] and b[1] <= f.centroid[1] <= b[3]):
                f.reason = 'outside the exploration boundary'
        return sel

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
            if not self._fresh(self.leader_ns) or self.map_msg is None:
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
                                   math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(poses, poses[1:], strict=False)), 2)}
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
        slots = {r: s for r, s in self.slot_of.items() if r != self.leader_ns}
        self.act_pub.publish(String(data=json.dumps({'active': active, 'reason': reason,
                                                     'spacing': self.spacing, 'slots': slots,
                                                     'formation_id': self.formation_id,
                                                     'offsets': {r: self.offsets[k] for r, k in slots.items()},
                                                     'ids': {r: self.rid(r) for r in slots}})))

    def _start_recovery(self, why, overrides=None):
        if self.offsets != [self.spacing * k for k in range(self.n_f + 1)]:
            self._stop('STUCK', why + '; column backup is only implemented for the evenly spaced column')
            return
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
        if self.operator_flow and words[0] in ('assemble', 'confirm', 'cancel', 'explore'):
            self._operator_command(words)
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

    def _reply(self, text, ok=True):
        self.get_logger().info(f'operator: {text}') if ok else self.get_logger().warn(f'operator: {text}')
        self.explore_pub.publish(String(data=json.dumps({'reply': text, 'accepted': ok, 'phase': self.phase})))

    def _operator_command(self, words):
        cmd, args = words[0], words[1:]
        if self.swarm_stop and not (cmd == 'explore' and args[:1] == ['status']):
            self._reply(f'{cmd} refused: the swarm is stopped ({self.swarm_stop.split("|")[0]})', False)
            return
        if cmd == 'assemble':
            if self.phase not in ('AWAITING_FORMATION', 'AWAITING_CONFIRMATION'):
                self._reply(f'assemble refused in phase {self.phase}', False)
                return
            try:
                number = int(args[0])
                params = {}
                for w in args[1:]:
                    k, _, v = w.partition('=')
                    params[k] = float(v)
                shape = self._select_formation(number, params)
            except (IndexError, ValueError, FormationError) as ex:
                self._reply(f'assemble refused: {ex}', False)
                self._set_phase('AWAITING_FORMATION', 'select a formation: mission_cli assemble <number>')
                return
            self._reply(f'formation {number} {shape.name} {shape.params} valid; planning the assembly')
            self._start_preview()
        elif cmd == 'confirm':
            if self.phase != 'AWAITING_CONFIRMATION':
                self._reply(f'confirm refused in phase {self.phase}', False)
                return
            self._reply('assembly confirmed by the operator')
            self._confirm()
        elif cmd == 'cancel':
            if self.phase == 'AWAITING_CONFIRMATION' or self.previewing:
                self.preview, self.previewing = None, False
                self._set_phase('AWAITING_FORMATION', 'cancelled: select a formation')
                self._reply('cancelled')
            else:
                self._reply(f'cancel refused in phase {self.phase}', False)
        elif cmd == 'explore':
            what = args[0] if args else 'status'
            if what == 'status':
                self._publish_exploration_status()
            elif what == 'start':
                busy = self.nav_goal_status is not None and self.nav_goal_status[1] in (
                    GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING)
                if self.phase not in ('READY', 'ARRIVED', 'COMPLETED', 'EXPLORATION_STOPPED') or busy:
                    self._reply(f'explore start refused in phase {self.phase}' + (' (goal active)' if busy else ''), False)
                    return
                if not self._formation_ok():
                    self._reply('explore start refused: formation not HOLDING on its slots', False)
                    return
                self.sup = ExplorationSupervisor(
                    max_consecutive_failures=int(self.e.get('max_consecutive_failures', 8)),
                    max_recoveries_in_row=int(self.rcfg.get('max_recoveries_in_row', 3)),
                    max_observations=int(self.e.get('max_observations_per_frontier', 2)),
                    recovery_enabled=bool(self.rcfg.get('enabled', True)))
                self.explore_log, self.recoveries, self.completion_checks = [], [], 0
                self.t_explore, self.dist_at_explore = None, None
                self.explore_enabled = True
                self._reply('exploration started from the current SLAM map')
                self._set_phase('EXPLORING', 'waiting for Nav2')
                self._set_sub('wait_nav')
            elif what == 'pause':
                if self.phase != 'EXPLORING':
                    self._reply(f'explore pause refused in phase {self.phase}', False)
                    return
                if self.goal_handle is not None:
                    self.goal_handle.cancel_goal_async()
                    self.goal_handle = None
                    self.goal = None
                self.t_paused = self.now()
                self._set_phase('EXPLORATION_PAUSED', 'paused by the operator: exploration_cli resume')
                self._set_sub('paused')
                self._reply('exploration paused')
            elif what == 'resume':
                if self.phase != 'EXPLORATION_PAUSED':
                    self._reply(f'explore resume refused in phase {self.phase}', False)
                    return
                if not self._formation_ok():
                    self._reply('explore resume refused: formation not HOLDING on its slots', False)
                    return
                if self.t_explore is not None and getattr(self, 't_paused', None) is not None:
                    self.t_explore += self.now() - self.t_paused
                self._set_phase('EXPLORING', 'resumed by the operator')
                self._set_sub('settle')
                self._reply('exploration resumed')
            elif what == 'stop':
                if self.phase not in ('EXPLORING', 'EXPLORATION_PAUSED', 'RECOVERING'):
                    self._reply(f'explore stop refused in phase {self.phase}', False)
                    return
                self._stop('EXPLORATION_STOPPED', 'stopped by the operator')
                self._reply('exploration stopped; map saved')
            else:
                self._reply(f'unknown exploration command {what!r}', False)

    def _publish_exploration_status(self):
        """Map-based exploration status. Areas come from the live SLAM map only; the prior-map coverage
        is an EVALUATION number and is never used for decisions."""
        out = {'phase': self.phase, 'detail': self.detail, 'formation': FORMATIONS[self.formation_id][0]}
        if self.map_msg is not None:
            m = self.map_msg
            d = np.asarray(m.data, dtype=np.int16)
            a = m.info.resolution ** 2
            out.update(mapped_area_m2=round(float((d >= 0).sum()) * a, 1),
                       free_area_m2=round(float(((d >= 0) & (d < 25)).sum()) * a, 1),
                       occupied_area_m2=round(float((d >= 65).sum()) * a, 1))
            b = self.explore_bounds
            if len(b) == 4:
                h, w = m.info.height, m.info.width
                rr, cc = np.mgrid[0:h, 0:w]
                X = m.info.origin.position.x + (cc + 0.5) * m.info.resolution
                Y = m.info.origin.position.y + (rr + 0.5) * m.info.resolution
                inside = (X >= b[0]) & (X <= b[2]) & (Y >= b[1]) & (Y <= b[3])
                known = inside & (d.reshape(h, w) >= 0)
                box = (b[2] - b[0]) * (b[3] - b[1])
                out.update(boundary=b, unknown_inside_boundary_m2=round(box - float(known.sum()) * a, 1))
        sel = self.last_sel
        if sel is not None:
            out.update(frontiers=len(sel.frontiers),
                       reachable_frontiers=sum(1 for f in sel.frontiers if not f.reason),
                       unreachable_frontiers=[{'centroid': [round(v, 2) for v in f.centroid], 'reason': f.reason}
                                              for f in sel.frontiers if f.reason][:20])
        out.update(goals_sent=sum(1 for x in self.explore_log if x.get('result') != 'REJECTED'),
                   goals_succeeded=sum(1 for x in self.explore_log if x.get('result') == 'SUCCEEDED'),
                   navigation_failures=sum(1 for x in self.explore_log if x.get('result') in ('ABORTED', 'CANCELED')),
                   goals_rejected_before_sending=sum(1 for x in self.explore_log if x.get('result') == 'REJECTED'),
                   failed_targets=[list(map(lambda v: round(v, 2), g)) for g in self.sup.plan_blacklist][:20],
                   completion_checks=self.completion_checks,
                   duration_s=round(self.now() - self.t_explore, 1) if self.t_explore else 0.0,
                   leader_distance_m=round(self.leader_dist - self.dist_at_explore, 2)
                   if self.dist_at_explore is not None else 0.0,
                   goal=None if self.goal is None else [round(v, 2) for v in self.goal])
        self.explore_pub.publish(String(data=json.dumps(out)))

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
    # ================================================================ universal formations
    def _on_fleet_status(self, m):
        try:
            self.fleet_robots = {n: r.get('state', '') for n, r in json.loads(m.data).get('robots', {}).items()}
            self.t_fleet = self.now()
        except (ValueError, AttributeError):
            pass

    def _update_speeds(self):
        now = self.now()
        for r in self.robots:
            e = self.est.get(r)
            if e is not None:
                h = self.pose_hist.setdefault(r, [])
                if not h or now - h[-1][0] >= 0.1:
                    h.append((now, e[0], e[1]))
                    del h[:max(0, len(h) - 31)]
                self.pose_window.add(r, now, self.world_pose(r))

    def _on_final_cmd(self, r, m):
        if abs(m.twist.linear.x) > 0.005:
            self.last_cmd_t[r] = self.now()

    def _not_still(self):
        """Robots that may be moving. Positioning noise (sigma 2 cm) makes short-window speed estimates useless,
        so: the supervisor's final command (cmd_vel_stamped) must have been zero for >= 1 s, the leader's odometry speed < 0.02 m/s,
        and (coarse) the estimated position may not have changed by more than 0.10 m within 2 s."""
        now, out = self.now(), []
        for r in self.robots:
            if now - self.last_cmd_t.get(r, -1e9) < 1.0:
                out.append(f'{self.who(r)} commanded')
                continue
            if r == self.leader_ns and abs(self.leader_v) > 0.02:
                out.append(f'{self.who(r)} odometry {self.leader_v:.2f} m/s')
                continue
            h = [q for q in self.pose_hist.get(r, []) if now - q[0] <= 2.0]
            if len(h) >= 2 and math.hypot(h[-1][1] - h[0][1], h[-1][2] - h[0][2]) > 0.10:
                out.append(f'{self.who(r)} position changed {math.hypot(h[-1][1] - h[0][1], h[-1][2] - h[0][2]):.2f} m')
        return out

    def _nav_active(self):
        return self.nav_goal_status is not None and self.nav_goal_status[1] in (
            GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING)

    def _cancel_nav(self, why):
        if self.nav_cancel.service_is_ready():
            self.nav_cancel.call_async(CancelGoal.Request())          # empty request: cancel all goals
        self.get_logger().warn(f'navigation goal cancelled: {why}')

    def _ft_refusal(self, execute):
        """Why a universal-formation request cannot start now ('' = it can)."""
        if self.ft is not None and self.phase in FT_ACTIVE:
            return f'formation request {self.ft["id"]} is still running ({self.phase})'
        if self.ft is not None and self.ft_result is None:
            return f'formation request {self.ft["id"]} is still being planned'
        if self.phase not in (FT_EXECUTE_FROM if execute else FT_PREVIEW_FROM):
            return f'not possible in mission phase {self.phase}'
        return self._ft_conditions(execute)

    def _ft_conditions(self, execute):
        """Live preconditions (poses; for execution also: swarm RUN, no navigation, all HEALTHY, all still,
        no safety stop). '' = satisfied."""
        stale = [self.who(r) for r in self.robots if not self._fresh(r)]
        if stale:
            return 'robot poses unavailable: ' + ', '.join(stale)
        if not execute:
            return ''
        if self.swarm_stop:
            return f'the swarm is stopped ({self.swarm_stop.split("|")[0]}): reset / resume first'
        if self._nav_active():
            return 'navigation is active: wait for the goal to finish or cancel it first'
        if self.t_fleet is None or self.now() - self.t_fleet > 2.0:
            return 'no fleet health status'
        bad = [f'{self.who(r)} {self.fleet_robots.get(r, "unknown")}' for r in self.robots
               if self.fleet_robots.get(r) != 'HEALTHY']
        if bad:
            return 'not every robot is HEALTHY: ' + ', '.join(bad)
        moving = self._not_still()
        if moving:
            return 'robots still moving: ' + ', '.join(moving)
        blocked = self._safety_blocked()
        if blocked:
            return 'safety stop active: ' + ', '.join(self.who(r) for r in blocked)
        return ''

    def _planner_starts(self):
        """([{robot id: start pose}], record): one start set per plan candidate. While every robot stands still each
        pose is the average of its own second of readings; otherwise (preview only) one set with the newest poses."""
        now, moving = self.now(), bool(self._not_still())
        sets = {}
        for r in self.robots:
            got = [] if moving else self.pose_window.samples(r, now, self.last_cmd_t.get(r, -1e9) + 0.5)
            sets[self.rid(r)] = split_sets(got, self.plan_candidates) if got else [[self.world_pose(r)]]
        k = min(len(s) for s in sets.values())
        starts = [{i: average_pose(s[j]) for i, s in sets.items()} for j in range(k)]
        return starts, {'poses_world': [{i: [round(v, 4) for v in p] for i, p in st.items()} for st in starts],
                        'readings': [{i: len(s[j]) for i, s in sets.items()} for j in range(k)]}

    def _on_configure(self, req, res):
        """/langrobot/mission/configure_formation: plan (PREVIEW, nothing moves) or plan + execute (EXECUTE).
        Planning runs in a background thread; results and progress go to /langrobot/formation_plan."""
        rid, execute = int(req.request_id), req.action == ConfigureFormation.Request.EXECUTE
        res.request_id = rid
        action = 'EXECUTE' if execute else 'PREVIEW'
        try:
            name, params, ahead = to_spec(req)
            shape = fcat.build(name, params, robot_count=len(self.robots))
        except fcat.FormationError as ex:
            res.accepted, res.level, res.reason = False, fcat.GEOMETRY_INVALID, str(ex)
            self._fplan_msg(rid, str(req.formation), action, 'REJECTED', fcat.GEOMETRY_INVALID, str(ex))
            return res
        shape_to_response(shape, res)
        why = 'geometry: ' + shape.problems[0][1] if shape.problems else self._ft_refusal(execute)
        if why:
            res.accepted, res.reason = False, why
            self._fplan_msg(rid, shape.type, action, 'REJECTED', shape.level, why, problems=res.problems)
            self.get_logger().warn(f'formation request {rid} ({action} {shape.type}) refused: {why}')
            return res
        if self.phase == 'AWAITING_FORMATION':          # first assembly: at the rendezvous, as configured
            leader_pose, steps = tuple(float(v) for v in self.a['rendezvous']), (0.0,)
        else:
            leader_pose = self.world_pose(self.leader_ns)
            steps = (ahead,) if ahead is not None else ffeas.AHEAD_STEPS
        starts, inputs = self._planner_starts()
        self.ft_gen += 1
        gen = self.ft_gen
        self.ft = {'id': rid, 'shape': shape, 'execute': execute, 'action': action, 'prev': (self.phase, self.detail),
                   't0': self.now(), 'w0': time.time(), 'report': None, 'interventions': 0, 'inputs': inputs}
        self.ft_result = None
        leader_id = self.reg.leader.id

        def work():
            try:
                rep_, tried = plan_candidates(shape, leader_pose, self.prior, self.planner, starts, leader_id,
                                              self.ft_mp, self.ft_fp, steps)
                alts = [] if rep_.level == fcat.ASSEMBLABLE else ffeas.suggest_alternatives(
                    shape.type, shape.params if shape.type != 'custom' else {}, rep_.anchor or leader_pose,
                    self.planner, self.prior, self.ft_fp)
                out = ('ok', rep_, tried, alts)
            except Exception as ex:   # noqa: BLE001  reported, never crashes the node
                out = ('error', repr(ex), [], [])
            if gen == self.ft_gen:
                self.ft_result = out
        threading.Thread(target=work, daemon=True).start()
        if execute:
            self._set_phase('FORMATION_PLANNING', f'{shape.type}: planning the stationary re-assembly')
        self._fplan_msg(rid, shape.type, action, 'PLANNING', shape.level, 'planning', drivable=shape.drivable)
        res.accepted, res.reason = True, f'{action} {shape.type}: planning (follow /langrobot/formation_plan)'
        self.get_logger().info(f'formation request {rid}: {action} {shape.type} {shape.params}')
        return res

    def _fplan_msg(self, rid, formation, action, state, level, reason, rep=None, problems=(), alternatives=(),
                   progress=0.0, metrics=None, drivable=False):
        m = FormationPlan()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'world'
        m.request_id, m.formation, m.action, m.state, m.level = int(rid), formation, action, state, level
        m.drivable, m.reason, m.progress = bool(drivable), reason, float(progress)
        if rep is not None and rep.world_slots:
            m.anchor_x, m.anchor_y, m.anchor_yaw = (float(v) for v in rep.anchor)
            m.anchor_ahead_m = float(rep.metrics.get('anchor_ahead_m', 0.0))
            m.slot_x = [float(q[0]) for q in rep.world_slots]
            m.slot_y = [float(q[1]) for q in rep.world_slots]
            m.slot_yaw = [float(q[2]) for q in rep.world_slots]
            m.robot_id = [int(r) for r in sorted(rep.assignment)]
            m.slot = [int(rep.assignment[r]) for r in sorted(rep.assignment)]
            problems = list(problems) or [txt for _, txt in rep.problems]
        m.problems = [str(p) for p in problems]
        m.alternatives = [str(a) for a in alternatives]
        m.metrics_json = json.dumps(metrics if metrics is not None else (rep.metrics if rep is not None else {}))
        self.fplan_pub.publish(m)

    def _ft_poll(self):
        """Pick up a finished background plan."""
        if self.ft is None or self.ft_result is None or self.ft.get('report') is not None:
            return
        kind, rep_, tried, alts = self.ft_result
        ft = self.ft
        shape = ft['shape']
        alt_txt = [f'{n} {p}' for n, p in alts]
        if kind == 'error' or rep_.level != fcat.ASSEMBLABLE:
            why = (f'planning error: {rep_}' if kind == 'error' else
                   'not assemblable here: ' + (rep_.problems[0][1] if rep_.problems else rep_.level))
            if tried:
                why += ' | tried anchors ahead: ' + ', '.join(f'{d:g} m {lvl}' for d, lvl, _ in tried)
            self._fplan_msg(ft['id'], shape.type, ft['action'], 'REJECTED', rep_.level if kind == 'ok' else '',
                            why, rep_ if kind == 'ok' else None, alternatives=alt_txt, drivable=shape.drivable)
            self.get_logger().warn(f'formation request {ft["id"]}: {why}')
            self._ft_overlay_set('REJECTED', rep_ if kind == 'ok' else None, f'REJECTED {shape.type}: {why}')
            if ft['execute']:
                self._set_phase(*ft['prev'])
            self.ft = None
            return
        ft['report'] = rep_
        rep_.metrics['planner_input'] = ft['inputs']
        rep_.metrics['schedule'] = schedule_record(rep_.schedule)
        if not ft['execute']:
            self._ft_overlay_set('PREVIEW', rep_, f'PREVIEW {shape.type} ({"drivable" if shape.drivable else "STATIC"}): '
                                 f'{rep_.metrics.get("planned_makespan_s", "?")} s planned, nothing moves')
            self._fplan_msg(ft['id'], shape.type, 'PREVIEW', 'PREVIEW_READY', rep_.level,
                            f'{shape.type} assemblable {rep_.metrics.get("anchor_ahead_m", 0):g} m ahead; nothing moved',
                            rep_, drivable=shape.drivable)
            self.ft = None
            return
        why = self._ft_conditions(True)
        if why:
            self._fplan_msg(ft['id'], shape.type, 'EXECUTE', 'REJECTED', rep_.level, f'preconditions changed: {why}',
                            rep_, drivable=shape.drivable)
            self._set_phase(*ft['prev'])
            self.ft = None
            return
        self._activation(False, 'formation transition')
        self.ft_overlay = None
        if self.t_asm_start is None:
            self.t_asm_start = self.now()
        sch = rep_.schedule
        self.sched = sch
        self.slots_world = list(rep_.world_slots)
        self.slot_of = {self.reg.by_id(rid).namespace: k for rid, k in rep_.assignment.items()}
        self.trackers = {self.reg.by_id(rid).namespace: ScheduledTracker(sch.timed[rid], sch.delay[rid], self.ft_mp)
                         for rid in sch.order}
        self.tau, self.t_last, self.t_exec, self.stall = 0.0, self.now(), self.now(), 0.0
        ft.update({'min_disc': math.inf, 't_stale': None, 'last_pub': 0.0, 'exec_t0': self.now()})
        self.get_logger().info(f'FORMATION TRANSITION {ft["id"]} -> {shape.type}: planned {sch.makespan:.1f} s, '
                               + '; '.join(f'ID {r}->slot {rep_.assignment[r]}' for r in sorted(rep_.assignment)))
        self._set_phase('TRANSITION_EXECUTION', f'{shape.type}: 0/{sch.makespan:.0f} s')
        self._fplan_msg(ft['id'], shape.type, 'EXECUTE', 'EXECUTING', rep_.level, 'executing', rep_,
                        drivable=shape.drivable)

    def _ft_planning_hold(self):
        for r in self.robots:
            self._cmd(r, 0.0, 0.0)
        if self._nav_active():
            self._cancel_nav('a formation transition is being planned')

    def _ft_freeze(self, why):
        for r in self.robots:
            self._cmd(r, 0.0, 0.0)
        ft = self.ft
        if ft is not None:
            self._fplan_msg(ft['id'], ft['shape'].type, ft['action'], 'FROZEN', ft['report'].level if ft['report'] else '',
                            why, ft['report'], progress=self.tau / max(1e-6, self.sched.makespan) if self.sched else 0.0,
                            metrics=self._ft_metrics(), drivable=ft['shape'].drivable)
        self.get_logger().error(f'FORMATION TRANSITION FROZEN: {why}')
        self._set_phase('TRANSITION_FROZEN', why)
        self.ft_gen += 1                      # a late planning result is dropped
        self.ft = None

    def _ft_metrics(self):
        ft = self.ft or {}
        rep_ = ft.get('report')
        out = dict(rep_.metrics) if rep_ is not None else {}
        if ft.get('exec_t0') is not None:
            out['executed_s'] = round(self.now() - ft['exec_t0'], 1)
        if math.isfinite(ft.get('min_disc', math.inf)):
            out['observed_min_disc_distance_m'] = round(ft['min_disc'], 3)
        out['safety_interventions'] = ft.get('interventions', 0)
        if ft.get('deviation'):
            out['max_cross_track_m'] = {self.who(r): round(v[0], 3) for r, v in ft['deviation'].items()}
            out['max_schedule_lag_m'] = {self.who(r): round(v[1], 3) for r, v in ft['deviation'].items()}
        return out

    def _transition_execution(self):
        """Execute the reservation schedule (same trackers and clock as the assembly). A fault, a separation
        violation or a persistent stop FREEZES the transition: it never continues by itself."""
        ft, now = self.ft, self.now()
        dt, self.t_last = max(now - self.t_last, 0.0), now
        poses = {r: self.world_pose(r) for r in self.robots}
        sep, pair = self._pairwise_min_disc(poses)
        ft['min_disc'] = min(ft['min_disc'], sep)
        if sep < self.asm_cfg['runtime_min_disc_distance']:
            self._ft_freeze(f'separation {sep:.2f} m between {self.who(pair[0])} and {self.who(pair[1])} '
                            f'(< {self.asm_cfg["runtime_min_disc_distance"]:.2f} m)')
            return
        faults = []
        for r in self.robots:
            st = self.safety.get(r) if self.safety_enabled else None
            if self.safety_enabled and (st is None or (self.get_clock().now() - st[1]).nanoseconds * 1e-9 > 1.0):
                faults.append(f'{self.who(r)} no safety status')
            elif st is not None and st[0].status in (SafetyStatus.STATUS_SENSOR_FAILURE, SafetyStatus.STATUS_REMOTE_STOP):
                faults.append(f'{self.who(r)} {st[0].detail or st[0].status}')
        if faults:
            self._ft_freeze('fault during the transition: ' + ', '.join(faults))
            return
        stale = [r for r in self.robots if not self._fresh(r, self.asm_cfg['pose_timeout'])]
        if stale:
            ft['t_stale'] = ft['t_stale'] or now
            if now - ft['t_stale'] > 2.0:
                self._ft_freeze('stale pose: ' + ', '.join(self.who(r) for r in stale))
                return
        else:
            ft['t_stale'] = None
        blocked = self._safety_blocked()
        if blocked and not getattr(self, '_ft_was_blocked', False):
            ft['interventions'] += 1
        self._ft_was_blocked = bool(blocked)
        cmds = {r: (0.0, 0.0) if stale else self.trackers[r].step_scheduled(poses[r], self.tau) for r in self.robots}
        for r, (v, w) in cmds.items():
            self._cmd(r, v, w)
        dev = ft.setdefault('deviation', {})       # tracking deviation (estimates): cross-track and schedule lag
        for r, t in self.trackers.items():
            c, lg = dev.get(r, (0.0, 0.0))
            dev[r] = (max(c, abs(t.cross_track)), max(lg, abs(t.lag)))
        rate = 0.0 if (stale or blocked) else clock_rate([t.lag for t in self.trackers.values()], self.ft_mp)
        self.tau += rate * dt
        self.stall = self.stall + dt if rate == 0.0 else 0.0
        if self.stall > self.asm_cfg['stall_timeout']:
            self._ft_freeze(f'no progress for {self.stall:.0f} s' + (
                ' (safety stop ' + ', '.join(self.who(r) for r in blocked) + ')' if blocked else ''))
            return
        prog = min(1.0, self.tau / max(1e-6, self.sched.makespan))
        self.detail = f'{ft["shape"].type}: tau {self.tau:.0f}/{self.sched.makespan:.0f} s' + (
            ', HOLD: safety stop ' + ', '.join(self.who(r) for r in blocked) if blocked else '')
        if now - ft['last_pub'] > 0.5:
            ft['last_pub'] = now
            self._fplan_msg(ft['id'], ft['shape'].type, 'EXECUTE', 'EXECUTING', ft['report'].level, self.detail,
                            ft['report'], progress=prog, metrics=self._ft_metrics(), drivable=ft['shape'].drivable)
        if all(t.done for t in self.trackers.values()) and self.tau >= self.sched.makespan - 0.5:
            for r in self.robots:
                self._cmd(r, 0.0, 0.0)
            ft['executed_s'] = round(now - ft['exec_t0'], 1)
            ft['snapshot'] = dict(poses)
            self._set_phase('TRANSITION_VERIFICATION', f'{ft["shape"].type}: waiting for all robots to stand still')
            self._set_sub('ft_settle')

    def _transition_verification(self):
        ft = self.ft
        if self.sub != 'ft_correct_drive':
            for r in self.robots:
                self._cmd(r, 0.0, 0.0)
        if self.sub == 'ft_correct_plan':
            self._ft_correction_poll()
            return
        if self.sub == 'ft_correct_drive':
            self._ft_correction_drive()
            return
        if self.now() - self.t_sub < 1.5:
            return
        moving = self._not_still()            # robust against the positioning noise (final commands, odometry)
        if moving:
            if self.now() - self.t_sub > 30.0:
                self._ft_freeze('robots did not come to rest within 30 s: ' + ', '.join(moving))
            return
        tol_p, tol_y = float(self.a['position_tolerance']), float(self.a['yaw_tolerance'])
        errs = {r: self._slot_errors(r) for r in self.robots}
        gt = {}
        for r in self.robots:
            if r in self.gt:
                sx, sy, syaw = self.slots_world[self.slot_of[r]]
                g = self.gt[r]
                gt[self.who(r)] = [round(math.hypot(g[0] - sx, g[1] - sy), 3), round(abs(wrap(g[2] - syaw)), 3)]
        metrics = self._ft_metrics()
        metrics.update({'slot_errors_estimate': {self.who(r): [round(e[0], 3), round(e[1], 3)] for r, e in errs.items()},
                        'slot_errors_ground_truth': gt,
                        'verification_s': round(self.now() - self.t_phase, 1)})
        shape = ft['shape']
        accepted = ft.setdefault('accepted_heading', {})
        bad = [r for r, e in errs.items() if e[0] > tol_p or (e[1] > tol_y and r not in accepted)]
        if not shape.drivable:
            bad += [r for r, e in errs.items() if r in accepted and e[1] > self.static_yaw_tol and r not in bad]
        if bad and ft.get('corrections', 0) < 2:
            self._ft_start_correction(bad, errs)
            return
        if bad:
            self.ft['report'].metrics.update(metrics)
            self._ft_freeze('outside slot tolerance after 2 correction passes: ' + ', '.join(
                f'{self.who(r)} {errs[r][0]:.2f} m {errs[r][1]:.2f} rad' for r in bad))
            return
        metrics['correction_passes'] = ft.get('corrections', 0)
        if accepted:
            gap = self._actual_footprint_gaps()
            metrics['accepted_heading_errors_rad'] = {self.who(r): round(errs[r][1], 3) for r in accepted}
            metrics['actual_footprint_gaps_m'] = gap
            if gap['pair'] < self.ft_fp.footprint_gap or gap['obstacle'] < self.ft_fp.obstacle_gap:
                self._ft_freeze(f'heading errors could not be corrected and the actual footprints are too close: {gap}')
                return
        self._write_json(f'formation_{ft["id"]}_{shape.type}.json', metrics)
        if shape.drivable:
            # Hand over to the existing, tested column verification and activation (spacing, reseed, followers).
            self.offsets = [-shape.slots[k].x for k in range(len(shape.slots))]
            self.formation_id = fcat.CATALOG[shape.type].existing_id
            self.formation_params = dict(shape.params)
            self.spacing = float(shape.params.get('spacing', self.spacing))
            self.fv_creep = False
            self._fplan_msg(ft['id'], shape.type, 'EXECUTE', 'VERIFYING', fcat.DRIVABLE,
                            'slots reached; activating leader-follower control', ft['report'], progress=1.0,
                            metrics=metrics, drivable=True)
            self.ft = None
            self._enter_verification()
            return
        self._fplan_msg(ft['id'], shape.type, 'EXECUTE', 'STATIC_HOLD', fcat.ASSEMBLABLE,
                        f'{shape.type} assembled and held (static formation, simulation only: not drivable)',
                        ft['report'], progress=1.0, metrics=metrics)
        self.get_logger().info(f'STATIC FORMATION {shape.type} held: ' + ', '.join(
            f'{self.who(r)} {errs[r][0]:.2f} m' for r in self.robots))
        self._set_phase('STATIC_HOLD', f'{shape.type} held (static: navigation refused; '
                                       'formation_cli set ... --execute to change)')
        self.ft = None

    def _ft_start_correction(self, bad, errs):
        """Correction pass (as the assembly's verification does it): only the robots outside tolerance, one at a
        time, each re-planned to its own slot with every other robot as an obstacle; the path is checked with
        complete footprints against the standing robots and the obstacles before it is driven."""
        ft = self.ft
        ft['corrections'] = ft.get('corrections', 0) + 1
        ft['corr_queue'] = sorted(bad, key=lambda r: self.slot_of[r])
        why = ', '.join(f'{self.who(r)} {errs[r][0]:.2f} m {errs[r][1]:.2f} rad' for r in bad)
        self.get_logger().warn(f'FORMATION CORRECTION pass {ft["corrections"]}: {why}')
        self._set_phase('TRANSITION_VERIFICATION', f'{ft["shape"].type}: correction pass {ft["corrections"]} ({why})')
        self._ft_corr_next()

    def _ft_corr_next(self):
        ft = self.ft
        if not ft['corr_queue']:
            self._set_sub('ft_settle')
            return
        r = ft['corr_queue'][0]
        start, slot = self.world_pose(r), self.slots_world[self.slot_of[r]]
        others = {q: self.world_pose(q) for q in self.robots if q != r}
        obstacles = [(p[0], p[1], float(self.a.get('teammate_radius', 0.42))) for p in others.values()]
        ft['corr_result'], gen = None, self.ft_gen

        def work():
            try:
                path = self.planner.plan(start, slot, obstacles)
                why = '' if path is not None else 'no path'
                if path is not None:
                    prints = [fcat.footprint(fcat.Slot(*p)) for p in others.values()]
                    for q in path[::2]:
                        me = fcat.footprint(fcat.Slot(q[0], q[1], q[2]))
                        if min(fcat.polygon_gap(me, o) for o in prints) < self.ft_fp.footprint_gap or \
                                ffeas.footprint_obstacle_gap(self.prior, q[:3]) < self.ft_fp.obstacle_gap:
                            why = f'complete-footprint check failed at ({q[0]:.2f}, {q[1]:.2f})'
                            break
                out = (path, why)
            except Exception as ex:   # noqa: BLE001
                out = (None, repr(ex))
            if gen == self.ft_gen:
                ft['corr_result'] = out
        threading.Thread(target=work, daemon=True).start()
        self._set_sub('ft_correct_plan')

    def _ft_correction_poll(self):
        ft = self.ft
        if ft.get('corr_result') is None:
            return
        path, why = ft['corr_result']
        r = ft['corr_queue'][0]
        if why:
            pe, ye = self._slot_errors(r)
            if not ft['shape'].drivable and pe <= float(self.a['position_tolerance']) and ye <= self.static_yaw_tol:
                # static formation, only the heading is off and cannot be corrected in place: accepted subject to
                # the complete-footprint check of the final poses (verification), reported as a quality metric
                ft.setdefault('accepted_heading', {})[r] = round(ye, 3)
                self.get_logger().warn(f'{self.who(r)}: heading error {ye:.2f} rad cannot be corrected in place '
                                       f'({why}); accepted for the static formation (<= {self.static_yaw_tol} rad)')
                ft['corr_queue'].pop(0)
                self._ft_corr_next()
                return
            self._ft_freeze(f'correction of {self.who(r)} not possible: {why}')
            return
        ft['corr_tracker'] = PathTracker(path, TrackerParams(v_max=0.2))
        ft['corr_t0'] = self.now()
        self._set_sub('ft_correct_drive')

    def _ft_correction_drive(self):
        ft = self.ft
        r = ft['corr_queue'][0]
        for q in self.robots:
            if q != r:
                self._cmd(q, 0.0, 0.0)
        sep, pair = self._pairwise_min_disc({q: self.world_pose(q) for q in self.robots})
        if sep < self.asm_cfg['runtime_min_disc_distance']:
            self._ft_freeze(f'separation {sep:.2f} m between {self.who(pair[0])} and {self.who(pair[1])} '
                            'during a correction')
            return
        if not self._fresh(r, self.asm_cfg['pose_timeout']) or self._safety_blocked():
            self._cmd(r, 0.0, 0.0)
            if self.now() - ft['corr_t0'] > float(self.a['robot_timeout']):
                self._ft_freeze(f'correction of {self.who(r)} did not finish')
            return
        v, w = ft['corr_tracker'].step(self.world_pose(r))
        self._cmd(r, v, w)
        if ft['corr_tracker'].done:
            self._cmd(r, 0.0, 0.0)
            ft['corr_queue'].pop(0)
            self._ft_corr_next()
        elif self.now() - ft['corr_t0'] > float(self.a['robot_timeout']):
            self._ft_freeze(f'correction of {self.who(r)} did not finish within {self.a["robot_timeout"]} s')

    def _actual_footprint_gaps(self):
        """Complete-footprint gaps of the robots' estimated final poses (pairs and obstacles)."""
        poses = {r: self.world_pose(r) for r in self.robots}
        prints = {r: fcat.footprint(fcat.Slot(*p)) for r, p in poses.items()}
        names = list(poses)
        pair = min(fcat.polygon_gap(prints[a], prints[b]) for i, a in enumerate(names) for b in names[:i])
        obs = min(ffeas.footprint_obstacle_gap(self.prior, p) for p in poses.values())
        return {'pair': round(pair, 3), 'obstacle': round(obs, 3)}

    def _static_hold(self):
        """Static formation held, or a frozen transition: nothing drives; navigation goals are cancelled."""
        if self.phase == 'TRANSITION_FROZEN':
            for r in self.robots:
                self._cmd(r, 0.0, 0.0)
        if self._nav_active():
            self._cancel_nav(f'{self.phase}: static formations are never driven')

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
        if self.goal_handle is None and self.phase in ('EXPLORING', 'EXPLORATION_PAUSED'):
            self.goal = None
        if self.phase in ('ASSEMBLING', 'RECOVERING', 'GLOBAL_ASSEMBLY_PLANNING', 'ASSEMBLY_EXECUTION',
                          'ASSEMBLY_RECOVERY', 'FORMATION_VERIFICATION'):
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
        self._publish_exploration_status()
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
        lead = self.est.get(self.leader_ns)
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
        if self.phase in ('DEPLOYMENT', 'AWAITING_FORMATION', 'AWAITING_CONFIRMATION', 'ASSEMBLING',
                          'GLOBAL_ASSEMBLY_PLANNING', 'ASSEMBLY_EXECUTION',
                          'ASSEMBLY_RECOVERY', 'FORMATION_VERIFICATION', 'TRANSITION_EXECUTION',
                          'TRANSITION_VERIFICATION', 'STATIC_HOLD', 'TRANSITION_FROZEN'):
            owner = {k: r for r, k in self.slot_of.items()}
            for k, (x, y, yaw) in enumerate(self.slots_world):
                mx, my, _ = self.to_map(x, y, yaw)
                filled = (k < self.slot_k) if self.assembly_mode == 'sequential' else (
                    k in owner and owner[k] in self.trackers and self.trackers[owner[k]].done)
                m = self._marker('assembly_slots', k, Marker.CUBE, (0.2, 1.0, 0.2) if filled else (0.8, 0.4, 1.0), 0.35)
                m.pose.position.x, m.pose.position.y, m.pose.position.z = mx, my, 0.02
                _, _, myaw = self.to_map(x, y, yaw)
                m.pose.orientation.z, m.pose.orientation.w = math.sin(myaw / 2), math.cos(myaw / 2)
                m.scale.x, m.scale.y, m.scale.z = 0.34, 0.2, 0.04
                t = self._marker('assembly_slot_label', k, Marker.TEXT_VIEW_FACING, (0.9, 0.9, 0.9))
                t.pose.position.x, t.pose.position.y, t.pose.position.z = mx, my, 0.3
                t.scale.z = 0.12
                t.text = f'slot {k}' + (f' <- ID {self.rid(owner[k])}' if k in owner else '')
                arr.markers += [m, t]
            if self.sched is not None and self.phase in ('ASSEMBLY_EXECUTION', 'ASSEMBLY_RECOVERY',
                                                         'TRANSITION_EXECUTION'):
                for rid in self.sched.order:
                    ns = self.reg.by_id(rid).namespace
                    path = self.sched.paths[rid]
                    if len(path) > 1:
                        m = self._marker('assembly_paths', rid, Marker.LINE_STRIP, self.reg.by_id(rid).color, 0.8)
                        m.scale.x = 0.03
                        for q in path[::3]:
                            mx, my, _ = self.to_map(q[0], q[1])
                            m.points.append(Point(x=mx, y=my, z=0.04))
                        arr.markers.append(m)
                    # Space-time reservation: where this robot is scheduled to be now.
                    tp = self.sched.timed[rid].sample(np.array([self.tau - self.sched.delay[rid]]))[0]
                    gx, gy, _ = self.to_map(tp[0], tp[1])
                    g = self._marker('reservation', rid, Marker.SPHERE, self.reg.by_id(rid).color, 0.35)
                    g.pose.position.x, g.pose.position.y, g.pose.position.z = gx, gy, 0.1
                    g.scale.x = g.scale.y = g.scale.z = 0.25
                    arr.markers.append(g)
                    if self.tau < self.sched.delay[rid] and ns in self.est:
                        w = self._marker('waiting', rid, Marker.TEXT_VIEW_FACING, (1.0, 0.8, 0.3))
                        w.pose.position.x, w.pose.position.y, w.pose.position.z = self.est[ns][0], self.est[ns][1], 0.75
                        w.scale.z = 0.12
                        w.text = f'ID {rid} waits {self.sched.delay[rid] - self.tau:.0f} s'
                        arr.markers.append(w)
            if self.path:
                m = self._marker('assembly_path', 0, Marker.LINE_STRIP, (0.8, 0.4, 1.0))
                m.scale.x = 0.04
                for q in self.path[::2]:
                    mx, my, _ = self.to_map(q[0], q[1])
                    m.points.append(Point(x=mx, y=my, z=0.05))
                arr.markers.append(m)
        self._draw_formation_overlay(arr)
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


    def _draw_formation_overlay(self, arr):
        """Universal formations: preview / rejected request (ghost footprints, red = slot with a problem),
        assignment lines (robot -> slot) while a transition runs, formation label."""
        ov = getattr(self, 'ft_overlay', None)
        if ov is not None and self.now() - ov['t'] < 120.0:
            for k, (x, y, yaw) in enumerate(ov['slots']):
                mx, my, myaw = self.to_map(x, y, yaw)
                bad = k in ov['bad']
                m = self._marker('formation_preview', k, Marker.CUBE, (1.0, 0.2, 0.2) if bad else (0.6, 0.6, 0.6), 0.45)
                m.pose.position.x, m.pose.position.y, m.pose.position.z = mx, my, 0.03
                m.pose.orientation.z, m.pose.orientation.w = math.sin(myaw / 2), math.cos(myaw / 2)
                m.scale.x, m.scale.y, m.scale.z = 0.34, 0.21, 0.05
                t = self._marker('formation_preview_label', k, Marker.TEXT_VIEW_FACING, (1.0, 0.3, 0.3) if bad else
                                 (0.85, 0.85, 0.85))
                t.pose.position.x, t.pose.position.y, t.pose.position.z = mx, my, 0.35
                t.scale.z = 0.12
                t.text = (f'slot {k}' + (f' <- ID {ov["owner"][k]}' if k in ov['owner'] else '') +
                          (' (problem)' if bad else ''))
                arr.markers += [m, t]
            lab = self._marker('formation_preview_title', 0, Marker.TEXT_VIEW_FACING,
                               (1.0, 0.3, 0.3) if ov['bad'] or ov['kind'] == 'REJECTED' else (0.85, 0.85, 0.85))
            fx, fy, _ = self.to_map(*ov['slots'][0])
            lab.pose.position.x, lab.pose.position.y, lab.pose.position.z = fx, fy + 1.2, 1.0
            lab.scale.z = 0.25
            lab.text = ov['label'][:80]
            arr.markers.append(lab)
        if self.phase in ('TRANSITION_EXECUTION', 'TRANSITION_VERIFICATION', 'STATIC_HOLD', 'TRANSITION_FROZEN'):
            for r, k in self.slot_of.items():
                if r not in self.est or k >= len(self.slots_world):
                    continue
                sx, sy, _ = self.to_map(*self.slots_world[k])
                m = self._marker('assignment', self.rid(r), Marker.LINE_LIST, self.reg.by_id(self.rid(r)).color, 0.6)
                m.scale.x = 0.015
                m.points = [Point(x=self.est[r][0], y=self.est[r][1], z=0.06), Point(x=sx, y=sy, z=0.06)]
                arr.markers.append(m)

    def _ft_overlay_set(self, kind, rep_, label):
        if rep_ is None or not rep_.world_slots:
            return
        self.ft_overlay = {'t': self.now(), 'kind': kind, 'slots': list(rep_.world_slots), 'label': label,
                           'bad': {k for ix, _ in rep_.problems for k in ix if isinstance(k, int)
                                   and k < len(rep_.world_slots) and len(ix) == 1},
                           'owner': {k: rid for rid, k in rep_.assignment.items()}}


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
