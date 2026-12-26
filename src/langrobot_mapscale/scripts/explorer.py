#!/usr/bin/env python3
"""Goal executor, one per robot. It does NOT choose frontiers: the central allocator does (/team/assign).

Inputs: /map (merger), TF map -> <robot>/base_footprint, this robot's assignments, this robot's Nav2
actions. No world file, no prior map, no ground truth.

BOOT (open-loop 2 m drive, no behaviour server; boot_mode scan_limited: only as far as the raw scan shows free) -> IDLE (asks for work by reporting IDLE)
-> PLAN (the Nav2 plan must stay
in known free space) -> DRIVE -> SETTLE -> IDLE, until the coordinator publishes /team/stop. Every
assignment ends with one /team/result (SUCCEEDED, ABORTED, CANCELED, REJECTED = planner refusal)."""
import json
import math
import os

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import Twist
from nav2_msgs.action import ComputePathToPose, FollowPath
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from scipy import ndimage

from langrobot_formation.frontiers import OCCUPIED, OccGrid, effective_free, path_is_safe
from arrival import NEAR_M, Arrival, run_out
from interrobot import teammate_ahead
from legs import Behind, length, split
from logic import LIDAR_IN_BASE, TURN_ROOM_M, creep_length, direction_seen, escape_direction, free_along, free_in_map, freer_side
from measure import TrainCreep
from slip import PoseTrack, SlipWatch

NUDGE_AFTER = 3      # refusals in a row, without moving, before the robot creeps
NUDGE_HELD_S = 8.0   # [s] a backward creep that has not moved after this long is given up
BLIND_BACK_M = 0.5   # [m] PROVISIONAL: longest reverse nudge without a scan behind the robot (sensor:=rgbd)
VAIN_NUDGES = 2      # creeps in a row that led to no plan: the next one goes as far as the map is free (logic.BACK_OUT_M), not NUDGE_M.
#                      n1_rgbd_w2 2026-12-23: 0.7 m ahead, 0.5 m back, ahead, back for 200 s in an aisle
NUDGE_M = 0.7        # [m] length of that creep: slam_toolbox only integrates a scan after 0.5 m of travel
STUCK_AFTER = 1      # PROVISIONAL (was 2 until run n7_rel_r7 2026-12-22: the second goal from the same place failed too,
#                      5 of 5 times): goals ABORTED in a row with the robot moving less than STUCK_MOVE_M -> nudge (it
#                      backs out when there is no room ahead). Run n7_helper1 2026-12-21: the leader nose against a
#                      pillar, RPP 'collision ahead', 4 goals ABORTED without moving, stuck 220 s (only REJECTED
#                      counted before)
STUCK_MOVE_M = 0.3   # [m] the same 'did not move' distance as the refusal streak
REPLAN_WAIT_S = 4.0  # [s] before planning again after a refused route
RELAX_WAIT_S = 2.5   # [s] the same after asking for small teammate discs: one map (1 Hz) and one costmap update (1 Hz)
RELAX_FOR_S = 8.0    # [s] how long the small discs stay
CREEP_S = 40.0       # [s] a creep is over after this, and so is waiting for the first scan
NAV_ANSWER_S = 15.0  # [s] Nav2 says whether it takes a goal within this, else the goal is given back
NEAR_MATE_M = 1.3    # [m] a goal that ends ABORTED / stalled with a teammate this close ahead was held by the separation
#                      guard (interrobot.D_SLOW 1.25): reported as BLOCKED by that teammate, so that the allocator asks
#                      it to make way instead of black-listing the frontier (n7_final_r2..r4 2026-12-21)
MISFIT_M, MISFIT_DEG = 0.30, 30.0     # a leg that ends farther from its end than this: the rest of the path does not fit, it is planned again
LOOKS_PAST_DEG = 35.0  # half the camera's view is 43 deg: turned away farther, the robot does not see what it was sent to see. With a reverse gear it
#                        turns on the spot in two or three moves, so the goal is planned once more
REPLANS = 2            # per goal
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
STATUS = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_ABORTED: 'ABORTED',
          GoalStatus.STATUS_CANCELED: 'CANCELED'}


class Explorer(Node):

    def __init__(self):
        super().__init__('mapping_explorer')
        d = self.declare_parameter
        self.ns = d('robot_name', 'robot1').value
        self.base_frame = f'{self.ns}/base_footprint'
        self.out_dir = os.path.expanduser(d('out_dir', '~/.ros/langrobot_mapscale').value)
        self.settle = float(d('settle_time', 3.0).value)
        self.arrived_s, self.rest_s = float(d('arrival_time', self.settle).value), self.settle      # [s] at a goal, and now
        self.goal_timeout = float(d('goal_timeout', 150.0).value)
        self.path_clearance = float(d('path_clearance', 0.28).value)
        # run_out (sensor:=rgbd): a straight piece behind the goal, so that a forward camera arrives with the wanted heading (arrival.py)
        self.run_out, self.arrival = bool(d('run_out', False).value), None
        self.beyond, self.last_line = [], False
        self.reverse_gear = bool(d('nav_reverse', False).value)       # the planner may drive backward (launch nav_reverse)
        self.replans, self.reached = 0, False            # of the present goal; reached: the robot was there, but looked past it
        self.legs = []                                   # what is still to be driven of the path: [(way, poses)] (legs.py)
        self.use_reservation = bool(d('use_reservation', False).value)
        self.route_retries, self.stall_s, self.stall_m = 3, 25.0, 0.15
        self.map_msg, self.started, self.stopped = None, False, ''
        self.assignment, self.my_pose, self.mates = None, None, {}
        self.located = False                 # its own SLAM places it in 'map' (/team/pose: slam)
        # map_topic: /map (default) or /map_planning (launch argument planning_map): the grid of the path check
        self.create_subscription(OccupancyGrid, str(d('map_topic', '/map').value),
                                 lambda m: setattr(self, 'map_msg', m), LATCHED)
        self.create_subscription(String, '/team/start', lambda m: setattr(self, 'started', True), LATCHED)
        self.create_subscription(String, '/team/stop', self.on_stop, LATCHED)
        self.create_subscription(String, '/team/pose', self.on_pose, 20)
        self.create_subscription(String, '/team/assign', self.on_assign, 50)
        self.create_subscription(String, '/team/route_reply', self.on_route_reply, 50)
        self.route_req_pub = self.create_publisher(String, '/team/route_request', 10)
        self.route_rel_pub = self.create_publisher(String, '/team/route_release', 10)
        self.route_id, self.route_answer, self.route_path, self.route_tries = None, None, None, 0
        self.route_log, self.progress = [], None
        self.status_pub = self.create_publisher(String, '/team/status', 50)
        self.result_pub = self.create_publisher(String, '/team/result', 50)
        # nav_map (launch argument nav_team_map): the planner keeps clear of parked teammates; if that leaves no path, plan
        # once more with small discs (team_awareness /team/nav_relax), so that the reservation names the robot in the way
        self.nav_map = bool(d('nav_map', False).value)
        self.relax_pub = self.create_publisher(String, '/team/nav_relax', 10)
        self.relaxed = None
        self.nav = ActionClient(self, FollowPath, f'/{self.ns}/follow_path')     # the goal follower: plan, then follow
        self.planner = ActionClient(self, ComputePathToPose, f'/{self.ns}/compute_path_to_pose')
        self.cmd_pub = self.create_publisher(Twist, f'/{self.ns}/cmd_vel', 10)
        self.boot_from = None
        # pose of the scan frame in base_footprint (config/sensors.yaml pose_in_base; default: the LiDAR)
        self.sensor = tuple(float(v) for v in d('sensor_in_base', list(LIDAR_IN_BASE)).value)
        # boot_mode: fixed_2m (default, the original open-loop drive) or scan_limited: the start-up drive (2 m) and
        # the nudge creep (NUDGE_M) go at most as far as the latest raw scan shows free minus a stopping margin, and
        # are skipped if that is under 0.5 m (logic.creep_length). Both still drive through the ultrasonic supervisor.
        self.boot_mode = str(d('boot_mode', 'fixed_2m').value)
        if self.boot_mode not in ('fixed_2m', 'scan_limited'):
            raise ValueError(f'boot_mode must be fixed_2m or scan_limited, not {self.boot_mode}')
        self.scan, self.creep_scan, self.creep_want, self.creeps = None, None, None, []
        # strategy sector_division start-up (owner 2026-12-20: "all move together"): boot_direction -1 = the rear
        # group backs out at t = 0; boot_follow true = robots 2-5 creep forward at t = 0 behind the robot in front.
        # Both are a closed-loop creep on the live raw scan (measure.TrainCreep) instead of the start-up drive;
        # defaults (1, false) = unchanged
        self.boot_direction = int(d('boot_direction', 1).value)
        if self.boot_direction not in (1, -1):
            raise ValueError('boot_direction must be 1 or -1')
        follow = bool(d('boot_follow', False).value)
        keep = float(d('boot_reverse_keep_clear_m', 0.0).value)       # 0 = only the creep's stopping margin
        self.reverse = TrainCreep(float(d('boot_reverse_max_m', 30.0).value),
                                  float(d('boot_reverse_timeout_s', 60.0).value),
                                  float(d('boot_reverse_hold_s', 3.0).value),
                                  direction=self.boot_direction,
                                  keep_clear_m=keep if keep > 0 else None,
                                  turn_room_m=float(d('boot_turn_room_m', TURN_ROOM_M).value)) \
            if self.boot_direction < 0 or follow else None
        self.creep_stop = None          # (frame dict, stop u) from /team/division creep_stop_u (boot_follow only)
        if follow:
            self.create_subscription(String, '/team/division', self.on_division, LATCHED)
        if self.boot_mode == 'scan_limited' or self.reverse is not None:
            self.create_subscription(LaserScan, f'/{self.ns}/scan', lambda s: setattr(self, 'scan', s),
                                     qos_profile_sensor_data)
            # for the slip check: a teammate that drives in front of a camera fills most of the picture and moves by itself. n7_rgbd_wedge_w4
            # (2026-12-23): "wheels slipping" with a position that was right to 0.12 m, 43 s lost; this is a possible cause, not a proven one
            self.create_subscription(LaserScan, f'/{self.ns}/scan_filtered', self.on_scan_alone,
                                     qos_profile_sensor_data)
        self.refusals, self.refusal_from, self.nudges, self.nudge_dir = 0, None, [], 1
        self.drive_from, self.stuck_aborts, self.stuck_nudges = None, 0, 0
        self.vain, self.far_nudge = 0, None        # creeps since the last plan; length of a long one
        self.slip, self.slips, self.scans_alone, self.track = SlipWatch(self.sensor), [], [], PoseTrack()
        self.state, self.since = 'WAIT', 0.0
        self.goal = self.future = self.goal_handle = self.grid = self.entry = self.clearance = self.free_like = None
        self.goals, self.boot_attempts, self.boot_result, self.sent = [], 0, '', 0.0
        self.create_timer(0.5, self.tick)
        self.create_timer(0.1, self.boot_tick)      # the open-loop drive needs a steady command rate

    def on_pose(self, msg):
        d = json.loads(msg.data)
        if d['robot'] == self.ns:
            self.my_pose, self.located = (d['x'], d['y'], d['yaw']), bool(d.get('slam', True))
            self.track.add(float(d.get('t', self.now())), self.my_pose)
            self.watch_arrival()
        else:
            self.mates[d['robot']] = (d['x'], d['y'])

    # ------------------------------------------------------------ assignments
    def on_assign(self, msg):
        d = json.loads(msg.data)
        if d['robot'] != self.ns:
            return
        if 'cancel' in d:                        # lease expired at the allocator
            if self.assignment and self.assignment['id'] == d['cancel']:
                if self.state in ('DRIVE', 'PLAN'):
                    self.let_go()
                self.release_route('cancel')
                self.route_tries, self.route_answer = 0, None
                self.assignment = self.goal = self.goal_handle = self.future = self.entry = None
                if self.state == 'NUDGE':
                    self.cmd_pub.publish(Twist())
                    self.boot_from, self.nudge_dir = None, 1
                self.set('SETTLE')
            return
        if self.state == 'IDLE' and self.assignment is None:
            self.assignment = d
        else:                                    # the allocator saw an out-of-date status: give the claim back at once
            self.result_pub.publish(String(data=json.dumps(
                {'robot': self.ns, 'id': d['id'], 'result': 'DECLINED', 'reason': f'robot was {self.state}'})))

    def let_go(self):
        """Nav2 shall not work on the present goal any more, also when it has not said yet whether it takes it: it would accept it later and drive
        the whole path, with nobody watching and the corridor already given back."""
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        elif self.future is not None:
            self.future.add_done_callback(lambda f: f.result().cancel_goal_async() if f.result().accepted else None)

    def send_result(self, result, reason='', **more):
        a = self.assignment
        if a:
            self.result_pub.publish(String(data=json.dumps(
                {'robot': self.ns, 'id': a['id'], 'result': result, 'reason': reason, **more})))

    def release_route(self, reason):
        if self.route_id is not None:
            self.route_rel_pub.publish(String(data=json.dumps({'robot': self.ns, 'id': self.route_id,
                                                               'reason': reason})))
            self.route_id = None

    def finish(self, state):
        self.release_route(state if state != 'SETTLE' else 'done')
        self.route_tries, self.route_answer, self.relaxed = 0, None, None
        self.replans, self.reached = 0, False
        self.assignment = self.goal = self.goal_handle = self.future = self.entry = None
        self.set(state)

    # ------------------------------------------------------------ helpers
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def set(self, state):
        self.state, self.since = state, self.now()

    def pose(self):
        """This robot's pose in 'map', from the /team/pose message that team_awareness publishes at 5 Hz from
        TF. (A TF listener per explorer deserialised the whole TF stream of the team in Python: with seven
        robots that was most of the CPU of these nodes.) None until the first message."""
        return self.my_pose

    def stamped(self, x, y, yaw):
        p = PoseStamped()
        p.header.frame_id, p.header.stamp = 'map', self.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = float(x), float(y)
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return p

    def ready(self):
        """n7_ware_v2 (2026-12-25): the slam_toolbox of robot4 never took in a scan. The map here is the team's and the pose came from the odometry, so
        the robot called itself ready, and Nav2, which needs map -> odom, refused all its 22 goals. Ready is who has a scan and is placed by its own SLAM."""
        scan = self.scan is not None or self.boot_mode != 'scan_limited'
        return scan and self.map_msg is not None and self.located and self.pose() is not None and all(
            c.server_is_ready() for c in (self.nav, self.planner))

    def report(self):
        self.status_pub.publish(String(data=json.dumps({
            'robot': self.ns, 'ready': self.state != 'WAIT' or self.ready(), 'state': self.state,
            'assignment': None if self.assignment is None else self.assignment['id'],
            'driving': self.state in ('BOOT', 'NUDGE', 'PLAN', 'RESERVE', 'REPLAN_WAIT', 'DRIVE'),
            'succeeded': sum(g['result'] == 'SUCCEEDED' for g in self.goals)})))

    # ------------------------------------------------------------ main loop
    def tick(self):
        if self.stopped:
            return
        self.report()
        now = self.now()
        if self.state == 'WAIT':
            if self.started and self.ready():
                self.set('BOOT')
        elif self.state == 'SETTLE' and now - self.since >= self.rest_s:
            self.rest_s = self.settle
            self.set('IDLE')
            self.report()                # the allocator need not wait 0.5 s to hear it
        elif self.state in ('IDLE', 'PLAN', 'RESERVE'):
            self.step_ready(now)
        elif self.state == 'REPLAN_WAIT' and now - self.since >= (RELAX_WAIT_S if self.relaxed else REPLAN_WAIT_S):
            self.step_start()
        elif self.state == 'DRIVE':
            self.step_drive(now)

    def step_ready(self, now):
        """The steps in which a robot stands and waits for an answer. Every 0.1 s (boot_tick): looked at every 0.5 s, as before 2026-12-25, they took 1.5 s
        of standing at every goal."""
        if self.state == 'IDLE' and self.assignment is not None:
            if self.assignment.get('kind') == 'nudge':     # the allocator found no goal for this robot: see NUDGE_AFTER
                self.set('NUDGE')
            else:
                self.step_start()
        elif self.state == 'PLAN':
            self.step_plan(now)
        elif self.state == 'RESERVE':
            self.step_reserve(now)

    def boot_tick(self):
        if self.state in ('IDLE', 'PLAN', 'RESERVE') and not self.stopped:
            self.step_ready(self.now())
        elif self.state == 'BOOT' and self.reverse is not None and not self.stopped:
            self.step_reverse(self.now())
        elif self.state in ('BOOT', 'NUDGE') and not self.stopped:
            self.step_creep(self.now())

    def on_division(self, msg):
        d = json.loads(msg.data)
        stop = (d.get('creep_stop_u') or {}).get(self.ns)
        frame = d.get('start_frame') or d.get('frame')      # the stop is a u along the start heading, whatever the division's direction
        self.creep_stop = (frame, stop) if stop is not None and frame else None

    def stop_left(self, pose):
        """Distance still to go to this robot's creep stop along the formation axis, or None."""
        if self.creep_stop is None:
            return None
        fr, stop = self.creep_stop
        h = fr['heading_rad']
        u = (pose[0] - fr['x0']) * math.cos(h) + (pose[1] - fr['y0']) * math.sin(h)
        return stop - u

    def free_without_mates(self):
        """[m] straight ahead to the next thing that is no teammate; inf when there is none or no scan without teammates yet."""
        if not self.scans_alone:
            return math.inf
        s = self.scans_alone[-1][1]
        # where a teammate was cut out the scan says nothing: not free, but no wall either (free_along would call it 0)
        return free_along(np.nan_to_num(np.asarray(s.ranges, float), nan=math.inf), s.angle_min, s.angle_increment, lidar=self.sensor, range_min=s.range_min)

    def step_reverse(self, now):
        """Train start (boot_direction -1 or boot_follow): measure.TrainCreep on the live raw scan; cmd_vel goes
        through the normal safety chain. Ends in SETTLE like the forward start-up drive."""
        pose, s = self.pose(), self.scan
        if pose is None or s is None:
            return
        if self.boot_from is None:
            self.boot_from = pose
            self.boot_attempts += 1
        moved = math.hypot(pose[0] - self.boot_from[0], pose[1] - self.boot_from[1])
        free = free_along(s.ranges, s.angle_min, s.angle_increment, self.reverse.direction, lidar=self.sensor,
                          range_min=s.range_min)
        v = self.reverse.step(now, moved, free, self.stop_left(pose), self.free_without_mates()) if self.reverse.direction > 0 else \
            self.reverse.step(now, moved, free)
        if v is None:
            self.cmd_pub.publish(Twist())
            name = 'REVERSE' if self.reverse.direction < 0 else 'FOLLOW'
            self.boot_result = f'{name}_{self.reverse.why.upper()}'
            self.creeps.append({'t': round(now, 1), 'state': 'BOOT', 'direction': self.reverse.direction,
                                'moved_m': round(moved, 2), 'why': self.reverse.why})
            self.get_logger().info(f'{name.lower()} start {self.reverse.why}, {moved:.2f} m')
            self.boot_from = None
            self.set('SETTLE')
            return
        cmd = Twist()
        cmd.linear.x = v
        self.cmd_pub.publish(cmd)

    def step_creep(self, now):
        """Drive straight at 0.15 m/s (through the safety supervisor): 2 m at start-up (as the Nav2
        DriveOnHeading did), or NUDGE_M after a streak of refusals (see reject)."""
        pose = self.pose()
        if pose is None:
            return
        if self.boot_from is None:
            self.creep_scan = self.scan      # scan_limited: every decision of this creep uses this first scan
            # the allocator may ask for a direction (away from the teammate it blocks)
            if self.state == 'NUDGE' and self.assignment is not None and self.assignment.get('direction') == -1:
                self.nudge_dir = -1
            if self.state == 'NUDGE' and self.assignment is not None and self.assignment.get('far') and self.clearance is not None and self.nudge_dir < 0:
                back = free_in_map(self.clearance, self.grid.res, (self.grid.ox, self.grid.oy), pose, -1, self.path_clearance)
                self.far_nudge = back if back > NUDGE_M else None
            want = self.creep_limit(2.0 if self.state == 'BOOT' else self.far_nudge or NUDGE_M, self.nudge_dir, now)
            if want is None:    # scan_limited and no scan yet
                if now - self.since > CREEP_S:
                    self.end_creep('NO_SCAN', 0.0)     # else it would "drive" for ever, and the mission never end
                return
            if self.state == 'NUDGE' and want == 0.0 and self.nudge_dir > 0:
                # scan_limited: no room ahead. As a blocked forward creep does, back out instead: the rear part of
                # the same first scan, the same margin and 0.5 m skip rule; the drive goes through the ultrasonic
                # supervisor like every creep (cmd_vel)
                back = self.creep_limit(NUDGE_M, -1, now)
                if back:
                    self.nudge_dir, want = -1, back
            self.creep_want = want
            self.boot_from = pose
            self.boot_attempts += self.state == 'BOOT'
        want = self.creep_want
        moved = math.hypot(pose[0] - self.boot_from[0], pose[1] - self.boot_from[1])
        if self.state == 'NUDGE' and self.nudge_dir > 0 and want > 0 and moved < 0.05 and now - self.since > 8.0:
            # wedged: the safety supervisor holds the robot 0.11 m from an obstacle and the planner has no
            # path from inside the inflated zone. Back out instead (the base has rear ultrasonic sensors).
            back = self.creep_limit(NUDGE_M, -1, now)
            self.nudge_dir, self.boot_from = -1, pose
            self.creep_want = NUDGE_M if back is None else back
            self.since = now
            self.get_logger().info(f'nudge forward blocked: backing out {self.creep_want:.2f} m')
            return
        # a creep that does not move at all (held by the guard or the supervisor) is over after NUDGE_HELD_S
        held = self.state == 'NUDGE' and self.nudge_dir < 0 and moved < 0.05 and now - self.since > NUDGE_HELD_S
        if moved >= want or held or now - self.since > CREEP_S:
            self.end_creep('SKIPPED' if want <= 0 else 'SUCCEEDED' if moved >= want else 'TIMEOUT', moved)
            return
        cmd = Twist()
        cmd.linear.x = 0.15 * (self.nudge_dir if self.state == 'NUDGE' else 1)
        self.cmd_pub.publish(cmd)

    def end_creep(self, result, moved):
        self.cmd_pub.publish(Twist())
        if self.state == 'BOOT':
            self.boot_result = result
        else:
            self.nudges.append({'t': round(self.now(), 1), 'moved_m': round(moved, 2), 'result': result, 'reversed': self.nudge_dir < 0})
        self.get_logger().info(f'{self.state.lower()} drive {result}, {moved:.2f} m')
        self.boot_from, self.nudge_dir, self.far_nudge = None, 1, None
        if self.assignment is not None and self.assignment.get('kind') == 'nudge':
            self.send_result('SUCCEEDED' if moved >= 0.3 else 'REJECTED', f'nudge {moved:.2f} m')
            self.assignment = None
        self.set('SETTLE')

    def creep_limit(self, want, direction, now):
        """Length of a start-up / nudge drive: want (fixed_2m), or with scan_limited the free length the latest raw
        scan shows in the direction of travel (0.0 = skip; None = no scan yet). Each decision is recorded."""
        if self.boot_mode != 'scan_limited':
            return want
        s = self.creep_scan
        if s is None:
            return None
        free = free_along(s.ranges, s.angle_min, s.angle_increment, direction, lidar=self.sensor, range_min=s.range_min)
        length = creep_length(want, free)
        if direction < 0 and self.state == 'NUDGE' and not direction_seen(math.pi - self.sensor[2], s.ranges,
                                                                          s.angle_min, s.angle_increment):
            # a forward camera never sees behind: a wedged robot may still back out BLIND_BACK_M, guarded by the rear
            # ultrasonic sensors only (the supervisor refuses reverse unless all five are healthy)
            # far_nudge: this way is free in the map and was chosen for it; not the other way when the creep ahead is blocked
            length = min(want, self.far_nudge if self.far_nudge and self.nudge_dir < 0 else BLIND_BACK_M)
        self.creeps.append({'t': round(now, 1), 'state': self.state, 'direction': direction, 'want_m': want,
                            'free_m': round(free, 2) if math.isfinite(free) else None, 'drive_m': round(length, 2)})
        self.get_logger().info(f'{self.state.lower()} scan_limited: free {free:.2f} m, drive {length:.2f} m')
        return length

    def step_start(self):
        """Take the assigned goal: check it against this robot's own copy of the map, then ask Nav2 for a plan."""
        m = self.map_msg
        self.grid = OccGrid.from_msg_data(m.data, m.info.width, m.info.height, m.info.resolution,
                                          m.info.origin.position.x, m.info.origin.position.y, 25, 65)
        self.free_like, _ = effective_free(self.grid)
        self.clearance = ndimage.distance_transform_edt(self.free_like) * self.grid.res
        self.goal = tuple(self.assignment['goal'])
        self.entry = {'id': self.assignment['id'], 'goal_map': [round(v, 2) for v in self.goal],
                      'centroid': self.assignment['centroid'], 'gain_m2': self.assignment['gain_m2'],
                      't_start': round(self.now(), 1)}
        req = ComputePathToPose.Goal()
        req.goal, req.planner_id, req.use_start = self.stamped(*self.goal), 'GridBased', False
        self.goal_handle, self.future = None, self.planner.send_goal_async(req)
        self.set('PLAN')

    def step_plan(self, now):
        if not self.future.done():
            if now - self.since > NAV_ANSWER_S:
                self.let_go()
                self.reject('planner timeout')
            return
        answer = self.future.result()
        if self.goal_handle is None:
            if not answer.accepted:
                self.reject('planner rejected the request')
                return
            self.goal_handle, self.future = answer, answer.get_result_async()
            return
        full = [(p.pose.position.x, p.pose.position.y, 2 * math.atan2(p.pose.orientation.z, p.pose.orientation.w)) for p in answer.result.path.poses]
        poses = [p[:2] for p in full]
        if answer.status != GoalStatus.STATUS_SUCCEEDED or len(poses) < 2:
            if self.relax(now):
                return
            self.reject('no Nav2 path')
            return
        ok, bad = path_is_safe(self.grid, self.clearance, poses, self.path_clearance, free_like=self.free_like)
        if not ok:
            self.reject(f'path too narrow or through unknown at ({bad[0]:.2f}, {bad[1]:.2f})')
            return
        way_m, most = length(full), self.assignment.get('way_max')
        if most is not None and way_m > most:       # the allocator counts on its own map, without the turning circle: only this plan is what will be driven
            why = f'way {way_m:.1f} m, worth it up to {most:.1f} m'
            self.record('DECLINED', why)
            self.send_result('DECLINED', why, way_m=round(way_m, 1))
            self.refusals = 0
            self.finish('IDLE')
            return
        self.path_msg = answer.result.path
        self.legs = split(full)
        way = self.legs[-1][0]
        beyond = run_out(self.goal, self.usable, self.mates.values(), way=way) if self.run_out else []
        self.last_line = bool(beyond)
        if len(self.legs) == 1:
            self.path_msg.poses.extend(self.stamped(*q, self.goal[2]) for q in beyond)
        self.beyond = beyond
        if self.use_reservation:
            # up to the goal, without the run-out: the robot stops at the goal (226 recorded arrivals: at most 0.09 m past it), and the reservation takes the
            # last point for the place where it will stand. n7_ware2 2026-12-25: with the run-out robot1 was sent past a place 0.6 m from the real one

            self.route_id = self.assignment['id']
            self.route_answer = None
            self.route_req_pub.publish(String(data=json.dumps(
                {'robot': self.ns, 'id': self.route_id, 'path': [[round(a, 2), round(b, 2)] for a, b in poses],
                 'relaxed': self.relaxed == self.assignment['id']})))
            self.set('RESERVE')
            return
        self.begin_drive()

    def relax(self, now):
        """Plan the present goal once more with small teammate discs and the smaller distance to parked robots (0.75 m, the
        value before 2026-12-22; the guard's 0.65 m is unchanged). False: already done, or no nav_map."""
        if not self.nav_map or self.relaxed == self.assignment['id'] or not self.mates:
            return False
        self.relaxed = self.assignment['id']
        self.relax_pub.publish(String(data=json.dumps({'robot': self.ns, 'until': now + RELAX_FOR_S})))
        self.goal_handle = self.future = None
        self.set('REPLAN_WAIT')
        return True

    def begin_drive(self):
        self.vain = 0
        self.drive_from = self.pose()
        self.slip.reset()
        if len(self.legs) > 1:
            self.entry['legs'] = [[way, round(length(leg), 2)] for way, leg in self.legs]
        self.drive_leg(self.path_msg if len(self.legs) == 1 else None)
        self.set('DRIVE')

    def drive_leg(self, whole=None):
        """Send the next leg to the path follower (whole: the planner's own message, when the path is one leg)."""
        way, leg = self.legs.pop(0)
        last = not self.legs
        goal = FollowPath.Goal()
        if whole is None:
            whole = Path()
            whole.header.frame_id, whole.header.stamp = 'map', self.get_clock().now().to_msg()
            whole.poses = [self.stamped(*p) for p in leg] + ([self.stamped(*q, self.goal[2]) for q in self.beyond] if last else [])
        goal.path, goal.controller_id, goal.goal_checker_id = whole, 'FollowPath', 'general_goal_checker'
        self.arrival = Arrival(self.goal if last else leg[-1], [p[:2] for p in leg], self.last_line if last else True, way)
        self.behind = None
        if way < 0:
            wall = ndimage.distance_transform_edt(self.grid.state != OCCUPIED) * self.grid.res
            self.behind = Behind(self.clearance, self.grid.res, (self.grid.ox, self.grid.oy), wall)
        self.goal_handle, self.future, self.sent = None, self.nav.send_goal_async(goal), self.now()
        self.progress = None

    def on_route_reply(self, msg):
        d = json.loads(msg.data)
        if d['robot'] == self.ns and d['id'] == self.route_id:
            self.route_answer = d

    def step_reserve(self, now):
        """Wait for the corridor. Denied: wait, plan again (the teammate has moved on or the plan changes) up to
        route_retries times, then give the goal back as BLOCKED (a result, not a fault)."""
        a = self.route_answer
        if a is None and now - self.since < 6.0:
            return
        if a is not None and a['granted']:
            self.route_log.append({'t': round(now, 1), 'id': self.route_id, 'granted': True, 'tries': self.route_tries})
            self.begin_drive()
            return
        why = 'no reply' if a is None else f"{a['kind']} conflict with {a['with']} at {a['at']} (dt {a['dt']} s)"
        self.route_log.append({'t': round(now, 1), 'id': self.route_id, 'granted': False, 'why': why})
        self.release_route('denied')
        self.route_tries += 1
        parked = a is not None and a['kind'] == 'parked'    # waiting does not move a parked robot: the allocator does
        if parked and self.relax(now):
            return
        if self.route_tries < self.route_retries and not parked:
            self.set('REPLAN_WAIT')
            return
        if self.there_already(why):
            return
        self.record('BLOCKED', why)
        self.send_result('BLOCKED', why)
        self.refusals = 0
        self.finish('IDLE')              # it has not moved: SLAM has nothing to settle

    def step_drive(self, now):
        if self.goal_handle is None:
            if not self.future.done():
                if now - self.sent > NAV_ANSWER_S:
                    self.let_go()
                    self.reject('no answer from FollowPath')
                return
            answer = self.future.result()
            if not answer.accepted:
                self.reject('FollowPath rejected')
                return
            self.goal_handle, self.future = answer, answer.get_result_async()
        elif self.future.done():
            self.note_leg_end()
            result, why = STATUS.get(self.future.result().status, 'UNKNOWN'), ''
            arrived = self.entry.get('arrived')
            if arrived in ('line', 'passed'):               # stopped by watch_arrival, or the follower was done in the same moment
                result = 'SUCCEEDED'
            elif arrived == 'close_behind':                 # good enough when another leg follows or the goal is near; else it plans again
                result = 'SUCCEEDED' if self.legs or self.fits(NEAR_M, 180.0) else 'ABORTED'
            elif arrived:
                result, why = 'ABORTED', 'circling: driven much farther than the path is long'
            if result == 'SUCCEEDED' and self.legs and not any(self.entry.get(k) for k in ('slipping', 'timeout', 'stalled')):
                self.entry.pop('arrived', None)             # here the path turns back on itself: on with the next leg
                if self.fits(MISFIT_M, MISFIT_DEG) or self.replans >= REPLANS:
                    self.drive_leg()
                else:
                    self.again()
                return
            if result == 'SUCCEEDED' and self.reverse_gear and self.replans < 1 and not self.fits(math.inf, LOOKS_PAST_DEG):
                self.reached = True
                self.again()
                return
            if result == 'ABORTED' and not why and self.entry.get('legs') and self.replans < REPLANS and not self.entry.get('slipping') \
                    and teammate_ahead(self.pose(), self.mates, NEAR_MATE_M) is None:
                self.again()                                # stuck in a path that changes its direction: it does not fit from here
                return
            if self.reached and not self.entry.get('slipping'):
                result, why = 'SUCCEEDED', why and f'looks past it; second try: {why}'
            if result == 'SUCCEEDED' and self.pose() is not None:
                self.entry['looks_past_deg'] = round(self.arrival.turned_deg(self.pose()), 1)
            if self.entry.get('slipping'):
                why = 'wheels slipping: the scan does not follow the position'
                self.record('ABORTED', why)
                self.send_result('ABORTED', why)
                self.refusals, self.nudge_dir = 0, -1       # it drove against something: back out
                self.finish('NUDGE')
                return
            mate = teammate_ahead(self.pose(), self.mates, NEAR_MATE_M) \
                if result == 'ABORTED' or (result == 'CANCELED' and self.entry.get('stalled')) else None
            if mate is None:
                self.record(result, why)
                self.send_result(result, why)
            else:
                name, (mx, my) = mate
                why = f'parked conflict with {name} at [{mx:.2f}, {my:.2f}] (held next to it)'
                self.record('BLOCKED', why)
                self.send_result('BLOCKED', why)
            self.refusals = 0
            pose = self.pose()
            moved = (math.hypot(pose[0] - self.drive_from[0], pose[1] - self.drive_from[1])
                     if pose is not None and self.drive_from is not None else None)
            if result == 'ABORTED' and moved is not None and moved < STUCK_MOVE_M:
                self.stuck_aborts += 1
            else:
                self.stuck_aborts = 0
            if self.stuck_aborts >= STUCK_AFTER:
                self.stuck_aborts = 0
                self.stuck_nudges += 1
                self.get_logger().info(f'{STUCK_AFTER} goal(s) aborted without moving: nudge (backs out if blocked)')
                self.finish('NUDGE')
                return
            self.rest_s = self.arrived_s                   # what it sees from here is left out of the next goals until the map shows it (allocator.py fresh)
            self.finish('SETTLE')
        elif not self.entry.get('slipping') and self.slipping(now):
            self.entry['slipping'] = True
            self.goal_handle.cancel_goal_async()
        elif now - self.since > self.goal_timeout and not self.entry.get('timeout'):
            self.entry['timeout'] = True
            self.goal_handle.cancel_goal_async()
        elif self.use_reservation and not self.entry.get('stalled'):
            # route blocked in practice (a teammate in the way): no progress for stall_s -> give the goal back
            pose = self.pose()
            if pose is not None:
                if self.progress is None or math.hypot(pose[0] - self.progress[1], pose[1] - self.progress[2]) > self.stall_m:
                    self.progress = (now, pose[0], pose[1])
                elif now - self.progress[0] > self.stall_s:
                    self.entry['stalled'] = True
                    self.goal_handle.cancel_goal_async()

    def note_leg_end(self):
        """For the evaluation: where the robot stopped, seen from the end of the leg: [m ahead of it, m to its left, deg turned further left, why]."""
        pose, (gx, gy, yaw) = self.pose(), self.arrival.goal
        if pose is not None and self.entry is not None:
            dx, dy = pose[0] - gx, pose[1] - gy
            self.entry.setdefault('leg_ends', []).append([round(dx * math.cos(yaw) + dy * math.sin(yaw), 2), round(dy * math.cos(yaw) - dx * math.sin(yaw), 2),
                                                          round(self.arrival.turned_deg(pose), 1), self.entry.get('arrived', '')])

    def fits(self, far, turned) -> bool:
        """The robot stands where the leg just driven should end: at most `far` [m] away and `turned` [deg] off."""
        pose = self.pose()
        return pose is None or math.dist(pose[:2], self.arrival.goal[:2]) <= far and abs(self.arrival.turned_deg(pose)) <= turned

    def again(self):
        """Plan the present goal again from here."""
        self.replans += 1
        self.release_route('replan')
        self.get_logger().info(f'goal {self.assignment["id"]}: planned again from here')
        self.step_start()
        self.entry['replans'] = self.replans

    def there_already(self, why) -> bool:
        """The second try failed, but the robot had been at the goal: that counts."""
        if not self.reached:
            return False
        self.record('SUCCEEDED', f'looks past it; second try: {why}')
        self.send_result('SUCCEEDED', why)
        self.refusals = 0
        self.finish('IDLE')
        return True

    def usable(self, x, y):
        """Known free with the clearance of a path: a run-out may go here."""
        return path_is_safe(self.grid, self.clearance, [(x, y)], self.path_clearance, 0.0, self.free_like)[0]

    def watch_arrival(self):
        """At every own pose (5 Hz): stop the follower at the finish line, or when it only circles around the goal."""
        if self.state != 'DRIVE' or self.goal_handle is None or self.arrival is None or 'arrived' in self.entry:
            return
        how = self.arrival.step(self.my_pose)
        if self.behind is not None and self.behind.step(self.my_pose):
            how = how or 'close_behind'
        if how:
            self.entry['arrived'] = how
            self.goal_handle.cancel_goal_async()

    def on_scan_alone(self, scan):
        self.scans_alone = [*self.scans_alone[-4:], (scan.header.stamp.sec + scan.header.stamp.nanosec * 1e-9, scan)]

    def slipping(self, now):
        """The wheels turn but the scan stays: the position is getting wrong (slip.py). Needs the scan without teammates (boot_mode scan_limited)."""
        # the newest scan whose moment lies between two known positions (slip.PoseTrack)
        t, s, pose = next(((t, s, p) for t, s in reversed(self.scans_alone) if (p := self.track.at(t)) is not None), (0.0, None, None))
        if s is None or not self.slip.step(t, pose, s.ranges, s.angle_min, s.angle_increment):
            return False
        self.slips.append({'t': round(now, 1), 'pose': [round(v, 2) for v in pose], 'mismatch_m': round(self.slip.last, 2)})
        self.get_logger().warning(f'wheels slipping at ({pose[0]:.2f}, {pose[1]:.2f}): scan and position disagree by '
                                  f'{self.slip.last:.2f} m; goal stopped, backing out. The position may be wrong from here on')
        return True

    def reject(self, why):
        """A planner refusal is a result, not a fault: it is reported and the allocator offers something else.

        Deadlock guard (bug fix, same in every configuration): slam_toolbox integrates a scan only after the
        robot has travelled 0.5 m, so a robot that stands still keeps the map it has, and the path check
        refuses goals through the unmapped holes of that map. After NUDGE_AFTER refusals in a row without
        moving, the robot creeps NUDGE_M forward so that SLAM gets a new scan."""
        if self.there_already(why):
            return
        self.record('REJECTED', why)
        self.send_result('REJECTED', why)
        pose = self.pose()
        if self.refusals == 0:
            self.refusal_from = pose
        self.refusals += 1
        still = pose is not None and self.refusal_from is not None and \
            math.hypot(pose[0] - self.refusal_from[0], pose[1] - self.refusal_from[1]) < 0.3
        # too close to something for any plan: no use in asking for two more goals first
        out = 0
        if why == 'no Nav2 path' and pose is not None and self.clearance is not None:
            out = escape_direction(self.clearance, self.grid.res, (self.grid.ox, self.grid.oy), pose)
        if out:
            self.refusals, self.nudge_dir = 0, out
            self.get_logger().info(f'too close to an obstacle to plan: creep {"ahead" if out > 0 else "back"}')
            self.back_out(pose)
            self.finish('NUDGE')
        elif self.refusals >= NUDGE_AFTER and still:
            self.refusals = 0
            if why == 'no Nav2 path' and self.clearance is not None:
                self.nudge_dir = freer_side(self.clearance, self.grid.res, (self.grid.ox, self.grid.oy), pose)
                self.back_out(pose)
            self.finish('NUDGE')
        else:
            if not still:
                self.refusals, self.refusal_from = 1, pose
            # a refusal comes before any motion: no settle time (213 refusals x 3 s in the runs of 2026-12-21)
            self.finish('IDLE')

    def back_out(self, pose):
        """Called before a creep. After VAIN_NUDGES creeps without a plan: leave the place, to the side where the map is free farther."""
        self.vain += 1
        if self.vain <= VAIN_NUDGES:
            return
        ahead, back = (free_in_map(self.clearance, self.grid.res, (self.grid.ox, self.grid.oy), pose, d, self.path_clearance) for d in (1, -1))
        if max(ahead, back) > NUDGE_M:
            self.nudge_dir, self.far_nudge = (1, ahead) if ahead > back else (-1, back)
            self.get_logger().info(f'{self.vain - 1} creeps in vain: leaving, {self.far_nudge:.1f} m {"ahead" if ahead > back else "back"}')

    def record(self, result, reason=''):
        self.entry.update(result=result, t_end=round(self.now(), 1))
        if reason:
            self.entry['reason'] = reason
        self.goals.append(self.entry)
        self.get_logger().info(f'goal {len(self.goals)} {result} {reason}')
        self.write_report()

    def on_stop(self, msg):
        if self.stopped:
            return
        self.stopped = msg.data
        if self.state in ('BOOT', 'NUDGE'):
            self.cmd_pub.publish(Twist())
        if self.state == 'DRIVE':
            self.let_go()
        if self.state == 'DRIVE' and self.entry:
            self.record('CUT_OFF', msg.data)
            self.send_result('CANCELED', msg.data)
        self.write_report()

    def write_report(self):
        os.makedirs(self.out_dir, exist_ok=True)
        data = {'robot': self.ns, 'boot': {'result': self.boot_result, 'attempts': self.boot_attempts,
                                           'mode': self.boot_mode, 'scan_limited': self.creeps},
                'nudges': self.nudges, 'slips': self.slips, 'stuck_nudges': self.stuck_nudges, 'route_log': self.route_log,
                'goals': self.goals}
        path = os.path.join(self.out_dir, f'exploration_{self.ns}.json')
        with open(path + '.tmp', 'w') as fh:
            json.dump(data, fh, indent=1)
        os.replace(path + '.tmp', path)


def main():
    rclpy.init()
    try:
        rclpy.spin(Explorer())
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
