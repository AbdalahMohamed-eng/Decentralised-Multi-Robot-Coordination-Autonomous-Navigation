#!/usr/bin/env python3
"""Central frontier allocator. Reads the merged /map and the robots' poses, extracts ONE frontier list,
and gives each idle robot one frontier it owns (claim registry with lease).

  in : /map, /team/pose, /team/status, /team/result, /team/start
  out: /team/assign        {robot, id, goal, centroid, gain_m2, cost, lease_s}  or {robot, cancel: id}
       /team/frontiers     JSON list of all frontiers with gain, owner and why not offered
       /team/frontier_markers  RViz markers (colour = owner robot)
       /team/claim_markers     RViz markers: claimed goal, claim radius ring, current gain; stale releases (red X)
       /team/allocator_status  JSON per tick {t, extracted, candidates, frontiers, idle}: candidates = (robot,
                               frontier) pairs offered to idle robots this tick (read by the completion stop rule)
  file: <out_dir>/allocation.jsonl  every grant / release / expiry / stale release / idle-without-work, with times
        <out_dir>/allocator.json    counts, effective parameters, time per tick and per phase (extract,
                                    rank_assign, stale_check)

Parameters (defaults reproduce the 1/2/7 campaign exactly):
  claim_radius [m] 3.0, gain_weight [m per m^2] 0.1,
  gain_discount false     rank with the gain discounted by what other robots' active claims will reveal
  release_stale_claims false  release a claim whose (discounted) gain stayed below MIN_GAIN_M2 for stale_ticks ticks;
                              the robot is reassigned, the goal is NOT black-listed
  stale_ticks 3
  blacklist_expiry_s 0.0     [sim s] > 0: a failed goal area is also forgotten this long after the failure (no starvation);
                              0 = only on the robot's next SUCCEEDED (alloc.GoalAreaBlacklist)
  abort_blacklists_frontier false  after a Nav2 ABORTED, that frontier (by frontier key) is not offered to that robot
                              again until its next SUCCEEDED (alloc.FrontierBlacklist); false = goal areas only
  strategy coop               coop | sector (hard sectors, sectors.SectorState) | sector_bias (the leader's sectors as a
                              fading cost term, sector_bias.SectorBias; UNVERIFIED IN GAZEBO)
  sector_bias_m 20.0, sector_fade_s 120.0  strategy sector_bias only: penalty [m] at the start for a frontier straight
                              opposite the robot's sector, and sim seconds after the team start until it is zero
  strategy bands              the formation leader divides the plane into bands while the column advances
                              (/team/bands from band_leader.py, langrobot_mapscale.bands; UNVERIFIED IN GAZEBO):
                              convoy robots get the leader's convoy target as their goal (a claim like any other, so
                              Nav2, the route reservation and the separation guard stay in charge; a follower is sent
                              once the robot ahead of it drives); released robots take frontiers whose centroid is in
                              their region; help mode after sector_done_ticks (bands.BandState = sectors.SectorState)

No world file, no prior map, no ground truth. Assignment never gives a frontier that another robot owns."""
import json
import math
import os
import time

import numpy as np

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray

from langrobot_formation.frontiers import OccGrid
from langrobot_formation.mission_logic import ExplorationSupervisor

import alloc
import health
import bands
import sector_bias
import sector_division
import sectors
import tours
from layouts import colours, names
from logic import escape_direction, window

NUDGE_IDLE_TICKS = 12          # PROVISIONAL: longer than settle 3 s + sector_done_ticks 10, so a finished region closes first
MAKE_WAY_NEAR_M = 1.8          # [m] a robot this far from the point of conflict is not in the way (R_PARK 0.9 + 0.9)
BLOCKED_BLACKLIST_S = 10.0     # [s] a goal area blocked by a teammate stays closed to the robot (time for the make-way move)
NUDGE_TRIES = 3                # nudges in a row without a goal in between
GONE_TICKS = 3                 # ticks in a row without the frontier of a claim before the robot is called off
NEEDLESS_TICKS = 2             # lists of view_planner.py in a row (one every 3 s) in which the photo a robot drives to adds nothing: the map may flicker
NEEDLESS_FACETS = 1.0          # ... less than so many pieces of 0.25 m
GONE_RADIUS_M = 6.0            # [m] nothing left to see this close to where the frontier was. 1.5 m called robots off whose frontier had only
#                                shrunk and moved (n7_rel_r18 2026-12-22: 6 of 10, up to 49 s of driving lost, time limit missed)
REST_TICKS = 2                 # cooperative phase: a robot without a candidate is looked at again after this many ticks
WALLED_IN_TICKS = 5            # PROVISIONAL: ticks without a reachable goal before a robot creeps out (cooperative phase)
WALLED_IN_PAUSE = 60           # PROVISIONAL: ticks until it gets NUDGE_TRIES new tries; the map around it changes meanwhile
VIEW_IDLE_TICKS = 2            # ticks without a frontier to go to before a robot takes a place of the picture round
VIEW_PER_TICK = 2              # robots that are ranked for the picture round per tick (0.15 s each)
VIEW_TRIES = 2                 # goals per place and direction, reached or not
PASS_TRIES = 2                 # drives into a narrow aisle before it is left alone; after one that came out at the other end there is no second. Offline
#                                2026-12-24 a second and a third drive took 100 s; the camera sees all of the wall from 0.5 to 2.5 m on the first
PASS_BLOCKED = 0.25            # a drive that a teammate at the entrance stopped counts so much of a try, and the next one starts PASS_FREE_S later, when
#                                that teammate has made way. Offline 2026-12-24: three blocked drives in 23 s, then the aisle was given up
PASS_FREE_S = 15.0             # [s]
PASS_WAIT_S = 10.0             # [s] a robot in an aisle waits so long for a list of views.py that is newer than its last goal (one comes every 3 s)
PASS_HOLD_S = 45.0             # [s] ... and so long for a goal there, when a teammate has the floor in front of it; then it is a robot like any other
PASS_REST_M = 1.0              # [m] rests of unknown floor this close to a narrow aisle belong to it: no second look from outside
PASS_LOOKS = 2.0               # looks into a narrow aisle from outside, one from each end; what is unknown then, however long, is left to the drive through it.
#                                n7_fast2 2026-12-24: 1.7 to 4.2 m long rests there, 9 goals after the second look, the last 226 s of the mission
TOUR_LEAVE_S = 15.0            # PROVISIONAL [s] a free robot leaves the places to the teammates that are nearer for so long; one of them may be stuck
TOUR_LAST_S = 90.0             # [s] ... and those of a teammate that drives, unless the whole team has finished nothing for so long
MAP_LAG_S = 4.0                # [s] from an arrival to a merged map with what was seen there: slam_toolbox writes its map every 2 s, the merger every 1 s
GAP_WAY_M = 20.0               # [m] cost of a look into a gap at most. Those that n7_ware2 and n7_ware_v1 lacked cost 5 to 10 m
GAP_PER_TICK = 1               # robots that are ranked for the gaps per tick; one more, the nearest one, when nobody explores any more
DETOUR_M = 5.0                 # [m] the way that the robot plans may be this much longer than counted here, or it gives a look or a photo place back.
#                                n7_ware_v3 2026-12-26: counted 10.3 m, through an aisle as wide as the robot needs, driven 20.6 m round the racks. Of the 139
#                                goals of n7_ware_v1 and n7_ware_v3 three were driven more than this farther than counted
DETOUR_KEEP_S = 60.0           # PROVISIONAL [s] the way that the robot reported counts for so long; then the map and the teammates have changed
VIEW_AT_M = 0.30               # [m] the goal may be this far from the offered place
VIEW_HEAD_START_M = 4.0        # [m] a place is worth gain / (way + this): near places first, but not for a few facets
VIEW_PER_M = 0.75              # facets per metre of way that a place must bring. Offline in the factory (2026-12-24) the last 100 s of the round were ways of
#                                15 to 27 m for 4 to 8 facets (1 to 2 m of wall) each
VIEW_NEARER_M = 3.0            # [m] a place is left to a teammate whose way there is this much shorter, also when it is still on its way to a goal
VIEW_DETOUR = 1.25             # way / straight line, for the teammate's way: 90 % of the 97 photo trips of n7_fast1 to n7_fast3 were below
TAKEN_COST = 0.0               # a metre over floor that only teammates drove over counts so much more on the way to a frontier. The launch file sets 1 for
#                                camera teams with strategy sector_division. Offline 2026-12-25, 4 missions with 0 and with 1: 27.2 and 21.4 % of the floor
#                                driven by two robots, 471 and 423 m of way, 432 and 430 s
VIEW_TAKEN_COST = 1.0          # the same on the way to a photo place. With 3 no less overlap in 4 missions, and one of them 137 s longer. In the four Gazebo
#                                runs of 2026-12-24 and 25 42 to 64 % of the floor driven by two robots was driven the second time in the picture round
VIEW_LEAVE_S = 10.0            # [s] ... for so long; after that the robot may take it itself. Shorter than VIEW_STUCK_S, or the round would end over it
VIEW_LEFT_S = 40.0             # [s] ... and after that a nearer teammate gets its chance again: another one may be near by then
VIEW_STALL_GOALS = 3           # x team size: that many finished goals without 1 % more ready facets end the round
VIEW_SLOW_S = 30.0             # [s] nothing left to explore and less than 1 % more ready facets in that time: the round ends. 45 s until 2026-12-25: replay of
#                                n7_ware2 and n7_ware_v1 46 and 30 s earlier with 30 s, 0.9 and 0.7 % less finished. Before that, replay of the three complete
#                                runs of 2026-12-24 with 90 s: 267, 117 and 120 s earlier, 91.3 instead of 93.7, 92.7 of 92.8 and 91.1 of 91.9 % finished
VIEW_NEAR_M = 0.0              # [m] with 4: a robot that still explores photographs a place this near first. OFF: offline in the warehouse, mean of 3 start
#                                formations, 570 instead of 449 s and 569 instead of 535 m of way (95 instead of 92 % finished); six small halls: 9 % less way
VIEW_NEAR_FACETS = 12          # only when this many facets (3 m of outline) wait there; with 8, small rests stay everywhere (93 instead of 95 % finished)
VIEW_RUN_UPS = 2               # per place and direction: a robot that stands there but looks elsewhere drives away first (alloc.run_up_goal)
CREPT_NEAR_M = 1.5             # [m] a robot that has to creep away again so near is still in the way (n7_ware2 2026-12-25: 0.5 m back, then 120 s in the aisle)
VIEW_REST_S = 5.0              # [s] the round is over and nobody has a goal: the mission ends after so long (15 s until 2026-12-25)
VIEW_QUIET_S = 6.0             # [s] nobody has a goal, and nobody took one of the places or gaps that are left: the round ends. After the last frontier the
#                                robots of n7_fact_dc3, n7_fast3, n7_ware2 and n7_ware_v1 (Gazebo) stood for 7, 20, 17 and 30 s until it ended
VIEW_STUCK_S = 15.0            # [s] places are left, nobody drives, nobody can reach one that is worth its way: the round ends (sooner with nobody_can).
#                                All robots are asked 3 times in that time, with 5 lists of views.py. Until 2026-12-25 30 s: every mission ended with it
VIEWS_SILENT_S = 30.0          # [s] no word from view_planner.py for so long: the mission ends without it
VISIT_BLOCKED_MAX = 4          # visits of one region that teammates may block before a blocked one counts as a try
DEFAULT_INSIDE_VIEW_M = 11.0   # PROVISIONAL [m]: LiDAR range 12 m minus 1 m (see alloc.rank prefer_view)
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class Allocator(Node):

    def __init__(self):
        super().__init__('frontier_allocator')
        self.names = names(self.declare_parameter('n_robots', 1).value)
        self.colours = colours(len(self.names))
        self.out_dir = os.path.expanduser(self.declare_parameter('out_dir', '~/.ros/langrobot_mapscale').value)
        # same exploration values as Stage 1 and the previous mapping runs
        self.xp = alloc.explore_params()
        d = self.declare_parameter
        self.claim_radius = float(d('claim_radius', alloc.CLAIM_RADIUS).value)
        self.gain_weight = float(d('gain_weight', alloc.GAIN_WEIGHT).value)
        self.gain_discount = bool(d('gain_discount', False).value)
        self.release_stale = bool(d('release_stale_claims', False).value)
        self.stale = alloc.StaleClaimMonitor(ticks=int(d('stale_ticks', alloc.STALE_TICKS).value))
        self.blacklist = alloc.GoalAreaBlacklist(self.names, d('blacklist_expiry_s', 0.0).value)   # failed goal areas
        # strategy: coop (default: the team's greedy allocation) or sector (each robot only takes frontiers in the
        # angular sector the formation leader gave it, /team/sectors; sectors.SectorState decides help-mode switches)
        # sector_bias: the same leader plan only as a fading cost term (sector_bias.SectorBias); after sector_fade_s
        # the allocation is the coop allocation
        self.strategy = str(d('strategy', 'coop').value)
        # sector_division: the formation-anchored division of division_leader.py (/team/division); robots on a
        # measurement run get its 'measure' goals, every other robot frontiers of its own region only
        # (sector_division.DivisionState), inner margin first; a robot whose region is done goes at once to the
        # region with the most unknown area
        if self.strategy not in ('coop', 'sector', 'sector_bias', 'bands', 'sector_division'):
            raise ValueError(f'strategy must be coop, sector, sector_bias, bands or sector_division, '
                             f'not {self.strategy}')
        self.sector_bias_m = float(d('sector_bias_m', sector_bias.DEFAULT_BIAS_M).value)
        self.sector_fade_s = float(d('sector_fade_s', sector_bias.DEFAULT_FADE_S).value)
        sector_bias.weight(0.0, self.sector_bias_m, self.sector_fade_s)     # refuses invalid values at start-up
        self.bias, self.bias_faded_noted, self.t_start = None, False, None
        self.sector_done = str(d('sector_done', 'help').value)
        self.sector_done_ticks = int(d('sector_done_ticks', 10).value)
        # sector_division: a region is DONE only below this unknown share of its box (PROVISIONAL, sector_division.py)
        self.div_done_unknown_frac = float(d('div_done_unknown_frac', sector_division.DEFAULT_DONE_UNKNOWN_FRAC).value)
        self.div_stall_ticks = int(d('div_stall_ticks', sector_division.DEFAULT_STALL_TICKS).value)
        self.div_max_helpers = int(d('div_max_helpers', sector_division.DEFAULT_MAX_HELPERS).value)
        self.div_share_min_m2 = float(d('div_share_min_m2', sector_division.DEFAULT_SHARE_MIN_M2).value)
        self.div_done_stalled_unknown_m2 = float(d('div_done_stalled_unknown_m2',
                                                   sector_division.DEFAULT_DONE_STALLED_UNKNOWN_M2).value)
        # "leader orders enforced" (owner 2026-12-21): goal inside the robot's region, visit orders, compliance
        self.div_goal_in_region = bool(d('div_goal_in_region', True).value)
        self.div_goal_margin_m = float(d('div_goal_region_margin_m',
                                         sector_division.DEFAULT_GOAL_REGION_MARGIN_M).value)
        self.div_visit_tries = int(d('div_visit_tries', sector_division.DEFAULT_VISIT_TRIES).value)
        # owner 2026-12-21 evening: robots never stand outside their region; one helper for the leader
        self.div_goal_strict = bool(d('div_goal_strict', True).value)
        self.div_help_mode = str(d('div_help_mode', sector_division.DEFAULT_HELP_MODE).value)
        self.div_done_after_stalls = int(d('div_done_after_stalls', sector_division.DEFAULT_DONE_AFTER_STALLS).value)
        # owner 2026-12-21 evening: a region is DONE when fully scanned (no frontier left in it); a goal spot may be
        # up to div_inside_view_m from its frontier when it is inside the robot's region
        self.div_done_rule = str(d('div_done_rule', sector_division.DEFAULT_DONE_RULE).value)
        self.div_inside_view_m = float(d('div_inside_view_m', DEFAULT_INSIDE_VIEW_M).value)
        # exploration sensor (config/sensors.yaml): a goal is chosen where the frontier is within its range, and a sensor
        # that does not look all round must face it. Defaults = the 12 m, 360 deg LiDAR (nothing changes)
        sensor_range = float(d('sensor_range', 12.0).value)
        self.sensor_fov = float(d('sensor_fov', 2 * math.pi).value)
        self.face = self.sensor_fov < 2 * math.pi - 0.05
        if sensor_range <= 2.0:
            raise ValueError('sensor_range must be more than 2 m')
        self.xp.view_distance = min(self.xp.view_distance, sensor_range - 1.0)
        self.div_inside_view_m = min(self.div_inside_view_m, sensor_range - 1.0)
        # sector_division: drive at least this far per goal where the space allows it (alloc.rank min_hop)
        self.reverse = bool(d('nav_reverse', False).value)              # the robots can back out (launch nav_reverse): alloc.rank reverse
        self.curve_radius = float(d('curve_radius_m', 0.0).value)       # forward camera (launch: 0.7): count the loops (alloc.rank)
        self.div_min_hop_m = min(float(d('div_min_hop_m', sector_division.DEFAULT_MIN_HOP_M).value), sensor_range / 2)
        self.visit_blocked = {}                         # region id -> visits a teammate blocked (not counted as tries)
        self.visit_ids, self.visit_tries = {}, {}       # visit claim id -> (robot, region id); region id -> tries
        self.sectors = None                              # sectors.SectorState once the leader's plan arrives
        # strategy bands: the latest /team/bands, how many of its events are logged, convoy claims (id -> advance) and
        # the advance each robot last got a convoy goal for
        self.bands_d, self.band_events_logged, self.convoy_ids, self.convoy_sent = None, 0, {}, {}
        # strategy sector_division: the latest /team/division, measurement claims (id -> seq), last seq sent per robot
        self.division_d, self.measure_ids, self.measure_sent = None, {}, {}
        # sector_division make-way (r3c 2026-12-20): blocker -> (blocked robot, its goal, t) from reservation
        # refusals 'parked conflict with robotK'; make-way claim ids -> blocker
        self.make_way_req, self.make_way_ids = {}, {}
        # a robot that stands still keeps its old map (slam_toolbox adds a scan only after 0.5 m), so it may never see a
        # goal: after NUDGE_IDLE_TICKS ticks without work in an open region it creeps ahead a little (explorer NUDGE)
        # second phase (check_beyond): the hall's regions are finished, but there is more to explore (rooms behind a door)
        self.cooperative = False
        self.spent = alloc.SpentPlaces()                                  # strategy sector_division: small rests nobody goes to again
        self.closed = alloc.Closed()                                     # given up, and how long they were
        self.looked_into = alloc.SpentPlaces()                            # looks into gaps that were given up
        self.gaps_left = 0              # gaps that were given up and nobody has looked into
        self.fresh = {}                      # robot -> (when, where) it arrived last
        self.gap_asked = {}             # robot -> when it was last asked for a look into a gap: the longest ago comes first
        self.free_ticks = {}            # robot -> ticks in a row without a frontier to go to. view_wait starts again after a vain question for a photo place
        self.gap_creep = set()          # robots that stand before a gap and creep on (dispatch_gaps)
        self.gap_ids = {}               # claim ident -> key of the gap: looks into gaps that were given up (dispatch_gaps)
        self.late, self.hidden_floor = False, (None, None)     # nobody looks at anything new any more (note_late); the map and its alloc.HiddenFloor
        self.trips_until = -math.inf    # when the photo trips that are planned at the end will be over
        self.too_late = set()           # keys of photo places that would only make the mission longer (tours.worth_going_on)
        self.detours = {}               # (robot, key of a gap or photo place) -> (way that the robot planned [m], when), when it was much longer than counted
        self.view_none = {}             # robot -> since when it is known that it can reach none of the places that are left
        self.looked_at = set()          # keys of frontiers a robot has reached a goal for (alloc.rank closer)
        self.failed_at = {}             # robot -> (x, y) where its last goal failed (forgive)
        self.nudge_ids, self.idle_ticks, self.nudges_left = {}, {}, {}
        # picture round (view_planner.py): claim id -> place key; place key -> goals given for it; ticks without other work
        self.driven, self.movement = alloc.DrivenFloor(), alloc.Movement()
        self.view_ids, self.view_tries, self.view_wait, self.view_left = {}, {}, {}, {}
        self.needless = {}                               # goal id -> in so many lists of view_planner.py in a row the photo there added nothing
        self.passing, self.passed = {}, []               # robot -> alloc.AislePass until it is out again; (offer, tries, not before) of the aisles
        self.views, self.view_over, self.view_mark, self.view_since, self.view_last = None, None, (0, 0), None, -1e9
        self.quiet = None                                # since when no robot has a goal
        self.view_round, self.view_time = bool(d('view_round', False).value), float(d('view_time_s', 900.0).value)
        self.view_per_m = float(d('view_per_m', VIEW_PER_M).value)
        self.taken_cost = float(d('taken_cost', TAKEN_COST).value)
        self.view_taken_cost = float(d('view_taken_cost', VIEW_TAKEN_COST).value)
        self.view_slow, self.view_gained = float(d('view_slow_s', VIEW_SLOW_S).value), 0.0
        self.run_ups = {}                                # place key -> how often a robot drove away to come back to it
        self.view_near, self.view_stuck = float(d('view_near_m', VIEW_NEAR_M).value), None
        self.back_off = set()           # robots whose make-way move failed: they creep away from the nearest teammate
        self.crept = {}                  # robot -> where it last crept away: a second time at the same place it goes as far as the map is free
        self.waits_for = {}              # blocked robot -> make-way claim id it waits for (no goal until that move ends)
        self.make_way_m = float(d('div_make_way_m', sector_division.DEFAULT_MAKE_WAY_M).value)
        self.refusals = alloc.RefusalLimit()
        self.gone = {}                  # claim id -> ticks in a row that its frontier was not there (call_off)
        self.joint = bool(d('joint_tours', False).value)             # goals from joint tours (tours.py)
        self.quick = bool(d('quick_goals', False).value)             # robots ask for a goal before the map shows what they see: seen_soon
        self.finished = 0.0                              # when a robot last finished a goal
        self.withheld, self.photo_wait = {}, {}                      # robot -> since when it has got no place to explore, to photograph
        self.no_tour = None                                          # since when no photo place is worth its way for anybody, all standing
        self.photo_vain = {}                                         # (robot, photo place) -> when it was planned and no way was found
        self.resting = {}               # robot -> ticks it is not ranked (cooperative phase, no candidate last time)
        self.key_blacklist = alloc.FrontierBlacklist(bool(d('abort_blacklists_frontier', False).value))
        self.params = {'claim_radius': self.claim_radius, 'gain_weight': self.gain_weight,
                       'gain_discount': self.gain_discount, 'release_stale_claims': self.release_stale,
                       'stale_ticks': self.stale.ticks, 'lease_s': alloc.LEASE_S, 'min_gain_m2': alloc.MIN_GAIN_M2,
                       'gain_radius': alloc.GAIN_RADIUS, 'view_distance': self.xp.view_distance,
                       'abort_blacklists_frontier': self.key_blacklist.enabled,
                       'blacklist_expiry_s': self.blacklist.expiry_s, 'strategy': self.strategy,
                       'sector_done': self.sector_done, 'sector_done_ticks': self.sector_done_ticks,
                       'sector_bias_m': self.sector_bias_m, 'sector_fade_s': self.sector_fade_s}
        self.get_logger().info(f'allocation parameters {self.params}')
        self.no_way = {}                     # robot -> [(centroid, photo place or None)] of its last goals, when its planner refused all of them
        # failure handling (health.py): lost or unfit robots get no goals, their claims and regions go to the others
        self.health = health.TeamHealth(self.names, float(d('robot_lost_s', health.DEFAULT_LOST_S).value),
                                        float(d('robot_unfit_s', health.DEFAULT_UNFIT_S).value))
        self.division_wait_s = float(d('div_first_timeout_s', 30.0).value)
        self.division_frozen = False
        self.registry = alloc.ClaimRegistry(radius=self.claim_radius)
        if self.strategy == 'sector_division':
            self.registry.same_area = self.same_region
        self.claim_gain, self.stale_marks, self.tick_ms = {}, [], []
        self.phase_ms = {'extract': [], 'rank_assign': [], 'stale_check': []}   # per tick that ran the phase
        self.report = {'extracted': False, 'candidates': None, 'frontiers': None, 'idle': 0}
        self.sup = ExplorationSupervisor(max_consecutive_failures=10 ** 9, max_observations=2, recovery_enabled=False)
        self.map_msg, self.map_seen, self.started = None, None, False
        self.poses, self.status = {}, {}
        self.counts = {'granted': 0, 'released': {}, 'no_work_cycles': {n: 0 for n in self.names},
                       'extractions': 0, 'refusals': 0, 'grants_refused_by_registry': 0}
        if self.view_round:
            self.counts.update(view_grants=0, view_results={})
        if self.strategy == 'bands':
            self.counts.update(convoy_grants=0, convoy_results={}, convoy_wait_cycles={n: 0 for n in self.names})
        if self.strategy == 'sector_division':
            self.counts.update(measure_grants=0, measure_results={}, divisions=0, make_way_grants=0,
                               make_way_results={}, goals_inside_region=0, goals_outside_region=0, visit_grants=0,
                               visit_results={})
        self.log = open(os.path.join(self._mk(), 'allocation.jsonl'), 'a', buffering=1)
        self.create_subscription(OccupancyGrid, '/map', lambda m: setattr(self, 'map_msg', m), LATCHED)
        # planning_map (launch argument, default false): reachability and path cost on /map_planning (merger.py,
        # logic.gap_fill); frontiers and gain stay on /map
        self.planning, self.plan_msg = bool(d('planning_map', False).value), None
        if self.planning:
            self.create_subscription(OccupancyGrid, '/map_planning', lambda m: setattr(self, 'plan_msg', m), LATCHED)
        self.create_subscription(String, '/team/start', self.on_start, LATCHED)
        self.create_subscription(String, '/team/pose', self.on_pose, 100)
        self.create_subscription(String, '/team/status', self.on_status, 100)
        self.create_subscription(String, '/team/result', self.on_result, 50)
        self.assign_pub = self.create_publisher(String, '/team/assign', 50)
        self.list_pub = self.create_publisher(String, '/team/frontiers', 5)
        self.marker_pub = self.create_publisher(MarkerArray, '/team/frontier_markers', 5)
        self.claim_pub = self.create_publisher(MarkerArray, '/team/claim_markers', 5)
        if self.strategy in ('sector', 'sector_bias'):
            self.create_subscription(String, '/team/sectors', self.on_sectors, LATCHED)
        if self.strategy == 'bands':
            self.create_subscription(String, '/team/bands', self.on_bands, LATCHED)
        if self.strategy in ('sector', 'bands'):
            self.sector_pub = self.create_publisher(String, '/team/sectors_active', LATCHED)
        if self.view_round:
            self.create_subscription(String, '/team/views', self.on_views, LATCHED)
        if self.strategy == 'sector_division':
            self.create_subscription(String, '/team/division', self.on_division, LATCHED)
            self.sector_pub = self.create_publisher(String, '/team/division_active', LATCHED)
        # per tick: did this tick extract frontiers, and how many (robot, frontier) candidates were offered to idle
        # robots. The coordinator's completion rule (stop_rule:=completion) reads it.
        self.status_pub = self.create_publisher(String, '/team/allocator_status', 10)
        self.create_timer(1.0, self.tick)

    def check_team(self, now):
        """Failure handling, once per tick: take work back from robots that are lost or unfit, replace a lost leader's
        division (sector_division), and log every change."""
        self.health.start(now)
        out = self.health.update(now, self.poses)
        for e in self.health.take_events():
            self.note(event='robot_' + e['state'], robot=e['robot'])
            self.counts.setdefault('robot_health', []).append(dict(e, t=round(now, 1)))
            self.get_logger().warning(f"{e['robot']} {e['state']}")
            for at, key in self.no_way.pop(e['robot'], []) if e['state'] in ('unfit', 'no_map') else []:
                # it could not have gone anywhere: its refusals say nothing about the places. n7_ware_v2: 22 of robot4, two are enough to give one up
                if key in self.view_tries:
                    self.view_tries[key] -= 1
                self.spent.take_back(at, 'REJECTED')
        for robot in out:
            claim = self.registry.claims.get(robot)
            if claim is not None:
                self.registry.release(robot)
                for ids in (self.convoy_ids, self.make_way_ids, self.measure_ids, self.visit_ids, self.nudge_ids, self.view_ids, self.gap_ids):
                    ids.pop(claim.ident, None)
                self.counts['released']['LOST'] = self.counts['released'].get('LOST', 0) + 1
                self.assign_pub.publish(String(data=json.dumps({'robot': robot, 'cancel': claim.ident})))
                self.note(event='release', robot=robot, id=claim.ident, result='LOST', reason=out[robot],
                          held_s=round(now - claim.granted, 1), centroid=claim.centroid)
            if robot in self.passing:                    # its aisle is free again; what it had not seen is open for the others
                self.end_pass(robot, 'gave up')
            self.make_way_req.pop(robot, None)
        if self.strategy != 'sector_division':
            return
        if self.sectors is not None:
            self.sectors.unavailable = set(out)
        d, alive = self.division_d, [n for n in self.names if n not in out and n in self.poses]
        if self.division_frozen or not alive:
            return
        gone = d is not None and d.get('leader') in out
        if not self.divided() and (gone or self.elapsed(now) > self.division_wait_s):
            fallback = sector_division.fallback_division({n: self.poses[n] for n in alive}, self.names, alive[0], now)
        elif self.divided() and gone and (d.get('measuring') or d.get('startup')):
            fallback = sector_division.freeze_division(d, d['leader'])
        else:
            return
        self.division_frozen = True
        if self.face:
            self.share_the_hall()
        self.note(event='division_fallback', leader=None if d is None else d.get('leader'))
        self.get_logger().warning('the leader is not available: the team goes on with a fallback division')
        self.use_division(fallback)

    def divided(self) -> bool:
        """The leader has divided the hall. What it says before the start (WAIT_START) has no regions: a leader lost then left the team without any, nobody
        got a goal, and the mission was COMPLETED after 23 s with 29 % of the floor (offline 2026-12-27)."""
        return self.division_d is not None and bool(self.division_d['regions'])

    def share_the_hall(self):
        """No regions from now on: the sensor does not look all round (on_division)."""
        self.cooperative = True
        self.counts['cooperative_from'] = {'t': round(self.now(), 1), 'whole_mission': True, 'why': 'the sensor does not look all round'}
        self.note(event='cooperative', why='the sensor does not look all round')

    def same_region(self, a, b):
        """Robots a and b work in the same region (before the first division: as if they did, the full claim radius)."""
        w = self.sectors.working if self.sectors is not None and not self.cooperative else {}
        return w.get(a) is None or w.get(b) is None or w[a] == w[b]

    def _mk(self):
        os.makedirs(self.out_dir, exist_ok=True)
        return self.out_dir

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_start(self, msg):
        if not self.started:
            self.started, self.t_start = True, self.now()

    def elapsed(self, now):
        """Sim seconds since the team start (0 before it)."""
        return 0.0 if self.t_start is None else now - self.t_start

    def note(self, **kw):
        kw['t'] = round(self.now(), 1)
        self.log.write(json.dumps(kw) + '\n')

    def on_pose(self, msg):
        d = json.loads(msg.data)
        self.poses[d['robot']] = (d['x'], d['y'], d['yaw'])
        self.driven.add(d['robot'], d['x'], d['y'])
        self.movement.add(d['robot'], d['x'], d['y'], self.now())
        if d['robot'] in self.passing:
            self.passing[d['robot']].at(self.poses[d['robot']])
        self.health.on_heard(d['robot'], self.now())
        self.health.on_placed(d['robot'], d.get('slam', True), float(d.get('t', self.now())), self.now())

    def on_status(self, msg):
        d = json.loads(msg.data)
        self.status[d['robot']] = d
        self.health.on_spoke(d['robot'], self.now())
        claim = self.registry.claims.get(d['robot'])
        if d.get('assignment') is not None and (claim is None or claim.ident != d['assignment']):
            # it drives to a goal that was taken back while it was out of contact: cancel it (again)
            self.assign_pub.publish(String(data=json.dumps({'robot': d['robot'], 'cancel': d['assignment']})))

    # ------------------------------------------------------------ results
    def on_result(self, msg):
        d = json.loads(msg.data)
        robot, claim = d['robot'], self.registry.claims.get(d['robot'])
        if claim is None or claim.ident != d['id']:
            return                                      # already released (lease expired): stale report
        self.registry.release(robot)
        result = d['result']
        if 'way_m' in d:                                # its own plan is much longer than what was counted here: it gives the job back
            self.detours[robot, self.view_ids.get(claim.ident) or self.gap_ids.get(claim.ident)] = (d['way_m'], self.now())
            self.counts['detours'] = self.counts.get('detours', 0) + 1
        if result == 'SUCCEEDED' and robot in self.poses:
            self.fresh[robot] = (self.now(), self.poses[robot])
        if claim.ident not in self.nudge_ids:
            no_way = result == 'REJECTED' and d.get('reason') == 'no Nav2 path'
            self.health.on_result(robot, result, self.now(), self.poses.get(robot), self.poses, no_way=no_way)
            if no_way:
                self.no_way.setdefault(robot, []).append((claim.centroid, self.view_ids.get(claim.ident)))
            else:
                self.no_way.pop(robot, None)
        if self.strategy == 'sector_division' and result == 'BLOCKED':
            blocker = sector_division.blocker_of(d.get('reason', ''))
            if blocker is not None and blocker != robot:
                self.make_way_req[blocker] = (robot, claim.goal, self.now(),
                                              sector_division.conflict_point(d.get('reason', '')))
        if claim.ident in self.make_way_ids:            # a make-way move: no frontier, nothing to black-list
            self.make_way_ids.pop(claim.ident)
            if result in ('BLOCKED', 'REJECTED', 'ABORTED'):
                self.back_off.add(robot)              # no way out by a planned route: see dispatch_make_way
            self.counts['make_way_results'][result] = self.counts['make_way_results'].get(result, 0) + 1
            self.note(event='make_way_result', robot=robot, id=claim.ident, result=result,
                      reason=d.get('reason', ''), goal=claim.goal)
            return
        if claim.ident in self.nudge_ids:               # a nudge: no frontier, nothing to black-list
            self.nudge_ids.pop(claim.ident)
            self.counts.setdefault('nudge_results', {})
            self.counts['nudge_results'][result] = self.counts['nudge_results'].get(result, 0) + 1
            self.note(event='nudge_result', robot=robot, id=claim.ident, result=result, reason=d.get('reason', ''))
            return
        if claim.ident in self.view_ids:                # a place of the picture round: no frontier
            key, self.view_last = self.view_ids.pop(claim.ident), self.now()
            if robot in self.passing:
                blocked = result in ('BLOCKED', 'DECLINED')
                no_way = result == 'REJECTED' and d.get('reason') == 'no Nav2 path'
                state = self.passing[robot].result(result == 'SUCCEEDED', self.now(), blocked, claim.goal if no_way else None)
                if state != 'inside':
                    self.end_pass(robot, 'blocked' if state == 'gave up' and blocked else state)
            if key is None:                             # only the run-up to a place
                r = self.counts.setdefault('run_up_results', {})
                r[result] = r.get(result, 0) + 1
                self.note(event='run_up_result', robot=robot, id=claim.ident, result=result, reason=d.get('reason', ''), goal=claim.goal)
                return
            self.counts['view_results'][result] = self.counts['view_results'].get(result, 0) + 1
            if result in ('BLOCKED', 'DECLINED'):       # a teammate was in the way: that says little about the place
                self.view_tries[key] = self.view_tries.get(key, 1) - (1.0 if 'way_m' in d else 0.5)
            elif result != 'SUCCEEDED':
                self.blacklist.add(robot, claim.goal[:2], self.now())
            self.note(event='view_result', robot=robot, id=claim.ident, result=result, reason=d.get('reason', ''),
                      held_s=round(self.now() - claim.granted, 1), goal=claim.goal)
            return
        if claim.ident in self.visit_ids:               # a visit order: no frontier; a failed spot is black-listed
            _, k = self.visit_ids.pop(claim.ident)
            self.counts['visit_results'][result] = self.counts['visit_results'].get(result, 0) + 1
            if result in ('BLOCKED', 'DECLINED') and self.visit_blocked.get(k, 0) < VISIT_BLOCKED_MAX:
                # a teammate was in the way: that says nothing about the spot and uses up no try (fastsim scatter start
                # 2026-12-22: two passing teammates left 'band 2, right' unvisited, so it could never be DONE)
                self.visit_blocked[k] = self.visit_blocked.get(k, 0) + 1
                self.visit_tries[k] = max(0, self.visit_tries.get(k, 0) - 1)
            elif result not in ('SUCCEEDED', 'DECLINED'):
                self.blacklist.add(robot, claim.goal[:2], self.now())     # the next try picks another spot
            self.note(event='visit_result', robot=robot, id=claim.ident, result=result, region=k,
                      reason=d.get('reason', ''), goal=claim.goal)
            return
        if claim.ident in self.measure_ids:             # a measurement step: no frontier, nothing to black-list
            seq = self.measure_ids.pop(claim.ident)
            self.counts['measure_results'][result] = self.counts['measure_results'].get(result, 0) + 1
            self.note(event='measure_result', robot=robot, id=claim.ident, result=result, reason=d.get('reason', ''),
                      seq=seq, held_s=round(self.now() - claim.granted, 1), goal=claim.goal)
            return
        if claim.ident in self.convoy_ids:              # a convoy goal: no frontier, nothing to black-list
            adv = self.convoy_ids.pop(claim.ident)
            self.counts['convoy_results'][result] = self.counts['convoy_results'].get(result, 0) + 1
            if result == 'DECLINED':                    # the robot was busy: it gets this advance's target again
                self.convoy_sent.pop(robot, None)
            self.note(event='convoy_result', robot=robot, id=claim.ident, result=result, reason=d.get('reason', ''),
                      advance=adv, held_s=round(self.now() - claim.granted, 1), goal=claim.goal)
            return
        if self.gap_ids.pop(claim.ident, None) is not None:
            if 'way_m' not in d:
                self.looked_into.add(claim.centroid, result)
            if result == 'SUCCEEDED':
                self.gap_creep.add(robot)
            elif 'way_m' not in d:
                self.blacklist.add(robot, claim.goal, self.now())
            self.note(event='gap_result', robot=robot, id=claim.ident, result=result, reason=d.get('reason', ''), held_s=round(self.now() - claim.granted, 1))
            return
        self.counts['released'][result] = self.counts['released'].get(result, 0) + 1
        key = alloc.key_of(claim.centroid)
        self.key_blacklist.on_result(robot, key, result)
        self.refusals.on_result(robot, key, result, self.now())
        self.spent.add(claim.centroid, result)
        if result in ('ABORTED', 'REJECTED') and robot in self.poses:
            self.failed_at[robot] = self.poses[robot][:2]
        if result == 'DECLINED':                      # the robot was not idle: nothing happened, nothing to learn
            pass
        elif result == 'SUCCEEDED':
            self.sup.on_nav_result(claim.goal, key, result)
            self.looked_at.add(tuple(key))
            self.blacklist.clear(robot)
            self.finished = self.now()
        else:
            # a refusal (REJECTED) is a result of this robot at this place, not a fault of the team
            blocked = self.strategy == 'sector_division' and result == 'BLOCKED'
            self.blacklist.add(robot, claim.goal[:2], self.now(), BLOCKED_BLACKLIST_S if blocked else None)
            if blocked and self.sectors is not None and self.sectors.working.get(robot) in self.sectors.empty:
                self.sectors.empty[self.sectors.working[robot]] = 0      # there IS work in its region
            if result == 'REJECTED':
                self.counts['refusals'] += 1
        self.note(event='release', robot=robot, id=claim.ident, result=result, reason=d.get('reason', ''),
                  held_s=round(self.now() - claim.granted, 1), centroid=claim.centroid)

    # ------------------------------------------------------------ main loop
    def tick(self):
        t0 = time.perf_counter()
        self.report = {'extracted': False, 'candidates': None, 'frontiers': None, 'idle': 0}
        worked = self.step()
        if worked:                                       # only ticks that extracted the frontier map are timed
            self.tick_ms.append(1000 * (time.perf_counter() - t0))
        self.status_pub.publish(String(data=json.dumps(dict(self.report, t=round(self.now(), 2)))))
        self.publish_claims()

    def grid(self):
        m = self.map_msg
        return OccGrid.from_msg_data(m.data, m.info.width, m.info.height, m.info.resolution,
                                     m.info.origin.position.x, m.info.origin.position.y,
                                     self.xp.free_threshold, self.xp.occupied_threshold)

    def plan_grid(self):
        """/map_planning on the window of the current /map message, built like grid() (same padding, same cells),
        or None (planning_map off, or no planning message yet)."""
        p, m = self.plan_msg, self.map_msg
        if not self.planning or p is None or m is None:
            return None
        data = np.asarray(p.data, np.int8).reshape(p.info.height, p.info.width)
        cells = window(data, (p.info.origin.position.x, p.info.origin.position.y), p.info.resolution,
                       (m.info.origin.position.x, m.info.origin.position.y), (m.info.width, m.info.height))
        return OccGrid.from_msg_data(cells.ravel().tolist(), m.info.width, m.info.height, m.info.resolution,
                                     m.info.origin.position.x, m.info.origin.position.y,
                                     self.xp.free_threshold, self.xp.occupied_threshold)

    def extract(self, grid):
        self.counts['extractions'] += 1
        t0 = time.perf_counter()
        fm = alloc.extract(grid, self.xp, self.plan_grid())    # the one frontier list
        self.phase_ms['extract'].append(1000 * (time.perf_counter() - t0))
        if self.strategy == 'sector_division':
            for f, k in zip(fm.frontiers, fm.keys, strict=True):
                spent, closed = self.is_spent(f, grid), self.sup.is_exhausted(k)
                if spent and not closed:
                    self.sup.observed[k] = self.sup.max_observations            # listed with the given-up ones (given_up)
                    self.note(event='spent', centroid=[round(v, 2) for v in f.centroid], size_m=round(f.size_m, 2))
                if (spent or closed) and self.closed.reopens(k, f.size_m) and not spent:
                    self.sup.observed.pop(k, None)
                    self.note(event='reopened', centroid=[round(v, 2) for v in f.centroid], size_m=round(f.size_m, 2))
        return fm

    def is_spent(self, f, grid) -> bool:
        """A rest of unknown floor that nobody goes to again: looked at often enough. A small one twice; once when the picture round has ended (n7_fast2
        2026-12-24: 226 s for the same rests again) or at a narrow aisle, where one robot is sent through (there 14 goals to look into one from outside).
        One in a narrow aisle, however long, after PASS_LOOKS into that aisle, wherever they looked, and when the aisle has been driven or given up.
        At the end one look is enough when little lies behind it (alloc.HIDDEN_M2). n7_ware_v5 2026-12-27: the last goal, the second one to 1.3 m of rest with
        1.5 m2 behind it, took 32 s and found nothing."""
        aisles = [o for o in self.aisles() if alloc.beside_aisle(o, f.centroid, PASS_REST_M)]
        if self.spent.is_spent(f.centroid, f.size_m, 1.0 if aisles or self.view_over else alloc.SPENT_TRIES):
            return True
        if self.late and f.size_m <= alloc.INTO_SIZE_M and self.was_looked_at(f) and not self.much_behind(f):
            return True
        return any((not self.aisle_open(o) or self.spent.looks(lambda c, o=o: alloc.beside_aisle(o, c, PASS_REST_M)) >= PASS_LOOKS)
                   and alloc.in_aisle(o, f, grid, PASS_REST_M) for o in aisles)

    def open_gaps(self, fm) -> set:
        """Frontiers that were given up and are still there: each gets one look from a place that looks into it (alloc.look_into). Not at a narrow
        aisle, where one robot drives through, and not when the picture round is over."""
        if self.strategy != 'sector_division' or not (self.face and self.view_round) or self.view_over:
            return set()
        aisles = self.aisles()
        return {i for i, (f, k, g) in enumerate(zip(fm.frontiers, fm.keys, fm.gain_m2, strict=True))
                if g >= alloc.MIN_GAIN_M2 and f.size_m <= alloc.INTO_SIZE_M and self.sup.is_exhausted(k)
                and self.looked_into.looks(lambda c, f=f: math.dist(c, f.centroid) <= alloc.SPENT_NEAR_M) < 1.0
                and not any(alloc.beside_aisle(o, f.centroid, PASS_REST_M) for o in aisles)}

    def was_looked_at(self, f) -> bool:
        return self.spent.looks(lambda c: math.dist(c, f.centroid) <= alloc.SPENT_NEAR_M) >= 1.0

    def much_behind(self, f) -> bool:
        """Enough unknown floor lies behind this gap to go there although the mission becomes longer."""
        if self.hidden_floor[0] is not self.map_msg:
            self.hidden_floor = self.map_msg, alloc.HiddenFloor(self.grid())
        return self.hidden_floor[1].m2(f.centroid) >= alloc.HIDDEN_M2

    def note_late(self, fm, cands):
        """late: nobody is on the way to unknown floor, and every frontier that is left has been looked at."""
        self.late = self.view_round and self.cooperative and not self.exploring() and \
            all(self.was_looked_at(fm.frontiers[i]) for of in cands.values() for i in of)

    def rest_m(self, fm, now) -> float:
        """[m] of a tour (tours.length) until the last teammate has done its job and the photo trips planned for it: what is done until then costs no time."""
        busy = [m + tours.STOP_M for r, (_, m) in self.team_starts(self.ways(fm)).items() if r in self.registry.claims]
        return max([*busy, (self.trips_until - now) / tours.S_PER_M], default=0.0)

    def dispatch_gaps(self, idle, cands, fm, now):
        """Robots with nothing left to explore look into the gaps that were given up, before they take pictures. n7_ware2 and n7_ware_v1 2026-12-25: 1.3 m2
        of floor between the pallets stayed unknown, the robots had looked past it. Not during the exploration: offline the same looks, as the second one at
        every small frontier, brought no more floor, and one mission in the factory took 175 s longer. Returns the idle robots that got none.
        After the look the robot creeps on: slam_toolbox takes a picture into the map after 0.5 m or 0.5 rad only. In n7_ware_v1 robot1 stood before the gap at
        (13.3, -2.4) and saw 80 % of it; at the last step of 0.5 m it had been 30 %."""
        gaps, asked = self.open_gaps(fm), 0
        for robot in [r for r in idle if r in self.gap_creep]:
            self.gap_creep.discard(robot)
            if self.view_over is None and self.nudge(robot, 1, now):
                idle = [r for r in idle if r != robot]
        # n7_ware_v2 2026-12-25: the robot that had waited longest was asked in every tick, 3 of 7 robots in the whole mission. n7_fact_dc4 2026-12-26: robot1
        # stood free for 10 s near a gap and was not asked, because the photo places that were left belonged to teammates and view_wait never got to 2.
        # Only after the exploration: offline the same during it changed the whole mission, and on average it did not get shorter
        over = not any(cands.values()) and not self.exploring()
        # at the end a look must be over before the last other job, or much must lie behind the gap: three looks at the end of n7_ware_v5 found nothing
        much = {i for i in gaps if self.much_behind(fm.frontiers[i])} if over else gaps
        rest = self.rest_m(fm, now) if gaps - much else 0.0
        self.gaps_left = len(much)
        waited = self.free_ticks if over else self.view_wait
        ready = [r for r in idle if not cands.get(r) and waited.get(r, 0) >= VIEW_IDLE_TICKS]
        turn = self.gap_turn(ready, waited, [fm.frontiers[i].centroid for i in gaps] if over else [])
        for robot in turn:
            if not gaps or asked >= GAP_PER_TICK + over:
                break
            asked += 1
            self.gap_asked[robot] = now
            mates = [(p[0], p[1]) for n, p in self.poses.items() if n != robot]
            ranked = alloc.rank(fm, self.poses[robot], mates, self.xp, self.blacklist.active(robot, now), 0.0, only=gaps, face=True,
                                curve_radius=self.curve_radius, reverse=self.reverse, into=gaps)
            ways = {i: (self.real_way(robot, ('gap', *fm.keys[i]), cost, now), goal) for i, (cost, goal) in ranked.items()}
            for i, (cost, goal) in sorted(ways.items(), key=lambda q: q[1][0]):
                f, key = fm.frontiers[i], ('gap', *fm.keys[i])
                if i not in much and cost + tours.STOP_M > rest:
                    continue
                if cost > GAP_WAY_M or alloc.seen_share(fm, i, goal, self.xp.goal_clearance) < alloc.INTO_LOOK:
                    continue
                if cost > self.view_limits(robot, [(key, {'x': goal[0], 'y': goal[1], 'yaw': goal[2]})], now)[0]:
                    self.view_left.setdefault((robot, key), now)         # a teammate is nearer
                    continue
                claim = self.registry.grant(robot, f.centroid, goal, now, fm.grid.to_xy(*f.rep))
                if claim is None:
                    self.counts['grants_refused_by_registry'] += 1
                    continue
                self.gap_ids[claim.ident] = key
                self.counts['gap_looks'] = self.counts.get('gap_looks', 0) + 1
                msg = {'robot': robot, 'id': claim.ident, 'goal': [round(v, 3) for v in goal], 'centroid': [round(v, 2) for v in f.centroid],
                       'gain_m2': round(fm.gain_m2[i], 1), 'cost': round(cost, 2), 'lease_s': alloc.LEASE_S, 'kind': 'look',
                       'way_max': round(cost + DETOUR_M, 1)}
                self.assign_pub.publish(String(data=json.dumps(msg)))
                self.note(event='gap_look', **msg, size_m=round(f.size_m, 2))
                idle, gaps = [r for r in idle if r != robot], {j for j in gaps if math.dist(fm.frontiers[j].centroid, f.centroid) > alloc.SPENT_NEAR_M}
                break
        return idle

    def real_way(self, robot, key, cost, now) -> float:
        """[m] of the way to a gap or photo place: as counted here, or as the robot itself planned it when it gave the job back (DETOUR_M)."""
        way, t = self.detours.get((robot, key), (0.0, -math.inf))
        return max(cost, way) if now - t < DETOUR_KEEP_S else cost

    def gap_turn(self, ready, waited, places) -> list:
        """The robots in the order in which they are asked for the gaps: in turn; with places (of the gaps) the robot that stands nearest to one of them before
        all others. Offline (5co): robot5 stood free 4.5 m from a gap and was refused, a teammate was at work beside it. When that one left it was the turn
        of robot6, 9.6 m away, and the mission took 21 s longer."""
        turn = sorted(ready, key=lambda r: (self.gap_asked.get(r, -math.inf), -waited.get(r, 0)))
        if turn and places:
            first = min(turn, key=lambda r: min(math.dist(self.poses[r][:2], p[:2]) for p in places))
            turn = [first, *(r for r in turn if r != first)]
        return turn

    def aisles(self) -> list:
        """The narrow aisles of the last list of views.py."""
        return self.views.get('aisles', []) if self.view_round and self.views is not None else []

    def release_stale_claims(self, grid, now):
        """Cancel claims whose area has been mapped meanwhile (by anybody). Not a failure: no black-list."""
        claims = self.registry.claims
        gains, self.claim_gain = {}, {}
        for robot, c in claims.items():
            others = [o.goal[:2] for r, o in claims.items() if r != robot]
            gains[c.ident] = self.claim_gain[robot] = alloc.claim_gain_m2(
                grid, c, others, self.xp.view_distance, self.gain_discount)
        for ident in self.stale.update(gains):
            robot = next(r for r, c in claims.items() if c.ident == ident)
            claim = self.registry.release(robot)
            self.counts['released']['STALE'] = self.counts['released'].get('STALE', 0) + 1
            self.assign_pub.publish(String(data=json.dumps({'robot': robot, 'cancel': claim.ident})))
            self.stale_marks.append((now, claim.centroid))
            self.note(event='stale_release', robot=robot, id=claim.ident, gain_m2=round(gains[ident], 1),
                      held_s=round(now - claim.granted, 1), centroid=claim.centroid)
            self.write()

    def step(self):
        now = self.now()
        for robot in self.registry.expired(now):
            claim = self.registry.release(robot)
            self.counts['released']['LEASE_EXPIRED'] = self.counts['released'].get('LEASE_EXPIRED', 0) + 1
            self.assign_pub.publish(String(data=json.dumps({'robot': robot, 'cancel': claim.ident})))
            if self.convoy_ids.pop(claim.ident, None) is None and self.make_way_ids.pop(claim.ident, None) is None \
                    and self.measure_ids.pop(claim.ident, None) is None:  # convoy / measure / make-way: no failed area
                self.blacklist.add(robot, claim.goal[:2], now)
            self.visit_ids.pop(claim.ident, None)        # an expired visit spot was black-listed above
            self.nudge_ids.pop(claim.ident, None)
            if self.view_ids.pop(claim.ident, None) is not None and robot in self.passing:
                self.end_pass(robot, 'gave up')
            self.note(event='expire', robot=robot, id=claim.ident, held_s=round(now - claim.granted, 1))
        if not self.started or self.map_msg is None:
            return False
        self.check_team(now)
        self.call_off_photos(now)
        grid = None
        if self.release_stale and self.registry.claims:
            grid = self.grid()                           # crops around the claims only: no frontier extraction
            t0 = time.perf_counter()
            self.release_stale_claims(grid, now)
            self.phase_ms['stale_check'].append(1000 * (time.perf_counter() - t0))
        if self.strategy != 'coop' and self.sectors is None and self.bias is None:
            return False                                 # no sector plan from the leader yet: nothing is granted
        if self.strategy == 'sector_division' and not self.cooperative and not self.divided():
            return False                                 # as long as nothing is divided the mission must not end either (check_team waits for the leader)
        if self.strategy == 'sector_division' and self.sectors is not None:
            self.sectors.observe(self.poses)             # compliance monitor: one sample per robot per tick (1 s)
        if self.bias is not None and not self.bias_faded_noted and self.bias.faded(self.elapsed(now)):
            self.bias_faded_noted = True
            self.counts['sector_bias_faded_at_s'] = round(self.elapsed(now), 1)
            self.note(event='sector_bias_faded', elapsed_s=round(self.elapsed(now), 1))
            self.get_logger().info('sector bias faded: allocation is coop from now on')
        idle = [n for n in self.names if self.status.get(n, {}).get('state') == 'IDLE'
                and n not in self.registry.claims and n in self.poses and n not in self.health.unavailable]
        idle = self.dispatch_pass(idle, now)
        if self.strategy == 'bands':
            idle = self.dispatch_convoy(idle, now)       # convoy robots get convoy goals, never frontiers
        if self.strategy == 'sector_division':
            idle = self.dispatch_measure(idle, now)      # robots on a measurement run get its goals, no frontiers
            idle = self.dispatch_make_way(idle, now)     # a parked robot blocking a teammate moves aside first
        if self.strategy == 'sector_division':
            self.forgive(idle)
        if not idle:
            self.publish_view(None)
            return grid is not None
        regional = self.strategy == 'sector_division' and self.sectors is not None and not self.cooperative
        fm = self.extract(grid if grid is not None else self.grid())
        self.call_off(fm)
        t0 = time.perf_counter()
        # idle robots hold no claim, so "other robots' claims" is every active claim, the same for all of them
        gains = alloc.discounted_gains(fm, [c.goal[:2] for c in self.registry.claims.values()],
                                       self.xp.view_distance) if self.gain_discount else None
        cands, reach, penalty = {}, {}, {}
        # nobody looks into an aisle that a teammate drives through: it would stand in the way out (n7_fast2 2026-12-24: robots 4 and 6 at its end)
        driven = {i for i, f in enumerate(fm.frontiers) if any(alloc.in_aisle(p.offer, f, fm.grid, PASS_REST_M) for p in self.passing.values())}
        # sector_division: measurement goals hold claims but no frontier space (2026-12-20 depot run: the rear robots'
        # claims closed bands 1-2 to robots 4/5); every other strategy: skip is empty, unchanged
        skip = {r for r, c in self.registry.claims.items() if c.ident in self.measure_ids}
        outside = {}                                     # robot -> frontier ids whose goal is outside its region
        centroids = [f.centroid for f in fm.frontiers]
        soon, waits = self.seen_soon(fm, now) if self.quick and self.cooperative else set(), set()
        for robot in idle:
            loose = self.cooperative or (regional and bool(self.sectors.cleanup_regions(robot)))
            if loose and self.resting.get(robot, 0) > 0:
                # nothing for it a moment ago; ranking all seven robots every tick took 3.4 s (n7_factory_w2 2026-12-22)
                self.resting[robot] -= 1
                cands[robot], outside[robot] = {}, set()
                continue
            only, clean = None, set()
            if regional:
                # only the frontiers of the robot's own, still open region can be given to it: nothing else is ranked
                # (every robot x every frontier took 1.35 s per 1 s tick in the runs of 2026-12-21)
                clean = self.sectors.cleanup_regions(robot)
                only = {i for i, c in enumerate(centroids) if self.sectors.sector_of(*c) in clean} if clean else \
                    set() if self.sectors.working.get(robot) in self.sectors.done \
                    else set(self.sectors.allowed(robot, centroids))
            ok = self.key_blacklist.allowed(robot, fm, alloc.offered(fm, self.sup.is_exhausted, self.registry, robot,
                                                                     gains, skip))
            ok, before = [i for i in ok if i not in driven and i not in soon], ok
            if not ok and soon.intersection(before):
                waits.add(robot)                         # the next map tells whether anything is left there
            mates = [(p[0], p[1]) for n, p in self.poses.items() if n != robot]
            prefer = (self.sectors.goal_mask(robot, self.div_goal_margin_m)
                      if regional and self.div_goal_in_region and not clean
                      else None)
            outside[robot] = set()
            ranked = alloc.rank(fm, self.poses[robot], mates, self.xp, self.blacklist.active(robot, now),
                                self.gain_weight, gains, prefer=prefer, outside=outside[robot],
                                prefer_view=self.div_inside_view_m if prefer is not None else None, only=only,
                                face=self.face, curve_radius=self.curve_radius, reverse=self.reverse,
                                taken=self.driven.of_mates(robot, fm.grid) if self.taken_cost > 0 else None, taken_cost=self.taken_cost,
                                min_hop=self.div_min_hop_m if self.strategy == 'sector_division' else 0.0,
                                closer={i for i, k in enumerate(fm.keys) if tuple(k) in self.looked_at}
                                if self.strategy == 'sector_division' else ())
            if prefer is not None and self.div_goal_strict:
                for i in outside[robot]:                 # no spot inside the region sees it: not this robot's goal
                    ranked.pop(i, None)
                self.counts['frontiers_skipped_no_spot_inside'] = \
                    self.counts.get('frontiers_skipped_no_spot_inside', 0) + len(outside[robot])
            if clean:
                gain = self.work_gains(fm)
                ok = [i for i in ok if i in only and gain[i] >= alloc.MIN_GAIN_M2]
            elif self.sectors is not None and not self.cooperative:
                ok = self.sectors.filter(robot, [f.centroid for f in fm.frontiers], self.work_gains(fm), ranked, ok,
                                         alloc.MIN_GAIN_M2, reach)
            if self.bias is not None:                    # soft: costs change, no frontier is removed
                ranked, penalty[robot] = self.bias.apply(robot, ranked, [f.centroid for f in fm.frontiers],
                                                         self.elapsed(now))
            # a candidate whose frontier OR goal is within the claim radius of another robot's claim is not offered
            cands[robot] = {i: ranked[i] for i in ok if i in ranked
                            and not self.registry.owner_near(ranked[i][1][:2], ignore=robot, skip=skip)}
            if self.strategy == 'sector_division':
                cands[robot] = self.refusals.prefer_others(robot, fm.keys, cands[robot], now)
            self.resting[robot] = REST_TICKS if loose and not cands[robot] else 0
            if regional and cands[robot]:   # sweep from the inner margin outward
                stripe = {i: self.sectors.stripe(robot, *fm.frontiers[i].centroid) for i in cands[robot]}
                first = min(stripe.values())
                cands[robot] = {i: c for i, c in cands[robot].items() if stripe[i] == first}
        idle, work = [r for r in idle if r not in waits], len(waits) + sum(len(c) for c in cands.values())
        self.note_late(fm, cands)
        if self.joint and self.cooperative:
            cands = self.first_of_tours(idle, cands, fm, gains, now)
        if regional:
            idle = self.dispatch_visits(idle, cands, fm, now, reach)
        if regional:
            idle = self.dispatch_nudges(idle, cands, now)
        elif self.cooperative:
            idle = self.dispatch_gaps(idle, cands, fm, now)
            idle = self.dispatch_views(idle, cands, fm, now)
            idle = self.free_walled_in(idle, cands, fm, now)
        if self.sectors is not None and not self.cooperative:
            done_before = set(self.sectors.done)
            self.sectors.busy = {self.sectors.working.get(r) for r in self.registry.claims} - {None}
            extra_args = (self.unknown_by_region,) if self.strategy == 'sector_division' else ()
            extra_kw = ({'frontier_m': self.frontier_m_by_region(fm)}
                        if self.strategy == 'sector_division' and self.sectors.div_json is not None else {})
            for sw in self.sectors.update(reach, self.poses, *extra_args, **extra_kw):
                if sw.get('robot') is None:              # sector_division: a region stalled / opened again
                    ev = 'region_stalled' if 'stalled' in sw else 'region_reopened'
                    self.counts.setdefault('regions_stalled', []).append(dict(sw, event=ev, t=round(now, 1)))
                    self.note(event=ev, **{k: v for k, v in sw.items() if k != 'robot'})
                    self.get_logger().info(f'{ev} {sw}')
                    continue
                self.counts.setdefault('sector_switches', []).append(dict(sw, t=round(now, 1)))
                self.note(event='help_switch' if self.strategy == 'bands' else 'sector_switch', **sw)
                self.get_logger().info(f'sector switch {sw}')
            if self.strategy in ('bands', 'sector_division'):
                for k in sorted(self.sectors.done - done_before):
                    self.counts.setdefault('regions_done', []).append(
                        {'region': k, 't': round(now, 1), 'done_by': getattr(self.sectors, 'done_by', {}).get(k),
                         'name': (self.sectors.region_names[k] if self.strategy == 'sector_division' else None),
                         'frontier_left_m': getattr(self.sectors, 'frontier_left', {}).get(k, 0.0),
                         **(self.given_up(fm, k) if self.strategy == 'sector_division' else {})})
                    name = self.names[k] if self.strategy == 'bands' else self.sectors.region_names[k]
                    self.note(event='region_done', region=k, name=name,
                              **({'unknown_frac': self.sectors.unknown_frac.get(k),
                                  'done_by': self.sectors.done_by.get(k)}
                                 if self.strategy == 'sector_division' else {}))
                    self.get_logger().info(f'region {name} done')
            self.publish_sectors()
            if regional:
                self.check_beyond(fm)
        grants = alloc.assign(cands, fm, self.claim_radius, self.registry.same_area)
        self.phase_ms['rank_assign'].append(1000 * (time.perf_counter() - t0))
        self.report = {'extracted': True, 'candidates': work,
                       'frontiers': len(fm.frontiers), 'idle': len(idle),
                       # every region closed and, in the cooperative phase, no frontier left at all
                       'all_done': bool(self.strategy == 'sector_division' and self.sectors is not None
                                        and self.sectors.div_json is not None and len(self.sectors.done) == self.sectors.n
                                        and not (self.cooperative and any(g >= alloc.MIN_GAIN_M2 for g in self.work_gains(fm))))}
        if self.view_round:                              # the mission is not over while there is something to photograph
            # somebody still drives to a frontier or a gap: the exploration goes on. In n7_fast2 and n7_ware_v2 (2026-12-24, 25) the round ended meanwhile
            others = {*self.view_ids, *self.nudge_ids, *self.make_way_ids}
            self.view_report(bool(grants) or any(c.ident not in others for c in self.registry.claims.values()), now)
        given = {r for r, *_ in grants}
        for robot, i, cost, goal in grants:
            f = fm.frontiers[i]
            claim = self.registry.grant(robot, f.centroid, goal, now, fm.grid.to_xy(*f.rep))
            if claim is None:                            # the registry is the last guard: it refused, nothing was sent
                self.counts['grants_refused_by_registry'] += 1
                continue
            self.counts['granted'] += 1
            gain = fm.gain_m2[i] if gains is None else gains[i]
            msg = {'robot': robot, 'id': claim.ident, 'goal': [round(v, 3) for v in goal],
                   'centroid': [round(v, 2) for v in f.centroid], 'gain_m2': round(gain, 1),
                   'cost': round(cost, 2), 'lease_s': alloc.LEASE_S}
            self.assign_pub.publish(String(data=json.dumps(msg)))
            extra = {'gain_m2_undiscounted': round(fm.gain_m2[i], 1)} if gains is not None else {}
            if robot in penalty:
                extra['sector_penalty_m'] = round(penalty[robot].get(i, 0.0), 2)
            if regional:
                # where the goal really stands (margin 0), whether or not div_goal_in_region is on: the baseline run
                # counted 49 inside / 0 outside with the rule off, while 19 of its goals stood outside
                mask = self.sectors.goal_mask(robot, 0.0)
                out_ = bool(mask is not None and not mask([goal[0]], [goal[1]])[0])
                self.counts['goals_outside_region' if out_ else 'goals_inside_region'] += 1
                extra['goal_outside_region'] = out_
                extra['region'] = self.sectors.working.get(robot)
                extra['no_spot_inside'] = i in outside.get(robot, ())   # the rule found no spot inside that sees it
            self.note(event='grant', **msg, **extra, frontiers=len(fm.frontiers), idle_robots=len(idle))
        for robot in idle:
            if robot not in given:
                self.counts['no_work_cycles'][robot] += 1
                self.note(event='no_work', robot=robot, frontiers=len(fm.frontiers),
                          candidates=len(cands[robot]))
        self.publish_view(fm)
        self.write()
        return True

    def seen_soon(self, fm, now) -> set:
        """Frontiers in view of a robot that arrived less than MAP_LAG_S ago: the map does not show yet what it sees there."""
        out, half = set(), self.sensor_fov / 2
        for t, (x, y, yaw) in self.fresh.values():
            if now - t >= MAP_LAG_S:
                continue
            cell = np.array([fm.grid.to_cell(x, y)])
            for i, f in enumerate(fm.frontiers):
                fx, fy = fm.grid.to_xy(*f.rep)
                if math.hypot(fx - x, fy - y) <= self.xp.view_distance and abs(math.remainder(math.atan2(fy - y, fx - x) - yaw, 2 * math.pi)) <= half \
                        and fm.grid.inside(*cell[0]) and alloc.sees_frontier(fm, i, cell)[0]:
                    out.add(i)
        return out

    def ways(self, fm):
        return tours.Ways(fm.free_like & (fm.clearance >= self.xp.corridor_clearance), fm.grid.res, (fm.grid.ox, fm.grid.oy))

    def team_starts(self, ways):
        """{robot: (x, y) from where it can go on, [m] until then} of the robots that take part: the free ones stand, the others drive to their goal first."""
        out = {}
        for r, p in self.poses.items():
            if r in self.passing or r in self.health.unavailable:
                continue
            c = self.registry.claims.get(r)
            out[r] = (p[:2], 0.0) if c is None else (c.goal[:2], float(ways.between([p[:2], c.goal[:2]])[0, 1]))
        return out

    def first_of_tours(self, idle, cands, fm, gains, now):
        """cands with only the first place of each free robot's tour (tours.share). A robot whose tour is empty gets none: a teammate comes past there anyway.
        After TOUR_LEAVE_S without a goal it is given one, but not a place of a teammate that moves: that one will be there. n7_fact_dc3 2026-12-26: 95 of
        521 m were such goals. When nobody has finished anything for TOUR_LAST_S it may take any."""
        gains = fm.gain_m2 if gains is None else gains
        ids = sorted({i for c in cands.values() for i in c}, key=lambda i: (-gains[i], i))
        spots, heads = {}, []                           # frontiers this near belong to one claim: one place to go to
        for i in ids:
            at = fm.frontiers[i].centroid
            near = next((h for h in heads if math.dist(fm.frontiers[h].centroid, at) < self.claim_radius), None)
            if near is None:
                heads.append(i)
            spots.setdefault(i if near is None else near, []).append(i)
        if not heads:
            return cands
        ways = self.ways(fm)
        place = [min((c[i] for c in cands.values() for i in spots[h] if i in c), key=lambda q: q[0])[1][:2] for h in heads]
        team = self.team_starts(ways)
        busy = [r for r in team if r not in idle]
        d = ways.between(place + [team[r][0] for r in busy])
        n, start = len(heads), {}
        for k, r in enumerate(busy):
            start[r] = d[n + k, :n] + team[r][1] + tours.STOP_M
        pick = {}
        for r in idle:
            if cands.get(r) and r in team:
                pick[r] = [min(((cands[r][i][0] + self.gain_weight * gains[i], i) for i in spots[h] if i in cands[r]), default=(tours.FAR, None))
                           for h in heads]
                start[r] = np.array([q[0] for q in pick[r]])
        plan, out = tours.share(start, d[:n, :n]), dict(cands)
        for r in pick:
            first = next((pick[r][k][1] for k in plan[r] if pick[r][k][1] is not None), None)
            if first is not None:
                out[r] = {first: cands[r][first]}
                self.withheld.pop(r, None)
            elif (waits := now - self.withheld.setdefault(r, now)) < TOUR_LEAVE_S:
                out[r] = {}
            elif min(waits, now - self.finished) < TOUR_LAST_S:
                theirs = {i for b, t in plan.items() if self.movement.still_s(b, now) < TOUR_LEAVE_S for k in t for i in spots[heads[k]]}
                out[r] = {i: c for i, c in cands[r].items() if i not in theirs}
        self.counts['tour_plans'] = self.counts.get('tour_plans', 0) + 1
        self.note(event='tours', plan={r: [[round(v, 1) for v in place[k]] for k in t] for r, t in plan.items() if t}, withheld=sorted(self.withheld))
        return out

    def finished_exploring(self, cands) -> bool:
        """Nobody is on the way to unknown floor, and no free robot has any to go to."""
        return not self.exploring() and not any(cands.values())

    def first_photo_places(self, idle, cands, fm, offers, now):
        """{free robot: key of the first photo place of its tour}. Empty while all stand: no place is worth its way for anybody (no_tour, view_report)."""
        ways = self.ways(fm)
        team = self.team_starts(ways)
        work, at = [], [p for p, _ in team.values()]
        for k, o in sorted(offers, key=lambda q: min((math.dist(p, q[1].get('from', (q[1]['x'], q[1]['y']))) for p in at), default=0.0)):
            if self.registry.owner_near((o['x'], o['y'])) or 'from' in o and (
                    not self.aisle_free(o, now) or any('from' in w and alloc.same_aisle(w, o) for _, w in work)):
                continue                                 # given already, or the same aisle from its farther end
            work.append((k, o))
        n, names_ = len(work), list(team)
        if not n or not names_:
            self.no_tour = None
            return None
        inner = np.array([math.dist(o['from'], (o['x'], o['y'])) if 'from' in o else 0.0 for _, o in work])
        d = ways.between([o.get('from', (o['x'], o['y'])) for _, o in work] + [(o['x'], o['y']) for _, o in work] + at)
        between, start = d[n:2 * n, :n] + inner, {}
        for j, r in enumerate(names_):
            start[r] = d[2 * n + j, :n] + inner + team[r][1]
            start[r] = np.array([self.real_way(r, k, m, now) for (k, _), m in zip(work, start[r], strict=True)])
            start[r][[now - self.photo_vain.get((r, k), -math.inf) < VIEW_LEFT_S for k, _ in work]] = tours.FAR
        plan = tours.share(start, between, worth=[o['gain'] / self.view_per_m if self.view_per_m > 0 else math.inf for _, o in work])
        self.too_late = set()
        if self.finished_exploring(cands) and self.views is not None:
            rest = max([m + tours.STOP_M for r, (_, m) in team.items() if r in self.registry.claims], default=0.0)
            rate = 0.01 * self.views['possible'] / self.view_slow * tours.S_PER_M        # as view_report: less than this and the round is over
            keep = tours.worth_going_on(plan, start, between, [o['gain'] for _, o in work], rest, rate)
            self.too_late = {work[k][0] for r, t in plan.items() for k in t if k not in keep.get(r, [])}
            plan = {r: keep.get(r, []) for r in plan}
            self.trips_until = now + tours.S_PER_M * max((tours.length(t, start[r], between) for r, t in plan.items() if t), default=0.0)
        first = {r: work[plan[r][0]][0] for r in idle if plan.get(r)}
        self.note(event='photo_tours', plan={r: [[work[k][1]['x'], work[k][1]['y']] for k in t] for r, t in plan.items() if t}, places=n)
        if any(plan.values()) or len(idle) < len(names_):
            self.no_tour = None
        elif self.no_tour is None:
            self.no_tour = now
        return first

    def on_sectors(self, msg):
        if self.sectors is not None or self.bias is not None:
            return
        plan = json.loads(msg.data)
        self.note(event='sector_plan', **plan)
        self.get_logger().info(f"sector plan from {plan['leader']}: {plan['robot_sector']} ({self.strategy})")
        if self.strategy == 'sector_bias':
            self.bias = sector_bias.SectorBias(plan, self.sector_bias_m, self.sector_fade_s)
            return
        self.sectors = sectors.SectorState(plan, self.sector_done_ticks, self.sector_done)
        self.publish_sectors()

    # ------------------------------------------------------------ strategy bands
    def on_bands(self, msg):
        d = json.loads(msg.data)
        self.bands_d = d
        if self.sectors is None:
            self.sectors = bands.BandState(self.names, self.sector_done_ticks, self.sector_done)
        new = self.sectors.set_map(bands.BandMap.from_json(d))
        for e in d['events'][self.band_events_logged:]:
            self.counts.setdefault('band_events', []).append(e)
            self.note(**dict(e, event='band_' + e['event'], band_t=e['t']))
        self.band_events_logged = len(d['events'])
        for robot, c in list(self.registry.claims.items()):    # released while on a convoy goal: give it back
            if c.ident in self.convoy_ids and robot not in d['convoy']:
                self.registry.release(robot)
                self.convoy_ids.pop(c.ident)
                self.assign_pub.publish(String(data=json.dumps({'robot': robot, 'cancel': c.ident})))
                self.note(event='convoy_cancel', robot=robot, id=c.ident, why='released into its region')
        if new:
            self.get_logger().info(f'band regions released: {new}')
            self.publish_sectors()
        self.write()

    def ahead_moving(self, ahead, adv):
        """The robot ahead in the convoy got its goal of this advance and is driving it, or that goal has ended."""
        if self.convoy_sent.get(ahead) != adv:
            return False
        c = self.registry.claims.get(ahead)
        return c is None or c.ident not in self.convoy_ids or self.status.get(ahead, {}).get('state') == 'DRIVE'

    def train_gap_open(self, ahead, robot):
        """The robot ahead is band_train_gap_m ahead along the band frame's u (see bands.DEFAULT_TRAIN_GAP_M), or its
        convoy goal of this advance has ended (it is parked at its target, train_gap_m ahead of this robot's)."""
        d = self.bands_d
        c = self.registry.claims.get(ahead)
        if c is None or c.ident not in self.convoy_ids:
            return True
        if ahead not in self.poses or robot not in self.poses:
            return False
        fr = d['frame']                                   # bands.Frame.to_json
        h = fr['heading_rad']
        u = {r: (self.poses[r][0] - fr['x0']) * math.cos(h) + (self.poses[r][1] - fr['y0']) * math.sin(h)
             for r in (ahead, robot)}
        gap = float(d['params'].get('band_train_gap_m', bands.DEFAULT_TRAIN_GAP_M))
        return u[ahead] - u[robot] >= gap

    def dispatch_convoy(self, idle, now):
        """Convoy goals to idle convoy robots, front to back; returns the idle robots that may take frontiers (the
        released ones). A follower is sent only once the robot ahead drives its goal of this advance and is
        band_train_gap_m ahead (route reservation, see bands.DEFAULT_TRAIN_GAP_M): the train leaves one by one."""
        d = self.bands_d
        if d is None:
            return []
        convoy, targets, adv = d['convoy'], d['targets'], d['advance']
        for k, robot in enumerate(convoy):
            if robot not in idle:
                continue
            tgt = targets.get(robot)
            ahead = next((r for r in reversed(convoy[:k]) if r in targets), None)
            if tgt is None or self.convoy_sent.get(robot) == adv or \
                    (ahead is not None and not (self.ahead_moving(ahead, adv) and self.train_gap_open(ahead, robot))):
                self.counts['convoy_wait_cycles'][robot] += 1
                continue
            claim = self.registry.grant(robot, tuple(tgt[:2]), tuple(tgt), now, exclusive=False)
            if claim is None:
                self.counts['grants_refused_by_registry'] += 1
                continue
            self.convoy_ids[claim.ident], self.convoy_sent[robot] = adv, adv
            self.counts['convoy_grants'] += 1
            msg = {'robot': robot, 'id': claim.ident, 'goal': [round(v, 3) for v in tgt],
                   'centroid': [round(v, 2) for v in tgt[:2]], 'gain_m2': 0.0, 'cost': 0.0, 'lease_s': alloc.LEASE_S,
                   'kind': 'convoy', 'advance': adv}
            self.assign_pub.publish(String(data=json.dumps(msg)))
            self.note(event='convoy_grant', **msg)
        return [r for r in idle if r not in convoy]

    # ------------------------------------------------------------ strategy sector_division
    def on_division(self, msg):
        if self.division_frozen:                         # a leader that comes back must not restart the division
            return
        d = json.loads(msg.data)
        if self.face and self.started:
            # the division needs sensors that look all round: the rear robots measure the hall behind them, every robot
            # scans the region it stands in. Run n2_rgbd_c4 2026-12-22 (forward camera): robot2's region lay behind it, no
            # goal for 200 s, and the leader measured alone for 90 s. So: cooperative from the start
            self.division_frozen = True
            self.share_the_hall()
            d = sector_division.freeze_division(d, d['leader'])
        self.use_division(d)

    def use_division(self, d):
        self.division_d = d
        if self.sectors is None:
            self.sectors = sector_division.DivisionState(self.names, self.sector_done_ticks, self.div_done_unknown_frac,
                                                         self.div_stall_ticks, self.div_max_helpers,
                                                         self.div_share_min_m2,
                                                         self.div_done_stalled_unknown_m2, self.div_help_mode,
                                                         self.div_done_after_stalls, self.div_done_rule)
        self.cancel_finished_measure(d)
        if self.sectors.set_division(d):
            self.counts['divisions'] += 1
            self.note(event='division', phase=d['phase'], edges=d['edges'], v_split=d['v_split'],
                      regions={n: r['owner'] for n, r in d['regions'].items()}, working=self.sectors.working)
            self.get_logger().info(f"division {self.counts['divisions']}: {d['labels']}")
            self.publish_sectors()

    def cancel_finished_measure(self, d):
        """A measurement goal of a robot that is no longer on a run (its run ended at the division, e.g. 'front_seen')
        is cancelled at once (run n7_helper1 2026-12-21: the division came at 66 s, the leader kept driving its last
        step to u 17.8 m, ended nose against a pillar at 15.9 m and stayed there 220 s). The robot then takes normal
        goals, which keep goal clearance."""
        measuring = set(d.get('measuring', []))
        for robot, c in list(self.registry.claims.items()):
            if c.ident in self.measure_ids and robot not in measuring:
                self.registry.release(robot)
                self.measure_ids.pop(c.ident, None)
                self.counts['measure_cancelled'] = self.counts.get('measure_cancelled', 0) + 1
                self.assign_pub.publish(String(data=json.dumps({'robot': robot, 'cancel': c.ident})))
                self.note(event='measure_cancel', robot=robot, id=c.ident, why='run ended at the division')

    def dispatch_measure(self, idle, now):
        """Measurement goals of /team/division to idle robots on a run; returns the idle robots that may take
        frontiers (those not on a run). The goal goes through the normal chain (explorer -> reservation -> guard)."""
        d = self.division_d
        if d is None:
            return []
        measuring = set(d['measuring'])
        for robot in idle:
            tgt = d['measure_targets'].get(robot)
            if robot not in measuring or tgt is None or self.measure_sent.get(robot) == tgt['seq']:
                continue
            goal = (tgt['x'], tgt['y'], tgt['yaw'])
            claim = self.registry.grant(robot, goal[:2], goal, now, exclusive=False)
            if claim is None:
                self.counts['grants_refused_by_registry'] += 1
                continue
            self.measure_ids[claim.ident], self.measure_sent[robot] = tgt['seq'], tgt['seq']
            self.counts['measure_grants'] += 1
            msg = {'robot': robot, 'id': claim.ident, 'goal': [round(v, 3) for v in goal],
                   'centroid': [round(v, 2) for v in goal[:2]], 'gain_m2': 0.0, 'cost': 0.0, 'lease_s': alloc.LEASE_S,
                   'kind': tgt.get('kind', 'measure'), 'seq': tgt['seq']}    # 'depart': a follower leaving the column
            self.assign_pub.publish(String(data=json.dumps(msg)))
            self.note(event=f"{msg['kind']}_grant", **msg)
        return [r for r in idle if r not in measuring]

    def dispatch_make_way(self, idle, now):
        """An idle robot named in a teammate's 'parked conflict' refusal gets one make-way goal
        (sector_division.make_way_target: div_make_way_m ahead and aside) through the normal chain, instead of a
        frontier this tick. A request is served once; one older than the claim lease is dropped. The robot it makes
        way for waits until the move has ended (run n7_rel_r5 2026-12-22: robots 1 and 6 got goals at the same time and
        blocked each other for 60 s). The goal is the
        nearest reachable spot clear of the teammate's way (alloc.make_way_goal on the merged map); without one, the
        geometric target of sector_division.make_way_target."""
        for robot in [r for r in idle if r in self.back_off]:
            # its planned move failed (tight corner, the other robot is in the way too): creep away from the nearest teammate
            self.back_off.discard(robot)
            direction = sector_division.away_direction(self.poses[robot], [p for n, p in self.poses.items() if n != robot])
            here = self.poses[robot][:2]
            again = robot in self.crept and math.dist(self.crept[robot], here) < CREPT_NEAR_M
            if self.nudge(robot, direction, now, far=again):
                self.crept[robot] = here
                idle = [r for r in idle if r != robot]
        # everybody works everywhere in the cooperative phase: a robot steps aside where it stands. Gazebo 2026-12-24 (3 runs): it drove 15 to 23 m back to
        # its old region, up to 106 s, and the blocked teammate waited for it
        fm, in_region = None, self.div_goal_in_region and not self.cooperative
        for blocker in sector_division.give_way(self.make_way_req):
            blocked, goal, t_req, at = self.make_way_req[blocker]
            if now - t_req > alloc.LEASE_S:
                del self.make_way_req[blocker]
                continue
            here = self.poses.get(blocker)
            if at is not None and here is not None and math.dist(here[:2], at) > MAKE_WAY_NEAR_M:
                del self.make_way_req[blocker]            # it has moved on meanwhile: no longer in the way
                continue
            if blocker not in idle or blocked not in self.poses or blocker not in self.poses or self.sectors is None:
                continue
            if fm is None and self.map_msg is not None:
                fm = self.extract(self.grid())
            target = None
            if fm is not None:
                route = [self.poses[blocked][:2], *([at] if at else []), tuple(goal[:2])]
                prefer = self.sectors.goal_mask(blocker, self.div_goal_margin_m) if in_region else None
                target = alloc.make_way_goal(fm, self.poses[blocker],
                                             [p[:2] for n, p in self.poses.items() if n != blocker], self.xp, route,
                                             prefer, self.blacklist.active(blocker, now))
            if target is None:
                target = sector_division.make_way_target(self.sectors, blocker, self.poses[blocker],
                                                         self.poses[blocked], goal, self.make_way_m,
                                                         keep_in_region=in_region)
            del self.make_way_req[blocker]
            if target is None:
                continue
            claim = self.registry.grant(blocker, target[:2], target, now, exclusive=False,
                                        radius=alloc.TRANSIT_RADIUS)
            if claim is None:
                self.counts['grants_refused_by_registry'] += 1
                continue
            self.make_way_ids[claim.ident] = blocker
            self.waits_for[blocked] = claim.ident
            self.counts['make_way_grants'] += 1
            msg = {'robot': blocker, 'id': claim.ident, 'goal': [round(v, 3) for v in target],
                   'centroid': [round(v, 2) for v in target[:2]], 'gain_m2': 0.0, 'cost': 0.0, 'lease_s': alloc.LEASE_S,
                   'kind': 'make_way', 'for': blocked}
            self.assign_pub.publish(String(data=json.dumps(msg)))
            self.note(event='make_way_grant', **msg)
            idle = [r for r in idle if r != blocker]
        moving = {c.ident for c in self.registry.claims.values()}
        self.waits_for = {r: ident for r, ident in self.waits_for.items() if ident in moving}
        return [r for r in idle if r not in self.waits_for]

    def dispatch_visits(self, idle, cands, fm, now, reach):
        """Visit order (owner 2026-12-21; helpers2 run: 'band 2, left' / 'band 3, left' 97-99 % mapped, never entered,
        never DONE, robot 5 looped until the time limit). An idle robot whose working region is open, not stalled,
        not visited, after the start-up, and that has no frontier candidate this tick, gets one goal at the nearest
        reachable spot inside that region (alloc.visit_goal, div_goal_region_margin_m inside its borders), at most
        div_visit_tries per region. While a visit claim is active the region counts as having work (reach True), so
        it does not stall before the robot arrives. Returns the idle robots that got no visit goal."""
        active = {c.ident for c in self.registry.claims.values()}
        for ident, (_, k) in list(self.visit_ids.items()):
            if ident in active:
                reach[k] = True
        st = self.sectors
        if st.div_json is None or st.div_json.get('startup', False):
            return idle
        for robot in list(idle):
            k = st.working.get(robot)
            if (cands.get(robot) or k is None or k in st.done or k in getattr(st, 'stalled', {}) or k in st.visited
                    or self.visit_tries.get(k, 0) >= self.div_visit_tries or robot not in self.poses):
                continue
            if sector_division.in_region(*st.frame.uv(*self.poses[robot][:2]), st.region(k)):
                continue                                 # already inside: update() marks the region visited this tick
            mates = [(p[0], p[1]) for n, p in self.poses.items() if n != robot]
            target = alloc.visit_goal(fm, self.poses[robot], mates, self.xp,
                                      st.goal_mask(robot, self.div_goal_margin_m), self.blacklist.active(robot, now))
            if target is None:
                continue
            claim = self.registry.grant(robot, target[:2], target, now, exclusive=False, radius=alloc.TRANSIT_RADIUS)
            if claim is None:
                self.counts['grants_refused_by_registry'] += 1
                continue
            self.visit_ids[claim.ident] = (robot, k)
            self.visit_tries[k] = self.visit_tries.get(k, 0) + 1
            self.counts['visit_grants'] += 1
            reach[k] = True
            msg = {'robot': robot, 'id': claim.ident, 'goal': [round(v, 3) for v in target],
                   'centroid': [round(v, 2) for v in target[:2]], 'gain_m2': 0.0, 'cost': 0.0, 'lease_s': alloc.LEASE_S,
                   'kind': 'visit', 'region': k, 'region_name': st.region_names[k], 'try': self.visit_tries[k]}
            self.assign_pub.publish(String(data=json.dumps(msg)))
            self.note(event='visit_grant', **msg)
            idle = [r for r in idle if r != robot]
        return idle

    def check_beyond(self, fm):
        """From regions to cooperative allocation (strategy coop: every robot takes the best frontier for it, claims 3 m
        apart). The division knows one hall; what lies behind a door is found late, often inside a region that is already
        DONE (fastsim hall_rooms 2026-12-22: COMPLETED with 54.5 %)."""
        st = self.sectors
        if st.div_json is None or st.div_json.get('startup', False) or st.div_json.get('measuring'):
            return
        left = sector_division.work_beyond(self.frontier_m_by_region(fm), st.done, st.frontier_left, st.n,
                                           [k for r, k in st.working.items() if r not in self.health.unavailable],
                                           st.leader_job())
        if left is None:
            return
        self.cooperative = True
        self.counts['cooperative_from'] = {'t': round(self.now(), 1), 'frontier_m': round(left, 1),
                                           'regions_done': len(st.done), 'regions': st.n}
        self.note(event='cooperative', frontier_m=round(left, 1), regions_done=len(st.done))
        self.get_logger().info(f'the regions are finished and {left:.1f} m of frontier is left: cooperative exploration')

    def forgive(self, idle):
        """A robot that failed at a goal and has moved since (its own nudge, a make-way move) may try its black-listed goals
        and frontiers again: run n7_rel_r7 2026-12-22, robot1 wedged near a wall, freed itself, and got no goal for 110 s
        because its last frontier stayed black-listed until a success it could no longer have."""
        for robot in idle:
            at = self.failed_at.get(robot)
            if at is not None and math.dist(at, self.poses[robot][:2]) > health.MOVED_M:
                self.failed_at.pop(robot)
                self.key_blacklist.clear(robot)
                self.blacklist.clear(robot)

    def dispatch_nudges(self, idle, cands, now):
        """Idle robots of an open region that got no candidate for NUDGE_IDLE_TICKS ticks creep ahead a little (camera team,
        fastsim rgbd_hall 2026-12-22: robots 6 and 7 idle for 534 s with a map from before the column left). Returns the
        idle robots that got no nudge."""
        st = self.sectors
        if st.div_json is None or st.div_json.get('startup', False):
            return idle
        for robot in list(idle):
            k = st.working.get(robot)
            if cands.get(robot):
                self.idle_ticks[robot], self.nudges_left[robot] = 0, NUDGE_TRIES
                continue
            if k is None or k in st.done:
                continue
            self.idle_ticks[robot] = self.idle_ticks.get(robot, 0) + 1
            left = self.nudges_left.get(robot, NUDGE_TRIES)
            # somebody else is at work in this region: its scans open the way, and a creeping robot only gets in its way
            # (run n7_rel_r8 2026-12-22: robot6 crept into robot1's lane, both stood there for the last 50 s)
            served = any(st.working.get(r) == k for r in self.registry.claims if r != robot)
            if self.idle_ticks[robot] < NUDGE_IDLE_TICKS or left <= 0 or served:
                continue
            if self.nudge(robot, 1, now):
                self.idle_ticks[robot], self.nudges_left[robot] = 0, left - 1
                idle = [r for r in idle if r != robot]
        return idle

    def free_walled_in(self, idle, cands, fm, now):
        """Cooperative phase: a robot that can reach no goal cell at all from its place on the map creeps to the freer side.
        Run n4_rgbd_c9 2026-12-22: position drift had drawn nearby objects a second time, on top of robot4 and 0.15 m beside
        robot2; both got no goal for the last 450 s with 12 and more frontiers left. Returns the idle robots left."""
        if not any(g >= alloc.MIN_GAIN_M2 for g in fm.gain_m2):
            return idle
        for robot in list(idle):
            if cands.get(robot):
                self.idle_ticks[robot], self.nudges_left[robot] = 0, NUDGE_TRIES
                continue
            self.idle_ticks[robot] = ticks = self.idle_ticks.get(robot, 0) + 1
            if self.nudges_left.get(robot, NUDGE_TRIES) <= 0:
                if ticks < WALLED_IN_PAUSE:
                    continue
                self.nudges_left[robot] = NUDGE_TRIES
            if ticks < WALLED_IN_TICKS:
                continue
            mates = [(p[0], p[1]) for n, p in self.poses.items() if n != robot]
            if alloc.can_reach_a_goal(fm, self.poses[robot], mates, self.xp):
                continue                                 # it could drive: there is just no work for it now
            g = fm.grid
            way = escape_direction(fm.clearance, g.res, (g.ox, g.oy), self.poses[robot], self.xp.corridor_clearance) or 1
            if self.nudge(robot, way, now):
                self.idle_ticks[robot] = 0
                self.nudges_left[robot] = self.nudges_left.get(robot, NUDGE_TRIES) - 1
                idle = [r for r in idle if r != robot]
        return idle

    # ------------------------------------------------------------ picture round
    def on_views(self, msg):
        old, self.views = self.views, dict(json.loads(msg.data), heard=self.now())
        aisles = [[*o['from'], o['x'], o['y'], o['gain'], o['open']] for o in self.views.get('aisles', [])]
        if aisles != (old or {}).get('noted'):               # else a replay of the run cannot know them
            self.note(event='aisles', aisles=aisles)
        self.views['noted'] = aisles
        self.needless = {i: self.needless.get(i, 0) + 1 for i, gain in self.views.get('still', []) if gain < NEEDLESS_FACETS}

    @staticmethod
    def view_key(offer):
        return round(offer['x'] / 0.5), round(offer['y'] / 0.5), round(math.degrees(offer['yaw']) / 30.0) % 12

    def open_views(self):
        """The offered places that have not been given VIEW_TRIES times: [(key, offer)]."""
        v = self.views
        if not self.view_round or self.view_over or v is None or self.now() - v['heard'] > VIEWS_SILENT_S:
            return []
        keys = [self.view_key(o) for o in v['offers']]
        return [(k, o) for k, o in zip(keys, v['offers'], strict=True) if (self.aisle_open(o) if 'from' in o else self.view_tries.get(k, 0) < VIEW_TRIES)]

    def aisle_open(self, offer) -> bool:
        """Nobody has driven through this narrow aisle yet, and it is worth another try."""
        return sum(n for o, n, _ in self.passed if alloc.same_aisle(o, offer)) < PASS_TRIES

    def aisle_free(self, offer, now) -> bool:
        """No robot is in this narrow aisle or on its way to it, and the last one that was blocked there is PASS_FREE_S ago."""
        return not (any(alloc.same_aisle(p.offer, offer) for p in self.passing.values())
                    or any(now < t for o, _, t in self.passed if alloc.same_aisle(o, offer)))

    def view_limits(self, robot, offers, now):
        """[m] per offered place [(key, offer)]: the longest way with which this robot still gets it. A teammate that can be there on a way VIEW_NEARER_M
        shorter goes instead, for VIEW_LEAVE_S. n7_fast3 2026-12-25: robot7 was sent 26 m to a corner, robot3 stood 3 m from it and had been
        free for 4 s; 9 of 26 photo trips were like that. A teammate in a narrow aisle does not count: nobody knows when it will be out."""
        self.view_left = {k: t for k, t in self.view_left.items() if now - t < VIEW_LEFT_S}
        goals, skip = {r: c.goal for r, c in self.registry.claims.items()}, {*self.passing, *self.health.unavailable}
        return [math.inf if now - self.view_left.get((robot, k), now) >= VIEW_LEAVE_S else
                VIEW_DETOUR * alloc.way_of_nearest_mate((*o.get('from', (o['x'], o['y'])), o['yaw']), robot, self.poses, goals, skip) + VIEW_NEARER_M
                for k, o in offers]

    def end_pass(self, robot, how):
        """out: done. gave up: never got in, or the robot is lost; around: it took a way outside; blocked: a teammate was in the way; looked: it was in as
        far as it could see, or could not get out at the far end; held: teammates kept the floor in front of it."""
        go = self.passing.pop(robot)
        tries = {'gave up': 1.0, 'around': 1.0, 'blocked': PASS_BLOCKED}.get(how, PASS_TRIES)
        self.passed.append((go.offer, tries, self.now() + (PASS_FREE_S if how == 'blocked' else 0.0)))
        self.counts.setdefault('aisles', {})
        self.counts['aisles'][how] = self.counts['aisles'].get(how, 0) + 1
        self.note(event='aisle_end', robot=robot, how=how, via=go.offer['via'], end=[go.offer['x'], go.offer['y']], driven_m=round(go.far, 1))

    def dispatch_pass(self, idle, now):
        """A robot in a narrow aisle gets its next goal there before anything else, with what the map shows now. Returns the other idle robots."""
        for robot in [r for r in idle if r in self.passing]:
            go, v = self.passing[robot], self.views
            if now - go.since > PASS_HOLD_S:
                self.end_pass(robot, 'held')
                continue
            if v is not None and v['t'] > go.since:
                go.update(v.get('aisles', []))
            elif now - go.since < PASS_WAIT_S:
                idle = [r for r in idle if r != robot]                # the map does not show yet what it sees from here
                continue
            goal, offer = go.goal(self.poses[robot]), go.offer
            if goal is None and now - go.since < PASS_WAIT_S and go.no_way is None:
                idle = [r for r in idle if r != robot]                # the next list may show more: the map is a little behind the robot
                continue
            goal = goal or go.on(self.poses[robot])
            if goal is None or go.closed(goal):
                self.end_pass(robot, 'looked')
                continue
            # n7_ware_v2 2026-12-25: robot3 looked from 2.4 m away at a frontier near robot5, which was refused its way on 46 times; after 45 s the aisle was
            # given up for the whole team. What counts is where the others go
            claim = None if self.registry.goal_near(goal, robot) else \
                self.registry.grant(robot, goal[:2], goal, now, exclusive=False, radius=alloc.TRANSIT_RADIUS)
            if claim is None:
                self.counts['grants_refused_by_registry'] += 1        # a teammate goes there: again in the next tick
            else:
                self.view_ids[claim.ident] = self.view_key(offer)
                msg = {'robot': robot, 'id': claim.ident, 'goal': [round(v, 3) for v in goal], 'centroid': offer['at'], 'gain_m2': 0.0,
                       'cost': round(math.dist(goal[:2], self.poses[robot][:2]), 2), 'lease_s': alloc.LEASE_S, 'kind': 'view', 'facets': offer['gain']}
                self.assign_pub.publish(String(data=json.dumps(msg)))
                self.note(event='aisle_on', **msg)
            idle = [r for r in idle if r != robot]
        return idle

    def dispatch_views(self, idle, cands, fm, now):
        """Robots with nothing left to explore take pictures of what has not been seen from enough sides (views.py). The offered place with
        the most facets per metre of way, kept free of the other claims. A robot that still explores does so only for many facets close to it
        (view_near_m), before it drives on. Returns the idle robots that got none."""
        offers = self.open_views()
        for robot in self.names:
            nothing = robot in idle and not cands.get(robot)
            self.view_wait[robot] = self.view_wait.get(robot, 0) + 1 if nothing else 0
            self.free_ticks[robot] = self.free_ticks.get(robot, 0) + 1 if nothing else 0
        ranked, first = 0, self.first_photo_places(idle, cands, fm, offers, now) if self.joint and offers else None
        if not offers:
            self.no_tour = None
        offers = [(k, o) for k, o in offers if first is None or k not in self.too_late]
        for robot in sorted(idle, key=lambda r: -self.view_wait[r]):
            if not offers or ranked >= VIEW_PER_TICK:
                break
            waits, near = self.view_wait[robot] >= VIEW_IDLE_TICKS, self.view_near if cands.get(robot) else 0.0
            if not waits and near <= 0:
                continue
            free = [(k, o) for k, o in offers if not self.registry.owner_near((o['x'], o['y']), ignore=robot)
                    and not ('from' in o and (self.registry.owner_near(o['from'], ignore=robot) or not self.aisle_free(o, now)))]
            near_enough = [(k, o) for k, o in free if o['gain'] >= self.view_per_m * self.real_way(robot, k, 0.0, now)]       # of those it has planned a way to
            too_far, free = len(free) - len(near_enough), near_enough
            if near:
                here = self.poses[robot]
                free = [(k, o) for k, o in free if o['gain'] >= VIEW_NEAR_FACETS and math.dist((o['x'], o['y']), here[:2]) <= near]
                if not free:
                    continue
            elif first is not None and now - self.photo_wait.setdefault(robot, now) < TOUR_LEAVE_S:
                free = [(k, o) for k, o in free if k == first.get(robot)]
                if not free:
                    continue                             # a teammate comes past there
            ranked += 1
            planned = first is not None and [k for k, _ in free] == [first.get(robot)]       # what it is worth was weighed for the whole team
            mates, left = [(p[0], p[1]) for n, p in self.poses.items() if n != robot], []
            best = alloc.view_goal(fm, self.poses[robot], mates, self.xp, [o for _, o in free], VIEW_AT_M, VIEW_HEAD_START_M,
                                   self.blacklist.active(robot, now), 0.0 if planned else self.view_per_m,
                                   None if planned else self.view_limits(robot, free, now), left,
                                   self.driven.of_mates(robot, fm.grid) if self.view_taken_cost > 0 else None, self.view_taken_cost) if free else None
            for i in left:
                self.view_left.setdefault((robot, free[i][0]), now)
            if near and (best is None or best[2] > near):
                continue                                 # it explores on
            run_up = False
            if best is None:
                turn = [(k, o) for k, o in free if self.run_ups.get(k, 0) < VIEW_RUN_UPS]
                best = alloc.run_up_goal(fm, self.poses[robot], mates, self.xp, [o for _, o in turn], self.blacklist.active(robot, now)) if turn else None
                if best is None and planned:
                    self.photo_vain[robot, free[0][0]] = now             # it cannot get there: a teammate's, in the next plan
                if best is None:
                    self.view_wait[robot] = 0            # the others first; its turn comes again
                    if self.quiet is not None and self.views['t'] > self.quiet and not left and len(free) + too_far == len(offers):
                        self.view_none.setdefault(robot, now)            # asked with the pictures of all: waiting will not change it
                    continue
                run_up, free = True, turn
            (key, offer), goal, way = free[best[0]], best[1], best[2]
            go = None
            if 'from' in offer and not run_up:
                go = alloc.AislePass(offer, line_up=any(alloc.same_aisle(o, offer) for o, *_ in self.passed))      # the direct way did not work
                goal = go.goal()
            claim = self.registry.grant(robot, goal[:2], goal, now, radius=alloc.TRANSIT_RADIUS)
            if claim is None:
                self.counts['grants_refused_by_registry'] += 1
                continue
            self.view_ids[claim.ident] = None if run_up else key
            self.photo_wait.pop(robot, None)
            if go is not None:
                self.passing[robot] = go
            tries, count = (self.run_ups, 'view_run_ups') if run_up else (self.view_tries, 'view_grants')
            tries[key] = tries.get(key, 0) + 1
            self.counts[count] = self.counts.get(count, 0) + 1
            self.counts['view_grants_near'] = self.counts.get('view_grants_near', 0) + bool(near)
            msg = {'robot': robot, 'id': claim.ident, 'goal': [round(v, 3) for v in goal], 'centroid': offer['at'], 'gain_m2': 0.0,
                   'cost': round(way, 2), 'lease_s': alloc.LEASE_S, 'kind': 'view', 'facets': offer['gain']}
            if not run_up and go is None:
                msg['way_max'] = round(self.real_way(robot, key, way, now) + DETOUR_M, 1)
            self.assign_pub.publish(String(data=json.dumps(msg)))
            self.note(event='run_up' if run_up else 'view_grant', **msg, ready=self.views['ready'], possible=self.views['possible'])
            idle = [r for r in idle if r != robot]
            offers = [(k, o) for k, o in offers if k != key]
        return idle

    def view_report(self, exploring, now):
        """Keeps the mission open while places are offered, and ends the round when it no longer helps: no 1 % of progress during
        VIEW_STALL_GOALS goals per robot or view_slow_s seconds, nobody can reach what is left (offline mission 2026-12-24: the last pictures at
        578 s, the robots stood until 893 s and would have for longer), no place is worth its way for anybody, all stand and the planner has seen a map
        with everything in it, or view_time_s after the last frontier was given to a robot."""
        v, done = self.views, sum(self.counts['view_results'].values())
        if v is not None and v['ready'] >= self.view_mark[0] + max(1, 0.01 * v['possible']):
            self.view_mark, self.view_gained = (v['ready'], done), now
        if exploring:
            self.view_since = None
        elif self.view_since is None:
            self.view_since = now
        if exploring or self.registry.claims or self.passing:
            self.quiet = None
        elif self.quiet is None:
            self.quiet, self.view_none = now, {}
        if self.quiet is None or not self.open_views():
            self.view_stuck = None
        elif self.view_stuck is None:
            self.view_stuck = now
        if not self.view_over:
            if self.view_stuck is not None and (now - self.view_stuck > VIEW_STUCK_S or self.nobody_can() and not self.gaps_left):
                self.view_over = 'nobody can reach the rest'
            elif self.joint and self.quiet is not None and self.no_tour is not None and self.view_since is not None and not self.gaps_left \
                    and v['t'] - max(self.quiet, self.no_tour) > MAP_LAG_S:
                self.view_over = 'not worth the way'
            elif self.nothing_taken(now):
                self.view_over = 'nobody has anything to do'
            elif done - self.view_mark[1] >= VIEW_STALL_GOALS * len(self.names):
                self.view_over = 'no progress'
            elif self.view_since is not None and now - max(self.view_since, self.view_gained) > self.view_slow and not self.passing:
                self.view_over = 'too slow'
            elif self.view_since is not None and now - self.view_since > self.view_time:
                self.view_over = 'time'
            if self.view_over:
                self.note(event='view_round_over', why=self.view_over)
                self.get_logger().info(f'picture round over: {self.view_over}')
        left = len(self.open_views())
        # the planner has not answered yet, or not since the last picture was taken
        waiting = not self.view_over and (self.elapsed(now) < VIEWS_SILENT_S if v is None else
                                          v['t'] < self.view_last + 1.0 and now - self.view_last < VIEWS_SILENT_S
                                          or self.gaps_left > 0 and self.view_since is not None and now - self.view_since < VIEW_STUCK_S)
        self.report['candidates'] += max(left, int(waiting), len(self.passing))      # a robot in an aisle waits for the next map without a claim
        # nobody has had anything to do for VIEW_REST_S: the mission need not wait COMPLETION_TICKS more for a rest that nobody can reach
        nothing = self.view_over is not None and self.quiet is not None and now - self.quiet > VIEW_REST_S and self.report['candidates'] == 0
        self.report['all_done'] = bool((self.report['all_done'] or nothing) and not left and not waiting and not self.passing)
        self.report['quiet_s'] = round(now - self.quiet, 1) if self.quiet is not None else 0.0
        self.report['views'] = {'left': left, **({} if v is None else {k: v[k] for k in ('ready', 'possible', 'facets', 'pictures')})}
        self.counts['views'] = dict(self.report['views'], over=self.view_over)

    def nudge(self, robot, direction, now, far=False):
        """One short creep (explorer NUDGE) ahead (1) or back (-1), as a goal of kind 'nudge'. far: back as far as the robot's map is free
        (logic.BACK_OUT_M). False: it holds a claim."""
        here = self.poses[robot]
        claim = self.registry.grant(robot, here[:2], here, now, exclusive=False, radius=alloc.TRANSIT_RADIUS)
        if claim is None:
            return False
        self.nudge_ids[claim.ident] = robot
        msg = {'robot': robot, 'id': claim.ident, 'goal': [round(v, 3) for v in here],
               'centroid': [round(v, 2) for v in here[:2]], 'gain_m2': 0.0, 'cost': 0.0, 'lease_s': alloc.LEASE_S,
               'kind': 'nudge', 'direction': direction, 'far': far}
        self.assign_pub.publish(String(data=json.dumps(msg)))
        self.note(event='nudge_grant', **msg)
        return True

    def call_off(self, fm):
        """Release exploration claims whose frontier is gone for GONE_TICKS ticks: somebody else has mapped it, or it was seen on the way.
        Run n7_real_all1 2026-12-22: the map was complete at 620 s, robot7 drove on to its goal until 644 s, the mission ended at 660 s.
        When the picture round is over and nothing is left to explore, also the drives to its last places and out of a teammate's way (offline 2026-12-25:
        up to 66 s); a robot in a narrow aisle drives out of it first."""
        if self.strategy != 'sector_division':
            return
        special = (self.visit_ids, self.make_way_ids, self.measure_ids, self.nudge_ids, self.convoy_ids, self.view_ids)
        now, there = self.now(), [f.centroid for f, g in zip(fm.frontiers, fm.gain_m2, strict=False) if g >= alloc.MIN_GAIN_M2]
        over = self.view_over is not None and (not any(g >= alloc.MIN_GAIN_M2 for g in self.work_gains(fm)) or self.nobody_explores())
        for robot, c in list(self.registry.claims.items()):
            if over and robot not in self.passing and (c.ident in self.view_ids or c.ident in self.make_way_ids):
                self.view_ids.pop(c.ident, None)
                self.make_way_ids.pop(c.ident, None)
                self.gone[c.ident] = GONE_TICKS
            elif any(c.ident in s for s in special) or any(math.dist(c.centroid, f) <= GONE_RADIUS_M for f in there):
                self.gone.pop(c.ident, None)
                continue
            self.gone[c.ident] = self.gone.get(c.ident, 0) + 1
            if self.gone[c.ident] >= GONE_TICKS:
                self.gone.pop(c.ident)
                self.take_back(robot, c, now, 'GONE')

    def call_off_photos(self, now):
        """A robot on its way to a photo that teammates have taken meanwhile is free again. Recorded Gazebo runs of 2026-12-25 to 27: 8 of 94 trips, for up to
        22 s. Not the run-up to a place, and not in a narrow aisle: that one is driven through."""
        for robot, c in list(self.registry.claims.items()):
            key = self.view_ids.get(c.ident)
            if key is not None and robot not in self.passing and self.needless.get(c.ident, 0) >= NEEDLESS_TICKS:
                self.view_ids.pop(c.ident)
                self.view_tries[key] = self.view_tries.get(key, 1) - 1           # it was not tried
                self.take_back(robot, c, now, 'PHOTOGRAPHED')

    def take_back(self, robot, c, now, why):
        self.registry.release(robot)
        self.counts['released'][why] = self.counts['released'].get(why, 0) + 1
        self.assign_pub.publish(String(data=json.dumps({'robot': robot, 'cancel': c.ident})))
        self.note(event='called_off', robot=robot, id=c.ident, centroid=c.centroid, held_s=round(now - c.granted, 1), why=why)

    def nobody_can(self) -> bool:
        """Every robot was asked since the last goal ended, with a list of places that knows the last picture, and none can reach one."""
        return all(r in self.view_none for r in self.names if r not in self.health.unavailable)

    def nothing_taken(self, now) -> bool:
        """Nobody has had a goal for VIEW_QUIET_S although the list of places knows what was seen last, and every robot was asked for the gaps."""
        if self.quiet is None or self.view_since is None or self.views is None:
            return False
        asked = not self.gaps_left or all(self.gap_asked.get(r, -math.inf) >= self.quiet for r in self.names if r not in self.health.unavailable)
        return asked and now - self.quiet > VIEW_QUIET_S and self.views['t'] - self.quiet > MAP_LAG_S

    def exploring(self) -> bool:
        """Somebody is on the way to unknown floor."""
        special = (self.visit_ids, self.make_way_ids, self.measure_ids, self.nudge_ids, self.convoy_ids, self.view_ids, self.gap_ids)
        return any(not any(c.ident in s for s in special) for c in self.registry.claims.values())

    def nobody_explores(self) -> bool:
        """There is unknown floor, but none that a robot can go to: nobody is on the way to any, and the free robots have found nothing for
        VIEW_IDLE_TICKS ticks. n7_fast3 2026-12-25: 0.6 m of the inside of a rack, seen between its beams, kept the last drive alive for 35 s."""
        free = [r for r in self.names if r not in self.registry.claims and r not in self.health.unavailable and r not in self.passing]
        return bool(free) and all(self.view_wait.get(r, 0) >= VIEW_IDLE_TICKS for r in free) and not self.exploring()

    def work_gains(self, fm):
        """Gain per frontier, 0 for one that is given up (two goals reached for it and it is still there): no robot is sent to it
        any more, so it is no work left in its region. Run n7_factory_w1 2026-12-22: three such specks at shelf edges kept
        'band 3, right' open until the mission ended with 7 of 8 regions. Other strategies: unchanged."""
        if self.strategy != 'sector_division':
            return fm.gain_m2
        return [0.0 if self.sup.is_exhausted(k) else g for g, k in zip(fm.gain_m2, fm.keys, strict=False)]

    def given_up(self, fm, region):
        """Length [m] and places [x, y] of the given-up frontiers of a region: listed in the checklist (owner 2026-12-22)."""
        gone = [f for f, k, g in zip(fm.frontiers, fm.keys, fm.gain_m2, strict=False)
                if g >= alloc.MIN_GAIN_M2 and self.sup.is_exhausted(k) and self.sectors.sector_of(*f.centroid) == region]
        return {'given_up_m': round(sum(f.size_m for f in gone), 2),
                'given_up_at': [[round(v, 1) for v in f.centroid] for f in gone]}

    def frontier_m_by_region(self, fm):
        """Total frontier length [m] per region id this tick (frontier centroid inside the region; the allocator's
        frontiers, >= min_frontier_size, with gain >= MIN_GAIN_M2: the same frontiers that count as work in
        sectors.filter, so a region is never held open by one that no robot would be sent to). 'Fully scanned' = 0
        (owner 2026-12-21 evening)."""
        out, gains = {k: 0.0 for k in range(self.sectors.n)}, self.work_gains(fm)
        for i, f in enumerate(fm.frontiers):
            if gains[i] < alloc.MIN_GAIN_M2:
                continue
            k = self.sectors.sector_of(*f.centroid)
            if k is not None:
                out[k] += f.size_m
        return out

    def unknown_by_region(self):
        """Unknown area (m2) per region id on the latest /map; called only when a robot is dispatched."""
        m = self.map_msg
        data = np.asarray(m.data, np.int8).reshape(m.info.height, m.info.width)
        rows, cols = np.nonzero(data < 0)
        res = m.info.resolution
        xs = m.info.origin.position.x + (cols + 0.5) * res
        ys = m.info.origin.position.y + (rows + 0.5) * res
        return sector_division.unknown_by_region_id(self.sectors, xs, ys, res * res)

    def publish_sectors(self):
        s = self.sectors
        self.sector_pub.publish(String(data=json.dumps({'working': s.working, 'done': sorted(s.done),
                                                        'stalled': sorted(getattr(s, 'stalled', {})),
                                                        'empty_ticks': s.empty, 't': round(self.now(), 2)})))

    def publish_view(self, fm):
        if fm is None:
            return
        rows, markers = [], MarkerArray()
        for i, f in enumerate(fm.frontiers):
            owner = next((r for r, c in self.registry.claims.items()
                          if math.hypot(c.centroid[0] - f.centroid[0], c.centroid[1] - f.centroid[1])
                          < self.claim_radius), '')
            rows.append({'centroid': [round(v, 2) for v in f.centroid], 'size_m': round(f.size_m, 2),
                         'gain_m2': round(fm.gain_m2[i], 1), 'owner': owner,
                         'observed_area': fm.gain_m2[i] < alloc.MIN_GAIN_M2})
            mk = Marker()
            mk.header.frame_id, mk.header.stamp = 'map', self.get_clock().now().to_msg()
            mk.ns, mk.id, mk.type, mk.action = 'frontiers', i, Marker.SPHERE, Marker.ADD
            mk.pose.position.x, mk.pose.position.y, mk.pose.position.z = f.centroid[0], f.centroid[1], 0.2
            mk.pose.orientation.w = 1.0
            mk.scale.x = mk.scale.y = mk.scale.z = 0.5 if owner else 0.3
            r, g, b = self.colours[self.names.index(owner)] if owner else (0.75, 0.75, 0.75)
            mk.color = ColorRGBA(r=r, g=g, b=b, a=0.95 if owner else 0.5)
            mk.lifetime.sec = 3
            markers.markers.append(mk)
        self.list_pub.publish(String(data=json.dumps(rows)))
        self.marker_pub.publish(markers)

    def publish_claims(self):
        """RViz check of the claim radius and of stale releases: per active claim a ring of claim_radius around the
        goal and around the frontier centroid, a line goal -> centroid and a label with id and current gain."""
        now, stamp, arr = self.now(), self.get_clock().now().to_msg(), MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        k = 0

        def marker(kind, colour, width=0.05):
            nonlocal k
            mk = Marker()
            mk.header.frame_id, mk.header.stamp = 'map', stamp
            mk.ns, mk.id, mk.type, mk.action = 'claims', k, kind, Marker.ADD
            mk.pose.orientation.w = 1.0
            mk.scale.x = mk.scale.y = mk.scale.z = width
            mk.color = ColorRGBA(r=colour[0], g=colour[1], b=colour[2], a=0.9)
            k += 1
            arr.markers.append(mk)
            return mk

        def ring(x, y, r, colour):
            mk = marker(Marker.LINE_STRIP, colour)
            mk.points = [Point(x=x + r * math.cos(a), y=y + r * math.sin(a), z=0.05)
                         for a in (2 * math.pi * j / 48 for j in range(49))]

        for robot, c in self.registry.claims.items():
            col = self.colours[self.names.index(robot)]
            radius = self.claim_radius if c.radius is None else c.radius
            ring(c.goal[0], c.goal[1], radius, col)
            ring(c.centroid[0], c.centroid[1], radius, col)
            ln = marker(Marker.LINE_LIST, col, 0.04)
            ln.points = [Point(x=c.goal[0], y=c.goal[1], z=0.05), Point(x=c.centroid[0], y=c.centroid[1], z=0.05)]
            tx = marker(Marker.TEXT_VIEW_FACING, (1.0, 1.0, 1.0), 0.45)
            tx.pose.position.x, tx.pose.position.y, tx.pose.position.z = c.goal[0], c.goal[1], 0.8
            g = self.claim_gain.get(robot)
            tx.text = f'{robot} #{c.ident}' + ('' if g is None else f' gain {g:.1f} m2')
        self.stale_marks = [(t, p) for t, p in self.stale_marks if now - t < 15.0]
        for _, (x, y) in self.stale_marks:
            mk = marker(Marker.LINE_LIST, (1.0, 0.0, 0.0), 0.12)
            mk.points = [Point(x=x - 0.6, y=y - 0.6, z=0.1), Point(x=x + 0.6, y=y + 0.6, z=0.1),
                         Point(x=x - 0.6, y=y + 0.6, z=0.1), Point(x=x + 0.6, y=y - 0.6, z=0.1)]
        self.claim_pub.publish(arr)

    def write(self):
        if self.strategy == 'sector_division' and self.sectors is not None:
            self.counts['region_compliance'] = self.sectors.compliance_report()
        data = dict(self.counts, params=self.params, working_tick_time=alloc.timing(self.tick_ms),
                    phase_time={k: alloc.timing(v) for k, v in self.phase_ms.items()},
                    active_claims={r: {'id': c.ident, 'centroid': c.centroid}
                                   for r, c in self.registry.claims.items()})
        path = os.path.join(self.out_dir, 'allocator.json')
        with open(path + '.tmp', 'w') as fh:
            json.dump(data, fh, indent=1)
        os.replace(path + '.tmp', path)


def main():
    rclpy.init()
    try:
        rclpy.spin(Allocator())
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
