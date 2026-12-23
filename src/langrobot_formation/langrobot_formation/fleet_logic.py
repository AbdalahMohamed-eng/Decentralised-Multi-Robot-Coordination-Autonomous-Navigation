"""Swarm-level software stop and fleet health (pure Python, unit-tested in test/test_fleet.py).

NOT A SAFETY-RATED FUNCTION. This is an ordinary software stop over ordinary ROS 2 topics. A
physical robot additionally needs a hardware emergency stop that removes drive power
independently of any computer or network (docs/hardware/LANGROBOT_REAL_ROBOT_READINESS.md).

SafetyAuthority  (one, in fleet_monitor) owns the latched swarm state and broadcasts it; the
                 broadcast doubles as the heartbeat.
                   estop                    -> ESTOP   (from any state)
                   hold (fault)             -> HELD    (from RUN)
                   reset <operator>         -> HELD    (only from ESTOP, only without blockers)
                   resume <operator> <code> -> RUN     (only from HELD, current code, no blockers)
                 The code is a procedural guard against accidental resumption. It is NOT
                 authentication: securing the topics needs SROS 2 and network isolation.
StopGate         (one per robot, inside the ultrasonic supervisor) decides locally whether the
                 robot may move. Any stop, including loss of the heartbeat, latches; it is
                 released only by an explicit operator resume (a higher counter from the same
                 authority instance). A restored network or restarted authority never resumes
                 motion by itself.
FleetHealth      keeps every robot's state and LAST KNOWN POSE. A silent robot is never removed:
                 its pose is marked stale and carries a position uncertainty.
"""
import math
import secrets
from dataclasses import dataclass, field

RUN, ESTOP, HELD = 'RUN', 'ESTOP', 'HELD'

HEALTHY = 'HEALTHY'
DEGRADED = 'DEGRADED'
COMMUNICATION_LOST = 'COMMUNICATION_LOST'
LOCALISATION_INVALID = 'LOCALISATION_INVALID'
SENSOR_FAILURE = 'SENSOR_FAILURE'
MOTOR_FAILURE = 'MOTOR_FAILURE'
EMERGENCY_STOPPED = 'EMERGENCY_STOPPED'
RECOVERING = 'RECOVERING'
ROBOT_STATES = (HEALTHY, DEGRADED, COMMUNICATION_LOST, LOCALISATION_INVALID, SENSOR_FAILURE,
                MOTOR_FAILURE, EMERGENCY_STOPPED, RECOVERING)


def encode_state(state, instance, counter, reason=''):
    return f'{state}|{instance}|{counter}|{reason}'


def decode_state(text):
    state, instance, counter, reason = text.split('|', 3)
    if state not in (RUN, ESTOP, HELD):
        raise ValueError(f'unknown safety state {state!r}')
    return state, instance, int(counter), reason


class SafetyAuthority:

    def __init__(self, instance, code_source=None):
        self.instance, self.state, self.counter, self.reason = str(instance), RUN, 0, ''
        self._new_code = code_source or (lambda: secrets.token_hex(2))
        self.code = ''
        self.last_refusal = ''

    def estop(self, reason='operator'):
        self.state, self.reason, self.code = ESTOP, reason, ''

    def hold(self, reason):
        if self.state == RUN:
            self.state, self.reason, self.code = HELD, reason, self._new_code()

    def _refuse(self, why):
        self.last_refusal = why
        return False

    def reset(self, operator, blockers=()):
        if self.state != ESTOP:
            return self._refuse(f'reset refused: state is {self.state}')
        if not operator:
            return self._refuse('reset refused: operator name required')
        if blockers:
            return self._refuse('reset refused: ' + '; '.join(blockers))
        self.state, self.reason, self.code = HELD, f'reset by {operator}: waiting for resume', self._new_code()
        return True

    def resume(self, operator, code, blockers=()):
        if self.state != HELD:
            return self._refuse(f'resume refused: state is {self.state}' +
                                (' (reset first)' if self.state == ESTOP else ''))
        if not operator or code != self.code:
            return self._refuse('resume refused: operator name and the current resume code required')
        if blockers:
            return self._refuse('resume refused: ' + '; '.join(blockers))
        self.state, self.reason, self.code, self.counter = RUN, '', '', self.counter + 1
        return True

    def message(self):
        return encode_state(self.state, self.instance, self.counter, self.reason)


class StopGate:

    def __init__(self, require_heartbeat=True, timeout=0.6):
        self.require, self.timeout = require_heartbeat, timeout
        self.rx = None
        self.state = self.instance = None
        self.counter = 0
        self.reason = ''
        self.latch = None                # reason of a latched stop
        self.ref = None                  # (instance, counter) a resume must exceed

    def _latch(self, why):
        self.latch, self.ref = why, None

    def estop(self, why='emergency stop topic'):
        """Direct E-stop input: acts at once, independent of the authority."""
        self._latch(why)
        if self.instance is not None:
            self.ref = (self.instance, self.counter)

    def on_state(self, text, now):
        state, instance, counter, reason = decode_state(text)
        if self.instance is not None and instance != self.instance and self.latch is None:
            self._latch('safety authority restarted or duplicated')
        self.state, self.instance, self.counter, self.reason, self.rx = state, instance, counter, reason, now
        if state != RUN and self.latch is None:
            self._latch(f'{state}: {reason}')
        if self.latch is not None:
            if self.ref is None or self.ref[0] != instance:
                self.ref = (instance, counter)
            elif state == RUN and counter > self.ref[1]:
                self.latch = self.ref = None

    def blocked(self, now):
        """None if the robot may move, else the reason."""
        if self.require:
            if self.rx is None:
                return self.latch or 'waiting for the safety authority'
            if now - self.rx > self.timeout and (self.latch is None or not self.latch.startswith('heartbeat')):
                self._latch('heartbeat lost')
        return self.latch


# FollowerState / SafetyStatus codes (kept numeric: this module has no ROS imports)
F_WAITING, F_TRACKING, F_HOLDING, F_COMM_LOST, F_SAFETY_STOP, F_ASSEMBLING, F_RECOVERING, F_NOT_LOCALIZED = range(8)
S_EMERGENCY_STOP, S_SENSOR_FAILURE = 3, 4


@dataclass
class FleetParams:
    lost_timeout: float = 1.0        # [s] no state or safety status -> communication lost
    stale_after: float = 0.3         # [s] pose older than this is marked stale
    recover_time: float = 2.0        # [s] a returned robot must stay good this long
    latch_time: float = 0.8          # [s] a robot stays stopped while the swarm runs -> hold
    lag_limit: float = 1.2           # [m] a follower this far behind its slot is DEGRADED
    motor_cmd: float = 0.08          # [m/s] commanded at least this much ...
    motor_still: float = 0.02        # [m/s] ... while odometry shows less than this ...
    motor_time: float = 2.0          # [s] ... for this long -> drive fault
    base_uncertainty: float = 0.05   # [m]
    max_speed: float = 0.45          # [m/s]
    stop_time: float = 0.6           # [s] local watchdogs stop a cut-off robot within this
    still_speed: float = 0.03        # [m/s] resume / reset require every robot slower than this


@dataclass
class RobotView:
    state_rx: float = None           # last FollowerState (followers) / LeaderState (leader)
    status: int = F_WAITING
    along_error: float = 0.0
    cross_error: float = 0.0
    slot: int = 0
    pose: tuple = None               # last known (x, y, yaw) in the map frame
    pose_rx: float = None
    safety_rx: float = None
    safety: int = 0
    front_ok: bool = True
    rear_ok: bool = True
    lidar_ok: bool = True
    has_lidar: bool = False
    latched: bool = False
    latch_reason: str = ''
    counter: int = 0
    instance: str = ''               # supervisor process instance
    odom_rx: float = None
    speed: float = 0.0
    cmd: float = 0.0
    cmd_rx: float = None
    stuck_since: float = None
    motor_fault: str = ''            # latched until the operator clears it
    restarted: bool = False
    armed: bool = False              # has been seen complete at least once
    in_formation: bool = False       # follower has reported TRACKING / HOLDING
    state: str = RECOVERING
    bad: bool = False
    good_since: float = None

    def new_instance(self, instance):
        if self.instance and instance != self.instance:
            self.restarted = True
        self.instance = instance


INTACT, WAITING, REFORMING, DEGRADED_OP, FORMATION_HOLD = 'INTACT', 'WAITING', 'REFORMING', 'DEGRADED', 'HOLD'


@dataclass
class IntegrityParams:
    max_lag: float = 1.2             # [m] along-path distance behind the slot: maximum separation
    max_gap: float = 2.0             # [m] centre distance between consecutive slots (nominal 0.8)
    blocked_time: float = 0.5        # [s] a stop condition this long -> the leader waits
    clear_time: float = 1.0          # [s] condition gone this long before moving on
    block_timeout: float = 20.0      # [s] blocked longer: no longer "temporary" -> operator
    rejoin_lag: float = 0.3          # [m] every follower this close to its slot ...
    rejoin_cross: float = 0.25       # [m] ... and to the path -> formation intact again
    reform_timeout: float = 60.0     # [s] reforming longer than this -> operator
    allow_degraded: bool = False     # mission policy: may the leader go on without a detached TAIL?
    degraded_after: float = 5.0      # [s] wait this long before degrading
    degraded_max_detached: int = 1   # at most this many tail robots may be left behind
    degraded_max_travel: float = 3.0  # [m] leader travel limit while degraded -> operator


@dataclass
class Member:
    """One follower as seen by the integrity policy."""
    name: str
    slot: int
    stop: str = ''                   # active stop condition ('' = none)
    lag: float = 0.0
    cross: float = 0.0
    gap: float = 0.0                 # centre distance to the robot in the slot ahead
    expected_gap: float = 0.8        # distance the active formation asks for


class FormationIntegrity:
    """INTACT -> WAITING (leader waits) -> REFORMING (leader still waits until the column has
    closed up) -> INTACT. A blockage that outlasts block_timeout -> HOLD (operator). With
    allow_degraded, a blocked tail may be left behind for a bounded leader distance. Robot FAILURES
    (silent, motor, localisation, sensors) are not handled here: they hold the swarm at once."""

    def __init__(self, params=None):
        self.p = params or IntegrityParams()
        self.reset()

    def reset(self):
        self.state, self.reason, self.detached = INTACT, '', []
        self.t_episode = self.t_state = None
        self._since, self._clear = {}, None
        self.travel0 = 0.0

    def operator_resume(self, now):
        """After a FORMATION_HOLD: start a fresh waiting episode; nothing is assumed fixed."""
        if self.state != INTACT:
            self._go(WAITING, now, 'resumed by operator: verifying the formation')
            self.t_episode, self.detached = now, []

    def _go(self, state, now, reason=''):
        self.state, self.reason, self.t_state, self._clear = state, reason, now, None

    def _persisting(self, name, cond, now):
        if not cond:
            self._since.pop(name, None)
            return False
        return now - self._since.setdefault(name, now) >= self.p.blocked_time

    def _held_clear(self, cond, now):
        if not cond:
            self._clear = None
            return False
        self._clear = now if self._clear is None else self._clear
        return now - self._clear >= self.p.clear_time

    def update(self, members, leader_travel, now):
        """-> (state, leader_wait_reason, hold_reason)."""
        p = self.p
        stopped = {m.name: m.stop for m in members if m.stop}

        def too_far(m):
            return m.gap > max(p.max_gap, m.expected_gap + p.max_lag)
        apart = {m.name: (f'{m.lag:.1f} m behind slot' if m.lag > p.max_lag else f'gap {m.gap:.1f} m')
                 for m in members if m.lag > p.max_lag or too_far(m)}
        trouble = dict(apart)
        trouble.update(stopped)
        bad = {n: why for n, why in trouble.items()
               if n not in self.detached and self._persisting(n, True, now)}
        for m in members:
            if m.name not in trouble:
                self._since.pop(m.name, None)
        text = '; '.join(f'{n} BLOCKED ({w})' for n, w in sorted(bad.items()))
        if self.state == INTACT:
            if bad:
                self.t_episode = now
                self._go(WAITING, now, text)
        elif self.state == WAITING:
            self.reason = text or self.reason
            still = [m for m in members if m.stop]
            if self._held_clear(not still, now):
                self._go(REFORMING, now, 'blockage cleared: waiting for the column to close up')
            elif now - self.t_episode >= p.block_timeout:
                self._go(FORMATION_HOLD, now, f'persistent blockage > {p.block_timeout:.0f} s: {self.reason}')
            elif p.allow_degraded and now - self.t_episode >= p.degraded_after:
                tail = self._tail(members)
                if tail:
                    self.detached, self.travel0 = tail, leader_travel
                    self._go(DEGRADED_OP, now, f'degraded: leaving {", ".join(tail)} behind')
        elif self.state == REFORMING:
            if bad and any(m.stop for m in members if m.name in bad):
                # The episode clock keeps running: flapping cannot keep the leader waiting forever.
                self._go(WAITING, now, text)
            else:
                closed = all(not m.stop and m.lag <= p.rejoin_lag and abs(m.cross) <= p.rejoin_cross
                             for m in members)
                if self._held_clear(closed, now):
                    self.detached, self.t_episode = [], None
                    self._go(INTACT, now)
                elif now - self.t_state >= p.reform_timeout:
                    self._go(FORMATION_HOLD, now, f'formation not re-established within {p.reform_timeout:.0f} s')
        elif self.state == DEGRADED_OP:
            if bad:
                self._go(WAITING, now, text)
                self.detached, self.t_episode = [], now
            elif self._held_clear(all(not m.stop for m in members if m.name in self.detached), now):
                self.detached = []
                self._go(REFORMING, now, 'detached robot free again: waiting for it to rejoin')
            elif leader_travel - self.travel0 >= p.degraded_max_travel:
                self._go(FORMATION_HOLD, now, f'degraded travel limit {p.degraded_max_travel:.1f} m reached')
        wait = self.reason if self.state in (WAITING, REFORMING, FORMATION_HOLD) else ''
        return self.state, wait, (self.reason if self.state == FORMATION_HOLD else '')

    def _tail(self, members):
        """The stopped robots, if they are exactly the last k slots with k within the policy."""
        order = sorted(members, key=lambda m: m.slot)
        idx = [i for i, m in enumerate(order) if m.stop or m.lag > self.p.max_lag]
        if not idx or len(idx) > self.p.degraded_max_detached or idx != list(range(len(order) - len(idx), len(order))):
            return []
        return [order[i].name for i in idx]


@dataclass
class Assessment:
    faults: dict = field(default_factory=dict)    # robot -> reason: latched swarm hold
    leader_wait: str = ''                         # non-latching: leader waits for the column
    states: dict = field(default_factory=dict)    # robot -> one of ROBOT_STATES
    formation: str = INTACT
    detached: list = field(default_factory=list)


class FleetHealth:

    def __init__(self, leader, followers, params=None, integrity=None):
        self.p = params or FleetParams()
        self.leader = leader
        self.robots = {r: RobotView() for r in [leader] + list(followers)}
        self._latched_since = {}
        self.integrity = FormationIntegrity(integrity)
        self.expected_gaps = {}           # robot -> distance to the slot ahead in the active formation
        self.leader_travel = 0.0

    @property
    def all_armed(self):
        return all(v.armed for v in self.robots.values())

    def pose_report(self, name, now):
        """(pose, age_s, stale, uncertainty_m). The robot is never dropped; before its first
        pose the age is None (position unknown)."""
        v, p = self.robots[name], self.p
        if v.pose is None:
            return None, None, True, math.inf
        age = max(now - v.pose_rx, 0.0)
        stale = age > p.stale_after or v.status == F_NOT_LOCALIZED
        u = p.base_uncertainty
        if stale:
            u += p.max_speed * p.stop_time          # distance it may have covered before stopping
        return v.pose, age, stale, u

    def _classify(self, name, v, now, swarm_running):
        """-> (state, fault reason or '', escalate to a latched swarm hold)."""
        p = self.p
        if v.motor_fault:
            return MOTOR_FAILURE, v.motor_fault, True
        silent = [k for k, t in (('state', v.state_rx), ('safety supervisor', v.safety_rx))
                  if t is None or now - t > p.lost_timeout]
        if silent:
            return COMMUNICATION_LOST, 'no ' + ', '.join(silent), True
        if v.odom_rx is None or now - v.odom_rx > p.lost_timeout:
            v.motor_fault = 'drive interface: no odometry'
            return MOTOR_FAILURE, v.motor_fault, True
        driving = v.cmd_rx is not None and now - v.cmd_rx < 0.5 and abs(v.cmd) >= p.motor_cmd
        if driving and abs(v.speed) < p.motor_still:
            v.stuck_since = now if v.stuck_since is None else v.stuck_since
            if now - v.stuck_since >= p.motor_time:
                v.motor_fault = f'commanded {v.cmd:.2f} m/s, not moving'
                return MOTOR_FAILURE, v.motor_fault, True
        else:
            v.stuck_since = None
        # status 3 (leader) / 7 (follower) = not localised
        if v.status == (3 if name == self.leader else F_NOT_LOCALIZED) and \
                (name != self.leader or v.pose is not None):
            return LOCALISATION_INVALID, 'position estimate invalid', True
        if not v.front_ok or (v.has_lidar and not v.lidar_ok):
            return SENSOR_FAILURE, 'front ultrasonic' if not v.front_ok else 'LiDAR', True
        if not v.rear_ok:
            return SENSOR_FAILURE, 'rear ultrasonic (reverse refused)', False
        if not swarm_running or v.latched:
            return EMERGENCY_STOPPED, v.latch_reason, False
        if v.safety == S_EMERGENCY_STOP or (name != self.leader and v.status in (F_SAFETY_STOP, F_COMM_LOST)) or \
                (name != self.leader and v.in_formation and v.along_error > p.lag_limit) or \
                (v.state_rx is not None and now - v.state_rx > p.stale_after):
            return DEGRADED, '', False
        return HEALTHY, '', False

    def assess(self, now, swarm_running=True):
        p, out = self.p, Assessment()
        members = []
        for name, v in self.robots.items():
            if not v.armed:
                v.armed = all(t is not None and now - t <= p.lost_timeout
                              for t in (v.state_rx, v.safety_rx, v.odom_rx)) and \
                    v.status != (3 if name == self.leader else F_NOT_LOCALIZED) and v.front_ok and v.lidar_ok
                v.state = RECOVERING
                if v.armed:
                    v.state = HEALTHY
                out.states[name] = v.state
                continue
            state, why, escalate = self._classify(name, v, now, swarm_running)
            if escalate or state == SENSOR_FAILURE:
                v.bad, v.good_since = True, None
            elif v.bad:                      # returned: must stay good before it counts as healthy
                v.good_since = now if v.good_since is None else v.good_since
                if now - v.good_since < p.recover_time:
                    state = RECOVERING
                else:
                    v.bad = False
            v.state = out.states[name] = state
            if escalate:
                out.faults[name] = f'{state}: {why}'
                continue
            if v.restarted:
                out.faults[name] = 'RECOVERING: safety supervisor restarted'
            # A robot that stays stopped by its own latch while the swarm runs (missed heartbeats,
            # direct E-stop) can only be released by an operator resume, so hold the swarm.
            if swarm_running and v.latched:
                self._latched_since.setdefault(name, now)
                if now - self._latched_since[name] >= p.latch_time:
                    out.faults.setdefault(name, f'EMERGENCY_STOPPED: {v.latch_reason}')
            else:
                self._latched_since.pop(name, None)
            if name == self.leader:
                continue
            if v.status in (F_TRACKING, F_HOLDING):
                v.in_formation = True
            elif v.status in (F_ASSEMBLING, F_RECOVERING):
                v.in_formation = False           # the mission coordinator drives it
            if v.in_formation:
                stop = ('supervisor stop' if v.safety in (S_EMERGENCY_STOP, S_SENSOR_FAILURE) else
                        'follower stop' if v.status in (F_SAFETY_STOP, F_COMM_LOST) else '')
                members.append(Member(name, v.slot, stop, v.along_error, v.cross_error, self._gap(v),
                                      self.expected_gaps.get(name, 0.8)))
        if swarm_running:
            if not members:
                self.integrity.reset()          # no active formation (assembly / column backup)
            else:
                _, out.leader_wait, hold = self.integrity.update(members, self.leader_travel, now)
                if hold:
                    out.faults['formation'] = f'FORMATION: {hold}'
        out.formation = self.integrity.state
        out.detached = list(self.integrity.detached)
        return out

    def _gap(self, v):
        if v.pose is None:
            return 0.0
        ahead = next((o for n, o in self.robots.items()
                      if o is not v and (o.slot == v.slot - 1 if v.slot > 1 else n == self.leader)), None)
        if ahead is None or ahead.pose is None:
            return 0.0
        return math.hypot(v.pose[0] - ahead.pose[0], v.pose[1] - ahead.pose[1])

    def blockers(self, now):
        """Why a reset / resume must be refused (empty = allowed). Uses the last assessment."""
        out = []
        for name, v in self.robots.items():
            if not v.armed:
                out.append(f'{name} never reported complete health')
            elif v.state in (COMMUNICATION_LOST, LOCALISATION_INVALID, SENSOR_FAILURE, MOTOR_FAILURE, RECOVERING):
                out.append(f'{name} {v.state}')
            elif v.safety_rx is None or now - v.safety_rx > self.p.lost_timeout:
                out.append(f'{name} no fresh supervisor status')
            elif abs(v.speed) > self.p.still_speed:
                out.append(f'{name} still moving')
        return out

    def clear_fault(self, name):
        v = self.robots[name]
        v.motor_fault, v.stuck_since, v.restarted = '', None, False
