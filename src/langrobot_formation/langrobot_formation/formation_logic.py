"""Formation transition state machine (pure Python, no ROS). It owns the slot OFFSETS; it never
commands a motor: followers track the offsets, the leader is driven by Nav2, and every command still
passes the safety supervisors.

Increment 2: forward-only transitions that change distances along the path only. Formations with side
lanes are validated and assigned but refused for motion.

  FORMATION_ACTIVE -> COMMAND_RECEIVED -> VALIDATING -> PLANNING -> TRANSITIONING -> ALIGNING
      -> FORMATION_VERIFICATION -> FORMATION_ACTIVE
  rejected command: stays in the previous resting state, with the reason
  TRANSITIONING / ALIGNING / FORMATION_VERIFICATION
      -> TRANSITION_FAILED  (timeout: swarm hold requested)
      -> SAFE_STOP          (swarm not RUN: offsets frozen) -> after operator resume: TRANSITION_FAILED;
                             only a new command moves anything
"""
import math
from dataclasses import dataclass

from langrobot_formation.formation_geometry import FormationError, assign, build, reorder_conflicts, segment_clearance

CURRENT_FORMATION = 'CURRENT_FORMATION'
COMMAND_RECEIVED, VALIDATING, PLANNING = 'COMMAND_RECEIVED', 'VALIDATING', 'PLANNING'
TRANSITIONING, ALIGNING, VERIFICATION = 'TRANSITIONING', 'ALIGNING', 'FORMATION_VERIFICATION'
ACTIVE, FAILED, SAFE_STOP = 'FORMATION_ACTIVE', 'TRANSITION_FAILED', 'SAFE_STOP'
MOVING_STATES = (TRANSITIONING, ALIGNING, VERIFICATION)
BUSY_STATES = (COMMAND_RECEIVED, VALIDATING, PLANNING) + MOVING_STATES


@dataclass
class TransitionParams:
    ramp_rate: float = 0.12          # [m/s] change of a follower's distance behind the leader
    position_tolerance: float = 0.15  # [m]
    still_speed: float = 0.02        # [m/s]
    verify_time: float = 2.0         # [s] in position and standing still
    align_timeout: float = 60.0      # [s]
    ramp_timeout_factor: float = 3.0
    leader_extra: float = 0.6        # [m] leader travel beyond the largest increase in distance
    min_clearance: float = 0.69      # [m] slot distance during a transition


@dataclass
class Observation:
    """What the manager knows at one instant."""
    swarm_run: bool
    ready: str = ''                  # why a NEW command cannot be accepted ('' = ready)
    leader_travel: float = 0.0       # [m] monotonic
    speeds: dict = None              # robot id -> speed
    errors: dict = None              # follower id -> (along error, cross error) vs its current offsets
    history: float = 6.0             # [m] of leader path available behind the leader


class FormationTransition:

    def __init__(self, robot_ids=(1, 2, 3, 4, 5, 6, 7), params=None):
        self.p = params or TransitionParams()
        self.ids = tuple(robot_ids)
        self.leader = self.ids[0]
        self.reset_to_column()
        self.request_id = 0
        self.requested = 0
        self.hold_request = ''

    def reset_to_column(self, spacing=0.8, slots=None):
        order = slots or {r: k for k, r in enumerate(self.ids)}
        self.offsets = {r: (spacing * order[r], 0.0) for r in self.ids}
        self.slots = dict(order)
        self.current = 0
        self.state, self.reason = ACTIVE, ''
        self.start = self.target = None

    def reset_to(self, follower_offsets, formation_id=0):
        """Adopt given offsets {follower id: (s, d)}; slots are numbered front to back."""
        offsets = {self.leader: (0.0, 0.0)}
        offsets.update({r: (float(s), float(d)) for r, (s, d) in follower_offsets.items()})
        order = sorted(offsets, key=lambda r: (offsets[r][0], -offsets[r][1], r))
        self.reset_to_column(slots={r: k for k, r in enumerate(order)})
        self.offsets, self.current = offsets, formation_id

    def command(self, formation_id, params, obs):
        """-> (accepted, reason). Accepting authorises the motion of this one transition."""
        self.request_id += 1
        self.requested = formation_id
        if self.state in BUSY_STATES:
            return self._reject('a transition is already running')
        if self.state == SAFE_STOP or not obs.swarm_run:
            return self._reject('the swarm is stopped: reset / resume first')
        if obs.ready:
            return self._reject(obs.ready)
        try:
            shape = build(formation_id, params)
            slots = assign(shape, self.offsets, self.leader)
        except FormationError as ex:
            return self._reject(str(ex))
        target = {r: (shape.slots[k].s, shape.slots[k].d) for r, k in slots.items()}
        if shape.has_lanes or any(abs(d) > 1e-6 for _, d in self.offsets.values()):
            return self._reject(f'{shape.name} is valid, but formations with side lanes are not implemented yet')
        if reorder_conflicts(self.offsets, target):
            return self._reject('robots would have to pass each other; not supported by a moving transition')
        if segment_clearance(self.offsets, target) < min(self.p.min_clearance, shape.min_distance):
            return self._reject('robots would come too close during the transition')
        if shape.depth > obs.history:
            return self._reject(f'needs {shape.depth:.1f} m of leader path, {obs.history:.1f} m available')
        grow = max(target[r][0] - self.offsets[r][0] for r in self.ids)
        self.leader_distance = grow + self.p.leader_extra if grow > 0.02 else 0.0
        self.shape, self.slots, self.start, self.target = shape, slots, dict(self.offsets), target
        self.state, self.reason = COMMAND_RECEIVED, f'{shape.name} accepted'
        return True, self.reason

    def _reject(self, why):
        self.reason = f'REJECTED: {why}'
        return False, why

    def leader_goal(self):
        """Straight distance the leader has to drive for the accepted transition [m]."""
        return self.leader_distance if self.state in (COMMAND_RECEIVED, VALIDATING, PLANNING) else 0.0

    def abort(self, why):
        self.state, self.reason, self.hold_request = FAILED, why, why

    def update(self, obs, now):
        """Advance one step; returns the offsets {robot id: (s, d)} to publish."""
        if self.state in BUSY_STATES and not obs.swarm_run:
            self.state, self.reason = SAFE_STOP, 'swarm stopped during the transition: offsets frozen'
        if self.state == SAFE_STOP:
            if obs.swarm_run:
                self.state, self.reason = FAILED, 'interrupted by a swarm stop: send the formation command again'
            return self.offsets
        if self.state == COMMAND_RECEIVED:
            self.state = VALIDATING
        elif self.state == VALIDATING:
            self.state = PLANNING
        elif self.state == PLANNING:
            change = max(math.dist(self.start[r], self.target[r]) for r in self.ids)
            self.deadline = now + 30.0 + self.p.ramp_timeout_factor * change / self.p.ramp_rate
            self.t_last = now
            # A larger distance behind the leader is asked for at once: the forward-only follower
            # just waits until the leader has opened that much room. (Ramping it let followers creep
            # ahead of their final slot, which they can never reverse back into.)
            for r in self.ids:
                if self.target[r][0] > self.offsets[r][0]:
                    self.offsets[r] = self.target[r]
            self.state = TRANSITIONING
        elif self.state == TRANSITIONING:
            # Smaller distances are ramped, so no follower ever appears far behind its slot.
            dt, self.t_last = max(now - self.t_last, 0.0), now
            done = True
            for r in self.ids:
                s, d = self.offsets[r]
                s -= min(max(s - self.target[r][0], 0.0), self.p.ramp_rate * dt)
                self.offsets[r] = (s, d)
                done &= abs(self.target[r][0] - s) < 1e-3
            if done:
                self.state, self.deadline = ALIGNING, now + self.p.align_timeout
            elif now > self.deadline:
                self.abort('offsets could not reach the target')
        elif self.state in (ALIGNING, VERIFICATION):
            ok = obs.errors is not None and len(obs.errors) == len(self.ids) - 1 and \
                all(math.hypot(*e) <= self.p.position_tolerance for e in obs.errors.values()) and \
                obs.speeds is not None and all(abs(v) <= self.p.still_speed for v in obs.speeds.values())
            if self.state == ALIGNING and ok:
                self.state, self.t_ok = VERIFICATION, now
            elif self.state == VERIFICATION and not ok:
                self.state = ALIGNING
            elif self.state == VERIFICATION and now - self.t_ok >= self.p.verify_time:
                self.current, self.state = self.requested, ACTIVE
                self.reason = f'{self.shape.name} verified'
            if self.state in (ALIGNING, VERIFICATION) and now > self.deadline:
                bad = [r for r, e in (obs.errors or {}).items() if math.hypot(*e) > self.p.position_tolerance]
                self.abort(f'robot(s) {bad or "?"} did not reach their slot')
        return self.offsets
