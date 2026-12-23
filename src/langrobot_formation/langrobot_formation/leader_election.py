"""PROTOTYPE (pure Python, unit-tested, NOT wired into the mission): safe leader replacement.

One authority (the coordinator) owns the leadership assignment. Every change of that assignment
increments an ``epoch``; robots obey a ``LeaderLease`` that rejects older epochs, rejects two
different leaders in one epoch, and expires when it is not renewed. A robot therefore never
follows two leaders, and a returning ex-leader cannot take over by itself.

Eligibility is decided from reported capability and health, never from the robot ID (the ID only
breaks exact score ties, to keep the choice reproducible).

Arbiter states:
  ACTIVE         the assigned leader is eligible
  NO_LEADER      leader lost; waiting ``confirm_time`` (rejects short drop-outs)
  PROPOSED       a replacement is selected but NOT yet leading: it must be verified
  SAFE_STOP      no eligible candidate: the swarm stays stopped, operator intervention required
"""
from dataclasses import dataclass

ACTIVE, NO_LEADER, PROPOSED, SAFE_STOP = 'ACTIVE', 'NO_LEADER', 'PROPOSED', 'SAFE_STOP'


@dataclass
class Candidate:
    robot_id: int
    healthy: bool = True              # no active fault (motor, compute, safety supervisor)
    comm_age: float = 0.0             # [s] since the last heartbeat from this robot
    localization_std: float = 0.0     # [m] 1-sigma position uncertainty
    lidar_ok: bool = False
    navigation_ready: bool = False    # planner / controller stack running and verified
    battery: float = None             # state of charge 0..1, None = not reported
    stationary: bool = True


@dataclass
class ElectionPolicy:
    max_comm_age: float = 0.5
    max_localization_std: float = 0.10
    min_battery: float = 0.30
    require_battery_report: bool = True
    confirm_time: float = 1.0         # [s] leader must be ineligible this long before replacement
    verify_timeout: float = 10.0      # [s] a proposal not verified in time is discarded


def ineligible_reasons(c, p):
    out = []
    if not c.healthy:
        out.append('fault')
    if c.comm_age > p.max_comm_age:
        out.append('communication')
    if c.localization_std > p.max_localization_std:
        out.append('localization')
    if not c.lidar_ok:
        out.append('no working LiDAR')
    if not c.navigation_ready:
        out.append('navigation not ready')
    if c.battery is None:
        if p.require_battery_report:
            out.append('battery unknown')
    elif c.battery < p.min_battery:
        out.append('battery low')
    return out


def score(c, p):
    """Higher is better; only meaningful for eligible candidates."""
    battery = c.battery if c.battery is not None else p.min_battery
    return battery - c.localization_std / p.max_localization_std * 0.5 - c.comm_age / p.max_comm_age * 0.25


def select(candidates, p, exclude=()):
    ok = [c for c in candidates if c.robot_id not in exclude and not ineligible_reasons(c, p)]
    return max(ok, key=lambda c: (score(c, p), -c.robot_id)).robot_id if ok else None


class LeadershipArbiter:

    def __init__(self, leader_id, policy=None):
        self.p = policy or ElectionPolicy()
        self.leader_id, self.epoch, self.state = leader_id, 1, ACTIVE
        self.proposed = None
        self.t_lost = self.t_proposed = None
        self.rejected = set()          # proposals that failed verification in this outage
        self.reasons = []

    def update(self, candidates, now):
        """Advance the state machine. ``candidates``: every robot currently known."""
        by_id = {c.robot_id: c for c in candidates}
        if self.state == ACTIVE:
            c = by_id.get(self.leader_id)
            self.reasons = ['missing'] if c is None else ineligible_reasons(c, self.p)
            if self.reasons:
                self.epoch += 1        # revoke at once: no robot keeps following the old leader
                self.leader_id, self.state, self.t_lost = None, NO_LEADER, now
                self.rejected = set()
            return self.state
        if self.state == NO_LEADER:
            if now - self.t_lost < self.p.confirm_time:
                return self.state
            return self._propose(candidates, now)
        if self.state == PROPOSED:
            c = by_id.get(self.proposed)
            if c is None or ineligible_reasons(c, self.p) or now - self.t_proposed > self.p.verify_timeout:
                self.rejected.add(self.proposed)
                return self._propose(candidates, now)
        return self.state              # SAFE_STOP is left only by operator_reset()

    def _propose(self, candidates, now):
        self.proposed = select(candidates, self.p, self.rejected)
        self.state = SAFE_STOP if self.proposed is None else PROPOSED
        self.t_proposed = now
        return self.state

    def verify(self, robot_id, all_stationary):
        """Commit a proposal: only the proposed robot, and only while the swarm stands still."""
        if self.state != PROPOSED or robot_id != self.proposed or not all_stationary:
            return False
        self.epoch += 1
        self.leader_id, self.proposed, self.state = robot_id, None, ACTIVE
        return True

    def operator_reset(self, now):
        if self.state == SAFE_STOP:
            self.state, self.t_lost, self.rejected = NO_LEADER, now, set()

    def assignment(self):
        """What the coordinator broadcasts (leader_id None = nobody leads, followers stop)."""
        return {'epoch': self.epoch, 'leader_id': self.leader_id, 'state': self.state}


class LeaderLease:
    """Robot-side view of the assignment: which leader may be followed right now."""

    def __init__(self, timeout=0.5):
        self.timeout = timeout
        self.epoch, self.leader_id, self.rx = 0, None, None
        self.conflict = False

    def receive(self, epoch, leader_id, now):
        if epoch < self.epoch:
            return False               # stale authority (e.g. a partitioned old coordinator)
        if epoch == self.epoch and self.rx is not None and leader_id != self.leader_id:
            self.conflict = True       # split brain: follow nobody until a newer epoch
            return False
        if epoch > self.epoch:
            self.conflict = False
        self.epoch, self.leader_id, self.rx = epoch, leader_id, now
        return not self.conflict

    def leader(self, now):
        if self.conflict or self.rx is None or now - self.rx > self.timeout:
            return None
        return self.leader_id
