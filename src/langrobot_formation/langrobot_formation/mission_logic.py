"""Exploration supervision: decides between continuing, COMPLETED, RECOVERING and STUCK.

Pure Python (no ROS), unit-tested offline (test/test_recovery.py).

Two kinds of "no goal" must never be confused:
  * GENUINE EXHAUSTION: the frontier algorithm, ignoring every Nav2 failure, finds no frontier
    that is reachable, observable and safe for the column -> COMPLETED.
  * PLANNING BLOCKED: frontier goals exist, but Nav2 could not plan or drive to them from where
    the leader stands -> RECOVERING (column backup) or, if recovery is disabled or used up, STUCK.
Nav2 planning rejections and aborted navigations therefore only black-list goal AREAS until the
next success; they never mark a frontier as explored. A frontier counts as exhausted only after
the leader SUCCESSFULLY reached ``max_observations`` goals for it and it is still there (e.g.
a room seen only partly through a narrow door).
"""
from dataclasses import dataclass, field

GOAL, COMPLETED, RECOVER, STUCK = 'GOAL', 'COMPLETED', 'RECOVER', 'STUCK'


@dataclass
class ExplorationSupervisor:
    max_consecutive_failures: int = 8     # plan rejections + aborted goals in a row -> blocked
    max_recoveries_in_row: int = 3       # recoveries without a successful goal in between
    max_observations: int = 2            # successful goals per frontier before it is given up
    recovery_enabled: bool = True
    plan_blacklist: list = field(default_factory=list)   # goal areas to avoid until next success
    observed: dict = field(default_factory=dict)          # frontier key -> successful goals
    consecutive_failures: int = 0
    recoveries_in_row: int = 0
    recoveries_total: int = 0
    recoveries_failed: int = 0
    failed_goals: list = field(default_factory=list)      # every rejected / aborted goal (report)

    # ------------------------------------------------------------ events
    def on_plan_rejected(self, goal, reason):
        self.plan_blacklist.append(tuple(goal[:2]))
        self.failed_goals.append({'goal': [round(v, 2) for v in goal[:3]], 'result': 'REJECTED', 'reason': reason})
        self.consecutive_failures += 1

    def on_nav_result(self, goal, frontier_key, result):
        if result == 'SUCCEEDED':
            self.observed[frontier_key] = self.observed.get(frontier_key, 0) + 1
            self.plan_blacklist = []
            self.consecutive_failures = 0
            self.recoveries_in_row = 0
        else:
            self.plan_blacklist.append(tuple(goal[:2]))
            self.failed_goals.append({'goal': [round(v, 2) for v in goal[:3]], 'result': result})
            self.consecutive_failures += 1

    def on_recovery_finished(self, success):
        """Returns the next exploration state: 'EXPLORING' or 'STUCK'."""
        self.recoveries_total += 1
        if not success:
            self.recoveries_failed += 1
            return 'STUCK'
        self.recoveries_in_row += 1
        self.plan_blacklist = []           # the leader stands somewhere else now
        self.consecutive_failures = 0
        return 'EXPLORING'

    # ------------------------------------------------------------ decisions
    def is_exhausted(self, frontier_key):
        return self.observed.get(frontier_key, 0) >= self.max_observations

    def blocked(self):
        return self.consecutive_failures >= self.max_consecutive_failures

    def _blocked_action(self):
        if self.recovery_enabled and self.recoveries_in_row < self.max_recoveries_in_row:
            return RECOVER
        return STUCK

    def decide(self, goal_with_blacklist, goal_without_blacklist):
        """goal_with_blacklist: the frontier selection (avoiding failed goal areas) found a goal.
        goal_without_blacklist: the same selection ignoring every Nav2 failure found a goal."""
        if not goal_without_blacklist:
            return COMPLETED                  # verified: no reachable unexplored frontier left
        if goal_with_blacklist and not self.blocked():
            return GOAL
        return self._blocked_action()         # frontiers exist, Nav2 cannot get there

    def blocked_action(self):
        """Action when the failure counter alone says the leader is blocked."""
        return self._blocked_action()

    def summary(self):
        return {'recoveries_total': self.recoveries_total, 'recoveries_failed': self.recoveries_failed,
                'recoveries_in_row': self.recoveries_in_row, 'consecutive_failures': self.consecutive_failures,
                'failed_goals': self.failed_goals}
