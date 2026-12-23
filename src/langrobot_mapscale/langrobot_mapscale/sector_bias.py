"""Fading sector bias for strategy:=sector_bias (pure, no ROS).

strategy:=sector keeps every robot inside the angular sector that the formation leader gave it: a hard partition
(langrobot_mapscale.sectors, help-mode switching after sector_done_ticks). strategy:=sector_bias uses the SAME leader
plan (sectors.plan, /team/sectors) only as a starting preference: a frontier outside the robot's sector costs extra, and
the extra fades linearly to zero, after which allocation is exactly the coop allocation on the merged map.

    penalty [m of path cost] = weight(t) * outside(frontier)
    weight(t) = bias_m * max(0, 1 - t / fade_s)       t = sim seconds since the team start (/team/start)
    outside   = 0 inside the robot's sector; beyond its edge, the angle past the edge divided by the largest possible
                angle past the edge (pi - width / 2), so 1 = straight opposite the sector centre. Bearings are measured
                from the formation centre and the leader's heading, as in sectors.sector_index.

Nothing is removed: a frontier outside the sector is still offered, only ranked later, so a robot whose sector has no
reachable frontier takes work elsewhere at once (no sector_done wait, no help-mode switch). The penalty is added to the
cost that alloc.rank returns (path cost - gain_weight * gain), before alloc.assign, so claims, black-lists, the claim
radius and every safety layer are unchanged. Uses only the start poses (the one documented prior).

Origin: research plan of 2026-12-20 ("LangRobot map merging and overlap plan", Phase 3): use the leader's direction as
a decaying cost term rather than a hard boundary (Wu et al. 2007 add the distance to a robot's region as a cost term;
Wurm et al. 2008 use a stay-in-segment discount). No paper evaluates this for a formation start. The defaults below are
starting values to tune in Gazebo, NOT measured.
"""
import math

from sectors import sector_centres, wrap

# [m of path cost] at t = 0 for a frontier straight opposite the robot's sector. PLANNED, not measured: about the length
# of the 7-robot start column (config/start_layouts.yaml 'formation': 6 gaps x 2.7 m = 16.2 m), so at the start an
# opposite frontier loses to an own-sector frontier that is up to ~20 m longer to reach.
DEFAULT_BIAS_M = 20.0
# [sim s] from the team start until the bias is zero. PLANNED, not measured: about the time to 50 % coverage at n=7 in
# validation_logs/20261218/comparison.md (71-84 sim s; FACTORY world, not the warehouse), rounded up.
DEFAULT_FADE_S = 120.0


def weight(elapsed_s: float, bias_m: float, fade_s: float) -> float:
    """Bias weight [m] after elapsed_s sim seconds since the team start: bias_m at or before the start, falling
    linearly to 0 at fade_s, 0 afterwards."""
    if bias_m < 0.0:
        raise ValueError(f'sector_bias_m must be >= 0, not {bias_m}')
    if fade_s <= 0.0:
        raise ValueError(f'sector_fade_s must be > 0, not {fade_s}')
    if elapsed_s <= 0.0:
        return float(bias_m)
    return float(bias_m) * max(0.0, 1.0 - elapsed_s / fade_s)


def outside_fraction(x: float, y: float, frame: tuple, n: int, sector: int) -> float:
    """How far point (x, y) (map frame) lies outside sector `sector` of n: 0 inside (edges included), 1 straight
    opposite the sector centre. One robot (n = 1) has the whole plane: always 0."""
    if n <= 1:
        return 0.0
    cx, cy, heading = frame
    if math.hypot(x - cx, y - cy) < 1e-9:
        return 0.0                                  # sectors.sector_index puts the centre in sector 0; no penalty
    width = 2.0 * math.pi / n
    rel = wrap(math.atan2(y - cy, x - cx) - heading)
    past = abs(wrap(rel - sector_centres(n)[sector])) - width / 2.0
    if past <= 0.0:
        return 0.0
    return min(1.0, past / (math.pi - width / 2.0))


class SectorBias:
    """The leader's plan as a fading preference. plan_ = sectors.plan(...) as published on /team/sectors."""

    def __init__(self, plan_: dict, bias_m: float = DEFAULT_BIAS_M, fade_s: float = DEFAULT_FADE_S):
        weight(0.0, bias_m, fade_s)                 # validates both values
        self.bias_m, self.fade_s = float(bias_m), float(fade_s)
        self.n = int(plan_['n'])
        self.frame = (plan_['centre'][0], plan_['centre'][1], plan_['heading_rad'])
        self.robot_sector = dict(plan_['robot_sector'])

    def weight(self, elapsed_s: float) -> float:
        return weight(elapsed_s, self.bias_m, self.fade_s)

    def faded(self, elapsed_s: float) -> bool:
        """True once the bias no longer changes any cost."""
        return self.weight(elapsed_s) == 0.0

    def penalties(self, robot: str, centroids: list, elapsed_s: float) -> list:
        """Penalty [m] per frontier centroid [(x, y), ...] for this robot. A robot without a sector gets none."""
        w, s = self.weight(elapsed_s), self.robot_sector.get(robot)
        if w == 0.0 or s is None:
            return [0.0] * len(centroids)
        return [w * outside_fraction(c[0], c[1], self.frame, self.n, s) for c in centroids]

    def apply(self, robot: str, ranked: dict, centroids: list, elapsed_s: float) -> tuple:
        """ranked = alloc.rank output {frontier index: (cost, goal)} -> (the same dict with cost + penalty,
        {frontier index: penalty}). Keys and goals are unchanged: no frontier is removed."""
        pen = self.penalties(robot, centroids, elapsed_s)
        return ({i: (cost + pen[i], goal) for i, (cost, goal) in ranked.items()},
                {i: pen[i] for i in ranked})
