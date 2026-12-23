"""The one place for the user parameters, limits and experiment constants of the formation assembly (ROS-free).

Everything that accepts a formation, a robot count or a spacing from a user goes through ``AssemblyRequest``.
A value outside its range raises ``ParameterError`` (the request is wrong); a valid request that does not fit in
the warehouse is NOT an error here: the planner reports it as INFEASIBLE with the reason."""
import math
import re
from dataclasses import asdict, dataclass

# --- user parameters
DEFAULT_ROBOTS, MIN_ROBOTS, MAX_ROBOTS = 7, 2, 7       # robots.yaml holds 7 identities
DEFAULT_SPACING_M = 0.8
# Spacing range = what the formation catalogue builds (owner decision 2026-12-19; before: (0, 10] m with a 0.53 m
# floor, where 0.53-0.70 and 3.0-10 m passed the CLI and came back INFEASIBLE from the catalogue).
MIN_SPACING_M = 0.70                                   # = formation_catalog.DEFAULT_MIN_CLEARANCE (centre distance)
MAX_SPACING_M = 3.0                                    # = formation_catalog.SP.hi (largest spacing parameter)
MIN_ROBOT_GAP_M = 0.30                                 # planner: smallest gap between two footprint discs
LAYOUTS, DEFAULT_LAYOUT = (1, 2, 3, 4, 5), 2
MAX_SEED = 2 ** 31 - 1
# --- when is a formation assembled (ground truth)
HOLD_S = 10.0                                          # every robot in tolerance for this long
POSITION_TOLERANCE_M = 0.15                            # = swarm_warehouse.yaml assembly.position_tolerance
YAW_TOLERANCE_RAD = 0.25                               # drivable formations (assembly.yaw_tolerance)
STATIC_YAW_TOLERANCE_RAD = 0.6                         # static formations (swarm_mission static_yaw_tolerance)

# formation -> (robot counts its geometry supports, why not fewer)
SUPPORTED_ROBOTS = {
    'column': (range(2, 8), ''),
    'row': (range(2, 8), ''),
    'two_teams': (range(3, 8), 'with 1 robot per team there are no neighbours for the spacing to apply to'),
    'double_column': (range(3, 8), 'two lanes side by side with a second row need at least 3 robots'),
    'v': (range(3, 8), 'the apex and two arms need at least 3 robots'),
    'wedge': (range(3, 8), 'the first two rows (1 + 2) need at least 3 robots'),
    'circle': (range(3, 8), 'a ring needs at least 3 robots'),
    'diamond': (range(4, 8), 'the first rhombus (1-2-1) needs at least 4 robots'),
    'cross': (range(5, 8), 'the centre and four arms need at least 5 robots'),
}
FORMATIONS = tuple(SUPPORTED_ROBOTS)


class ParameterError(ValueError):
    pass


def _number(name, value, kind):
    ok = not isinstance(value, bool) and isinstance(value, (int, float)) and math.isfinite(value)
    if not ok or (kind is int and value != int(value)):
        raise ParameterError(f'{name} must be {"a whole number" if kind is int else "a number"}, got {value!r}')
    return kind(value)


@dataclass(frozen=True)
class AssemblyRequest:
    """A validated request. ``seed`` is the positioning-noise seed (None = chosen per session and logged)."""
    formation: str
    robots: int = DEFAULT_ROBOTS
    spacing: float = DEFAULT_SPACING_M
    layout: int = DEFAULT_LAYOUT
    seed: 'int | None' = None

    def __post_init__(self):
        if self.formation not in SUPPORTED_ROBOTS:
            raise ParameterError(f'unknown formation {self.formation!r}; valid: {", ".join(FORMATIONS)}')
        n = _number('robots', self.robots, int)
        if not MIN_ROBOTS <= n <= MAX_ROBOTS:
            raise ParameterError(f'robots = {n} is outside {MIN_ROBOTS}..{MAX_ROBOTS}')
        allowed, why = SUPPORTED_ROBOTS[self.formation]
        if n not in allowed:
            raise ParameterError(f'{self.formation} cannot be built with {n} robots: {why} '
                                 f'(supported: {allowed[0]}..{allowed[-1]})')
        sp = _number('spacing', self.spacing, float)
        if not MIN_SPACING_M <= sp <= MAX_SPACING_M:
            raise ParameterError(f'spacing = {sp:g} m is outside [{MIN_SPACING_M:.2f}, {MAX_SPACING_M:.1f}] m '
                                 f'(the range the formation catalogue builds)')
        if _number('layout', self.layout, int) not in LAYOUTS:
            raise ParameterError(f'layout = {self.layout} is not one of {", ".join(map(str, LAYOUTS))}')
        if self.seed is not None and not 0 <= _number('seed', self.seed, int) <= MAX_SEED:
            raise ParameterError(f'seed = {self.seed} is outside 0..{MAX_SEED}')

    def catalogue_params(self):
        """Parameters of formation_catalog.build. ``spacing`` is the distance between neighbouring robots in every
        formation; on a circle that fixes the radius. two_teams keeps the catalogue gap (1.6 m) between teams."""
        if self.formation == 'circle':
            return {'radius': round(self.spacing / (2.0 * math.sin(math.pi / self.robots)), 4)}
        out = {'spacing': float(self.spacing)}
        if self.formation == 'cross' and self.robots != DEFAULT_ROBOTS:
            out['arm_rear'] = self.robots - 4          # centre + front + left + right are always present
        return out

    def to_dict(self):
        return dict(asdict(self), catalogue_params=self.catalogue_params())


def end_state(result):
    """One of START_FAILED / ASSEMBLY_FAILED / SAFETY_FAILURE / ASSEMBLED from a session's result.json
    (None = no result). INFEASIBLE is decided offline: no session is started."""
    if not result or not result.get('ready') or 'assembly' not in result:
        return 'START_FAILED'
    a = result['assembly']
    if a.get('collisions') or a.get('contacts') or result.get('violation') or \
            re.search(r'FROZEN: .*(separation|footprints are too close)', str(a.get('reason', ''))):
        return 'SAFETY_FAILURE'
    return 'ASSEMBLED' if a.get('status') == 'ASSEMBLED' else 'ASSEMBLY_FAILED'
