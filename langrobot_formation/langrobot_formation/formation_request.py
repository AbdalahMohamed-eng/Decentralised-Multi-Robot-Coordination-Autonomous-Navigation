"""ConfigureFormation request <-> catalogue parameters (pure Python; works on any object with the request
fields, so it is unit-tested without ROS). Every array and number is validated here before anything is built."""
import math

from langrobot_formation import formation_catalog as fc

FLOATS = ('spacing', 'longitudinal_spacing', 'lateral_spacing', 'angle_deg', 'radius', 'team_distance', 'scale',
          'min_clearance')
INTS = ('rows', 'columns', 'size', 'leader_slot', 'arm_front', 'arm_rear', 'arm_left', 'arm_right', 'center_robot')
MAX_AHEAD = 10.0                                  # [m] transition anchor in front of the leader


def _finite(name, v):
    v = float(v)
    if not math.isfinite(v):
        raise fc.FormationError(f'{name} = {v} is not a finite number')
    return v


def to_spec(req):
    """(formation name, params dict, anchor_ahead or None) from a request; raises FormationError."""
    name = str(getattr(req, 'formation', '')).strip()
    if not name:
        raise fc.FormationError('no formation given (formation_cli list shows the catalogue)')
    t = fc.resolve(name)
    params = {}
    for k in FLOATS:
        v = _finite(k, getattr(req, k))
        if v != 0.0:
            params[k] = v
    o = _finite('orientation_deg', getattr(req, 'orientation_deg'))
    if o != 0.0:
        params['orientation_deg'] = o
    for k in INTS:
        v = int(getattr(req, k))
        if v != -1:
            if v < 0:
                raise fc.FormationError(f'{k} = {v}: use -1 for the default')
            params[k] = v
    for k in ('team_sizes', 'empty_cells'):
        vals = [int(v) for v in getattr(req, k)]
        if vals:
            params[k] = vals
    xs, ys = [float(v) for v in req.custom_x], [float(v) for v in req.custom_y]
    yaws, teams = [float(v) for v in req.custom_yaw], [str(v) for v in req.custom_teams]
    if xs or ys or yaws or teams:
        if t.name != 'custom':
            raise fc.FormationError(f'custom_x / custom_y / custom_yaw / custom_teams are only for the custom '
                                    f'formation, not {t.name}')
        if len(xs) != len(ys):
            raise fc.FormationError(f'custom_x has {len(xs)} values, custom_y {len(ys)}')
        if yaws and len(yaws) != len(xs):
            raise fc.FormationError(f'custom_yaw has {len(yaws)} values for {len(xs)} positions')
        if teams and len(teams) != len(xs):
            raise fc.FormationError(f'custom_teams has {len(teams)} labels for {len(xs)} positions')
        for k, v in enumerate(xs + ys + yaws):
            _finite('custom coordinate', v)
        params['positions'] = [[x, y] + ([yaws[i]] if yaws else []) for i, (x, y) in enumerate(zip(xs, ys))]
        if teams:
            params['teams'] = teams
    elif t.name == 'custom':
        raise fc.FormationError('the custom formation needs custom_x / custom_y (formation_cli custom --file ...)')
    ahead = _finite('anchor_ahead_m', getattr(req, 'anchor_ahead_m', -1.0))
    if ahead == -1.0:
        ahead = None
    elif not 0.0 <= ahead <= MAX_AHEAD:
        raise fc.FormationError(f'anchor_ahead_m = {ahead} outside [0, {MAX_AHEAD}] (or -1 = automatic)')
    return t.name, params, ahead


def fill_request(req, name, params, action=0, anchor_ahead=None):
    """Write catalogue parameters into a request object (CLI side). Unknown keys raise FormationError."""
    req.action, req.formation = int(action), str(name)
    for k in FLOATS:
        setattr(req, k, 0.0)
    req.orientation_deg = 0.0
    for k in INTS:
        setattr(req, k, -1)
    req.anchor_ahead_m = -1.0 if anchor_ahead is None else float(anchor_ahead)
    for k, v in params.items():
        if k in FLOATS or k == 'orientation_deg':
            setattr(req, k, float(v))
        elif k in INTS:
            setattr(req, k, int(v))
        elif k in ('team_sizes', 'empty_cells'):
            setattr(req, k, [int(x) for x in v])
        elif k == 'positions':
            req.custom_x = [float(q[0]) for q in v]
            req.custom_y = [float(q[1]) for q in v]
            req.custom_yaw = [float(q[2]) for q in v] if v and all(len(q) == 3 for q in v) else []
            if any(len(q) == 3 for q in v) and not all(len(q) == 3 for q in v):
                raise fc.FormationError('give a yaw for every custom position or for none')
        elif k == 'teams':
            req.custom_teams = [str(x) for x in v]
        else:
            raise fc.FormationError(f'unknown parameter {k}')
    return req


def shape_to_response(shape, res):
    res.level, res.drivable, res.drive_reason = shape.level, bool(shape.drivable), shape.drive_reason
    res.slot_x = [float(q.x) for q in shape.slots]
    res.slot_y = [float(q.y) for q in shape.slots]
    res.slot_yaw = [float(q.yaw) for q in shape.slots]
    res.slot_team = [q.team for q in shape.slots]
    res.problems = [txt for _, txt in shape.problems]
    return res
