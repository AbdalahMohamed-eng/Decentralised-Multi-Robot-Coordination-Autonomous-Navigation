"""Universal formation CLI (sub-commands of formation_cli; reference: docs/formations/CLI_REFERENCE.md).

Every argument is validated locally with the same catalogue code the formation manager uses BEFORE anything is
sent; an invalid request never reaches a robot. Exit codes: 0 success, 1 rejected / failed, 2 usage error.
"""
import argparse
import json
import math
import sys
import time

from langrobot_formation import formation_catalog as fc

# CLI option -> catalogue parameter
FLOAT_OPTS = {'spacing': 'spacing', 'longitudinal-spacing': 'longitudinal_spacing',
              'lateral-spacing': 'lateral_spacing', 'angle': 'angle_deg', 'radius': 'radius',
              'team-distance': 'team_distance', 'orientation': 'orientation_deg', 'scale': 'scale',
              'min-clearance': 'min_clearance'}
INT_OPTS = {'rows': 'rows', 'columns': 'columns', 'size': 'size', 'leader-slot': 'leader_slot',
            'arm-front': 'arm_front', 'arm-rear': 'arm_rear', 'arm-left': 'arm_left', 'arm-right': 'arm_right'}
TERMINAL = ('REJECTED', 'PREVIEW_READY', 'STATIC_HOLD', 'FROZEN', 'FAILED')


def _int_list(text):
    try:
        return [int(v) for v in text.replace(' ', '').split(',') if v != '']
    except ValueError:
        raise argparse.ArgumentTypeError(f'expected comma-separated whole numbers, got {text!r}') from None


def _finite(text):
    try:
        v = float(text)
    except ValueError:
        raise argparse.ArgumentTypeError(f'not a number: {text!r}') from None
    if not math.isfinite(v):
        raise argparse.ArgumentTypeError(f'not a finite number: {text!r}')
    return v


def _add_params(sp):
    g = sp.add_argument_group('formation parameters (only the ones the formation uses; see "list")')
    units = {'angle': 'deg', 'orientation': 'deg', 'scale': '', 'min-clearance': 'm'}
    for opt in FLOAT_OPTS:
        g.add_argument(f'--{opt}', type=_finite, default=None, metavar='V',
                       help=f'[{units.get(opt, "m")}]'.replace('[]', '(factor)'))
    for opt in INT_OPTS:
        g.add_argument(f'--{opt}', type=int, default=None, metavar='N')
    g.add_argument('--center-robot', action='store_true', help='circle: one robot in the centre')
    g.add_argument('--team-a', type=int, default=None, metavar='N', help='robots in team A (leader\'s team)')
    g.add_argument('--team-b', type=int, default=None, metavar='N')
    g.add_argument('--team-c', type=int, default=None, metavar='N', help='three_teams only')
    g.add_argument('--empty-cells', type=_int_list, default=None, metavar='I,J',
                   help='grid / rectangle / square: positions (row-major) left empty')
    sp.add_argument('--anchor-ahead', type=_finite, default=None, metavar='M',
                    help='transition: place the leader slot M metres ahead of the leader (default: automatic)')
    sp.add_argument('--json', action='store_true', help='print machine-readable output')
    sp.add_argument('--timeout', type=_finite, default=900.0, help='[s] wait for the result')


def build_parser():
    ap = argparse.ArgumentParser(prog='formation_cli', description='LangRobot formations. Formations with side '
                                 'lanes are static only (assembled and held in simulation, never driven).')
    sub = ap.add_subparsers(dest='cmd', required=True)
    sub.add_parser('list', help='catalogue with descriptions and parameters')
    for name, hlp in (('preview', 'validate and plan; nothing moves'),
                      ('set', 'configure a formation; preview unless --execute')):
        sp = sub.add_parser(name, help=hlp)
        sp.add_argument('--formation', required=True, help='name, alias or number 0-4 (see "list")')
        _add_params(sp)
        if name == 'set':
            sp.add_argument('--execute', action='store_true', help='assemble (stationary re-assembly)')
    sp = sub.add_parser('custom', help='custom formation from a JSON file')
    sp.add_argument('--file', required=True)
    mode = sp.add_mutually_exclusive_group()
    mode.add_argument('--preview', action='store_true', help='(default) validate and plan; nothing moves')
    mode.add_argument('--execute', action='store_true')
    sp.add_argument('--anchor-ahead', type=_finite, default=None, metavar='M')
    sp.add_argument('--json', action='store_true')
    sp.add_argument('--timeout', type=_finite, default=900.0)
    sub.add_parser('status', help='formation manager and mission formation status')
    sp = sub.add_parser('benchmark', help='Tier 1 planner benchmark (offline, PLANNED results)')
    sp.add_argument('--all', action='store_true', help='complete catalogue')
    sp.add_argument('--formation', action='append', default=[], help='formation(s) to benchmark')
    sp.add_argument('--environment', default='factory', help='factory | factory_dense | warehouse | flat | all')
    sp.add_argument('--trials', type=int, default=10, help='seeds per configuration')
    sp.add_argument('--out', default='', help='output directory (default: $LANGROBOT_RUNS/benchmark/<time>)')
    sp.add_argument('--weights', default='', help='YAML file with ranking weights')
    sp.add_argument('--design', choices=('full', 'reduced'), default='full',
                    help='reduced = staged design (docs/formations/TIER1_REDUCED_EXPERIMENT_DESIGN.md)')
    return ap


def params_from_args(a):
    params = {}
    for opt, key in list(FLOAT_OPTS.items()) + list(INT_OPTS.items()):
        v = getattr(a, opt.replace('-', '_'))
        if v is not None:
            params[key] = v
    if getattr(a, 'center_robot', False):
        params['center_robot'] = 1
    teams = [getattr(a, f'team_{x}') for x in 'abc']
    if any(t is not None for t in teams):
        if teams[0] is None or teams[1] is None:
            raise fc.FormationError('give --team-a and --team-b (and --team-c for three_teams)')
        params['team_sizes'] = [t for t in teams if t is not None]
    if getattr(a, 'empty_cells', None) is not None:
        params['empty_cells'] = a.empty_cells
    return params


def ascii_plot(shape, cell=0.4):
    """Top view, x (forward) up. L = leader slot, digits = slot index."""
    xs, ys = [q.x for q in shape.slots], [q.y for q in shape.slots]
    cols = int(round((max(ys) - min(ys)) / cell)) + 1
    rows = int(round((max(xs) - min(xs)) / cell)) + 1
    if rows > 40 or cols > 60:
        return '(too large to draw)'
    grid = [[' . '] * cols for _ in range(rows)]
    for k, q in enumerate(shape.slots):
        r = int(round((max(xs) - q.x) / cell))
        c = int(round((max(ys) - q.y) / cell))
        grid[r][c] = ' L ' if k == 0 else f'{k:^3d}'
    return '\n'.join(''.join(row) for row in grid) + '\n  (forward = up, left = left; L = leader slot)'


def describe_shape(shape):
    lines = [f'{shape.type}: {shape.level}  width {shape.width:.2f} m  depth {shape.depth:.2f} m  '
             f'min centre distance {shape.min_centre_distance:.2f} m',
             f'  drivable: {"YES" if shape.drivable else "NO"} ({shape.drive_reason})',
             f'  parameters: {shape.params}']
    for k, q in enumerate(shape.slots):
        lines.append(f'  slot {k}{" (leader)" if k == 0 else "         "}  x {q.x:+6.2f}  y {q.y:+6.2f}  '
                     f'yaw {math.degrees(q.yaw):+6.1f} deg' + (f'  team {q.team}' if q.team else ''))
    for ix, txt in shape.problems:
        lines.append(f'  PROBLEM {list(ix)}: {txt}')
    return '\n'.join(lines)


def _plan_text(m):
    lines = [f'request {m.request_id} {m.action} {m.formation}: {m.state}  level {m.level}  '
             f'{"drivable" if m.drivable else "static only"}', f'  {m.reason}']
    if m.slot_x:
        lines.append(f'  leader slot at ({m.anchor_x:.2f}, {m.anchor_y:.2f}, {math.degrees(m.anchor_yaw):.0f} deg), '
                     f'{m.anchor_ahead_m:g} m ahead of the leader')
        slot_of = dict(zip(m.robot_id, m.slot, strict=False))
        for rid in sorted(slot_of):
            k = slot_of[rid]
            lines.append(f'  ID {rid} -> slot {k}  ({m.slot_x[k]:.2f}, {m.slot_y[k]:.2f})')
    for p in m.problems[:10]:
        lines.append(f'  PROBLEM: {p}')
    for a in m.alternatives:
        lines.append(f'  alternative (slots free here, not planned): {a}')
    if m.metrics_json and m.metrics_json != '{}':
        lines.append(f'  metrics: {m.metrics_json}')
    return '\n'.join(lines)


def _send(name, params, execute, anchor_ahead, timeout, as_json, args=None):
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String
    from langrobot_msgs.msg import FormationPlan
    from langrobot_msgs.srv import ConfigureFormation
    from langrobot_formation.formation_request import fill_request
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    rclpy.init(args=args)
    node = rclpy.create_node('formation_cli')
    plans, phase = [], ['']
    node.create_subscription(FormationPlan, '/langrobot/formation_plan', plans.append, latched)
    node.create_subscription(String, '/langrobot/mission_phase', lambda m: phase.__setitem__(0, m.data), latched)
    try:
        cli = node.create_client(ConfigureFormation, '/langrobot/configure_formation')
        if not cli.wait_for_service(timeout_sec=5.0):
            print('formation_manager is not available (/langrobot/configure_formation)')
            return 1
        req = fill_request(ConfigureFormation.Request(), name, params,
                           ConfigureFormation.Request.EXECUTE if execute else ConfigureFormation.Request.PREVIEW,
                           anchor_ahead)
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=15.0)
        if not fut.done():
            print('no answer from formation_manager')
            return 1
        res = fut.result()
        print(f'request {res.request_id}: {"ACCEPTED" if res.accepted else "REJECTED"} ({res.level}) {res.reason}')
        for p in res.problems:
            print(f'  PROBLEM: {p}')
        if not res.accepted or 'swarm mode' in res.reason:
            return 0 if res.accepted else 1
        end, shown = time.time() + timeout, None
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.2)
            mine = [m for m in plans if m.request_id == res.request_id]
            if not mine:
                continue
            m = mine[-1]
            if (m.state, round(m.progress, 1)) != shown:
                shown = (m.state, round(m.progress, 1))
                print(f'  {m.state} {m.progress * 100:.0f} %  {m.reason}')
            if m.state in TERMINAL:
                print(json.dumps({'state': m.state, 'level': m.level, 'reason': m.reason,
                                  'assignment': dict(zip(m.robot_id, m.slot, strict=False)), 'problems': list(m.problems),
                                  'metrics': json.loads(m.metrics_json or '{}')}) if as_json else _plan_text(m))
                return 0 if m.state in ('PREVIEW_READY', 'STATIC_HOLD') else 1
            if m.state == 'VERIFYING':
                p = phase[0].split(':', 1)[0]
                if p in ('READY', 'ARRIVED'):
                    print(f'{m.formation} assembled and active as a moving formation: {phase[0]}')
                    return 0
                if p in ('FAILED', 'STUCK'):
                    print(f'verification failed: {phase[0]}')
                    return 1
        print('timed out waiting for the result (the request may still be running: formation_cli status)')
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


def _status(args=None):
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String
    from langrobot_msgs.msg import FormationPlan, FormationStatus
    from langrobot_formation.formation_cli import describe
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    rclpy.init(args=args)
    node = rclpy.create_node('formation_cli_status')
    got = {}
    node.create_subscription(FormationStatus, '/langrobot/formation_status', lambda m: got.__setitem__('s', m), latched)
    node.create_subscription(FormationPlan, '/langrobot/formation_plan', lambda m: got.__setitem__('p', m), latched)
    node.create_subscription(String, '/langrobot/mission_phase', lambda m: got.__setitem__('ph', m), latched)
    try:
        end = time.time() + 4.0
        while time.time() < end and len(got) < 3:
            rclpy.spin_once(node, timeout_sec=0.1)
        print('mission phase:', got['ph'].data if 'ph' in got else '(no mission node)')
        print('formation manager (on-path formations):')
        print(describe(got['s']) if 's' in got else '  no formation status (is formation_manager running?)')
        print('universal formations (last request):')
        print(_plan_text(got['p']) if 'p' in got else '  no request yet')
        return 0 if got else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


def run(argv, args=None):
    ap = build_parser()
    a = ap.parse_args(argv)
    if a.cmd == 'list':
        print(fc.describe_catalog())
        return 0
    if a.cmd == 'status':
        return _status(args)
    if a.cmd == 'benchmark':
        from langrobot_formation.formation_benchmark import cli_main
        return cli_main(a)
    try:
        if a.cmd == 'custom':
            with open(a.file) as fh:
                params = fc.load_custom(fh.read())
            name, execute = 'custom', bool(a.execute)
        else:
            name, params = a.formation, params_from_args(a)
            execute = bool(getattr(a, 'execute', False))
        shape = fc.build(name, params)           # validated locally before anything is sent
    except (OSError, fc.FormationError) as ex:
        print(f'REJECTED (nothing sent): {ex}')
        return 1
    if a.json:
        print(json.dumps(shape.to_dict()))
    else:
        print(describe_shape(shape))
        print(ascii_plot(shape))
    if shape.problems:
        print('REJECTED (nothing sent): the geometry is invalid')
        return 1
    if execute and not shape.drivable:
        print('NOTE: static formation (side lanes / rotated / leader not in front): it will be assembled and HELD '
              'in simulation only; navigation goals are refused while it is held.')
    return _send(shape.type, params, execute, a.anchor_ahead, a.timeout, a.json, args)


if __name__ == '__main__':
    sys.exit(run(sys.argv[1:]))
