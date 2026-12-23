"""Operator command line for formations.

Universal formations (docs/formations/CLI_REFERENCE.md):

    formation_cli list                                               # catalogue + parameters (no ROS needed)
    formation_cli preview --formation diamond --spacing 0.9          # validate + plan; NOTHING moves
    formation_cli set --formation v --spacing 0.9 --angle 45         # without --execute: same as preview
    formation_cli set --formation grid --rows 2 --columns 4 --longitudinal-spacing 0.9 --lateral-spacing 0.8 --execute
    formation_cli set --formation two_teams --team-a 3 --team-b 4 --spacing 0.85 --execute
    formation_cli custom --file formation.json --preview
    formation_cli status
    formation_cli benchmark --all --environment factory --trials 10  # Tier 1 planner benchmark (offline)

Formations with side lanes are STATIC ONLY: assembled and held in simulation, never driven.

Legacy numeric interface (SetFormation.srv, kept for backward compatibility):

    ros2 run langrobot_formation formation_cli 0                      # single column
    ros2 run langrobot_formation formation_cli 1 --rows 4 --cols 2    # grid
    ros2 run langrobot_formation formation_cli 2 --radius 0.9         # circle
    ros2 run langrobot_formation formation_cli 3 --team-distance 1.6  # two teams
    ros2 run langrobot_formation formation_cli 4                      # three abreast (3-3-1)
    ros2 run langrobot_formation formation_cli 3 --dry-run            # validate only, nothing moves
    ros2 run langrobot_formation formation_cli status

Waits until the transition ends. Exit code: 0 formation verified / valid, 1 rejected or failed.
"""
import argparse
import sys
import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from langrobot_msgs.msg import FormationStatus
from langrobot_msgs.srv import SetFormation
from langrobot_formation.formation_geometry import REGISTRY

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def parse(argv):
    ap = argparse.ArgumentParser(prog='formation_cli', description='numbers: ' + ', '.join(
        f'{n}={v[0]}' for n, v in sorted(REGISTRY.items())))
    ap.add_argument('formation', help='formation number, or "status"')
    for name in ('spacing', 'lateral-spacing', 'longitudinal-spacing', 'radius', 'team-distance'):
        ap.add_argument(f'--{name}', type=float, default=0.0)
    for name in ('rows', 'cols'):
        ap.add_argument(f'--{name}', type=int, default=0)
    ap.add_argument('--team-axis', choices=('longitudinal', 'lateral'), default='longitudinal')
    ap.add_argument('--center-robot', action='store_true')
    ap.add_argument('--dry-run', action='store_true')
    ap.add_argument('--no-wait', action='store_true')
    ap.add_argument('--timeout', type=float, default=600.0)
    a = ap.parse_args(argv)
    if a.formation != 'status':
        if not a.formation.isdigit() or int(a.formation) > 255:
            ap.error(f'formation must be a number or "status", not {a.formation!r}')
    return a


def describe(s):
    lines = [f'state {s.state}  current {s.current_formation}  requested {s.requested_formation}  {s.reason}']
    for r, k, ts, td, e in zip(s.robot_id, s.slot, s.target_s, s.target_d, s.slot_error, strict=False):
        lines.append(f'  ID {r}  slot {k}  {ts:5.2f} m behind  {td:+5.2f} m left  error {e:.2f} m')
    return '\n'.join(lines)


def main(args=None):
    argv = sys.argv[1:]
    if argv and argv[0] in SUBCOMMANDS:
        from langrobot_formation.formation_cli_v2 import run
        return run(argv, args)
    return legacy_main(argv, args)


SUBCOMMANDS = ('list', 'set', 'preview', 'custom', 'status', 'benchmark')


def legacy_main(argv, args=None):
    a = parse(argv)
    rclpy.init(args=args)
    node = rclpy.create_node('formation_cli')
    last = []
    node.create_subscription(FormationStatus, '/langrobot/formation_status', lambda m: last.append(m), LATCHED)
    try:
        if a.formation == 'status':
            end = time.time() + 5.0
            while not last and time.time() < end:
                rclpy.spin_once(node, timeout_sec=0.1)
            print(describe(last[-1]) if last else 'no formation status (is formation_manager running?)')
            return 0 if last else 1
        cli = node.create_client(SetFormation, '/langrobot/set_formation')
        if not cli.wait_for_service(timeout_sec=5.0):
            print('formation_manager is not available')
            return 1
        req = SetFormation.Request(formation_id=int(a.formation), spacing=a.spacing,
                                   lateral_spacing=a.lateral_spacing, longitudinal_spacing=a.longitudinal_spacing,
                                   rows=a.rows, cols=a.cols, radius=a.radius, team_distance=a.team_distance,
                                   team_axis=1 if a.team_axis == 'lateral' else 0, center_robot=a.center_robot,
                                   dry_run=a.dry_run)
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=10.0)
        if not fut.done():
            print('no answer from formation_manager')
            return 1
        res = fut.result()
        print(f'request {res.request_id}: {"ACCEPTED" if res.accepted else "REJECTED"} - {res.reason}')
        if not res.accepted or a.dry_run or a.no_wait:
            return 0 if res.accepted else 1
        end, shown = time.time() + a.timeout, ''
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.2)
            if not last or last[-1].request_id != res.request_id:
                continue
            s = last[-1]
            if s.state != shown:
                shown = s.state
                print(f'  {s.state}  {s.reason}')
            if s.state in ('FORMATION_ACTIVE', 'TRANSITION_FAILED'):
                print(describe(s))
                return 0 if s.state == 'FORMATION_ACTIVE' else 1
        print('timed out waiting for the transition')
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
