"""Operator commands for the swarm mission (swarm_sim.launch.py, operator_flow:=true).

  ros2 run langrobot_formation mission_cli formations          # what can be assembled / only validated
  ros2 run langrobot_formation mission_cli assemble 0          # validate + plan: shows the preview
  ros2 run langrobot_formation mission_cli assemble 3 team_distance=1.6
  ros2 run langrobot_formation mission_cli confirm             # start the previewed assembly
  ros2 run langrobot_formation mission_cli cancel
  ros2 run langrobot_formation mission_cli status

  ros2 run langrobot_formation exploration_cli start|pause|resume|stop|status

Commands travel on /langrobot/mission_command (std_msgs/String, the mission's existing command input).
"""
import json
import sys
import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from langrobot_formation.formation_geometry import REGISTRY, FormationError, build

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def formations_table():
    lines = ['number  formation       assemble + drive   notes']
    for n, (name, params, _) in sorted(REGISTRY.items()):
        try:
            s = build(n)
            motion = 'yes' if not s.has_lanes else 'NO (dry-run only)'
            note = f'width {s.width:.2f} m, depth {s.depth:.2f} m, parameters: {", ".join(params)}'
        except FormationError as ex:
            motion, note = 'no', str(ex)
        lines.append(f'{n:<7} {name:<15} {motion:<18} {note}')
    lines.append('formation_cli <n> --dry-run validates any formation without moving anything.')
    return '\n'.join(lines)


def run(words, wait_for, timeout):
    rclpy.init()
    node = rclpy.create_node('mission_cli')
    got = {'phase': None, 'preview': None, 'status': None, 'replies': []}
    node.create_subscription(String, '/langrobot/mission_phase', lambda m: got.__setitem__('phase', m.data), LATCHED)
    node.create_subscription(String, '/langrobot/assembly_preview',
                             lambda m: got.__setitem__('preview', json.loads(m.data)), LATCHED)

    def on_status(m):
        d = json.loads(m.data)
        if 'reply' in d:
            got['replies'].append(d)
        else:
            got['status'] = d
    node.create_subscription(String, '/langrobot/exploration_status', on_status, 10)
    pub = node.create_publisher(String, '/langrobot/mission_command', 10)
    try:
        end = time.time() + 10.0
        while time.time() < end and (pub.get_subscription_count() == 0 or got['phase'] is None):
            rclpy.spin_once(node, timeout_sec=0.1)
        if got['phase'] is None:
            print('no swarm mission running (start swarm_sim.launch.py)')
            return 1
        print(f'mission phase: {got["phase"]}')
        if words:
            before = len(got['replies'])
            got['preview_before'] = got['preview']
            pub.publish(String(data=' '.join(words)))
            end = time.time() + 5.0
            while time.time() < end and len(got['replies']) == before:
                rclpy.spin_once(node, timeout_sec=0.1)
            for r in got['replies'][before:]:
                print(('ACCEPTED: ' if r['accepted'] else 'REJECTED: ') + r['reply'])
            if got['replies'][before:] and not got['replies'][-1]['accepted']:
                return 1
        end = time.time() + timeout
        while wait_for and time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.2)
            if wait_for(got):
                break
        if words[:1] == ['assemble']:
            p = got['preview']
            if p is None or p is got.get('preview_before'):
                print(f'no preview yet; phase {got["phase"]}')
                return 1
            print(json.dumps(p, indent=1))
            print('start it with:  ros2 run langrobot_formation mission_cli confirm')
        elif words[:1] == ['confirm']:
            print(f'phase now: {got["phase"]}')
        elif got['status'] is not None:
            print(json.dumps(got['status'], indent=1))
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if not argv or argv[0] in ('-h', '--help'):
        print(__doc__)
        return 0
    if argv[0] == 'formations':
        print(formations_table())
        return 0
    if argv[0] == 'status':
        return run([], lambda g: g['status'] is not None, 3.0)
    if argv[0] == 'assemble':
        if len(argv) < 2 or not argv[1].isdigit():
            print('usage: mission_cli assemble <number> [key=value ...]\n' + formations_table())
            return 2
        return run(argv, lambda g: g['preview'] is not None and g['preview'] is not g.get('preview_before')
                   and g['phase'] and g['phase'].startswith('AWAITING_CONFIRMATION'), 120.0)
    if argv[0] in ('confirm', 'cancel'):
        return run(argv[:1], None, 0.0)
    print(__doc__)
    return 2


def exploration_main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    what = argv[0] if argv else 'status'
    if what not in ('start', 'pause', 'resume', 'stop', 'status'):
        print('usage: exploration_cli start|pause|resume|stop|status')
        return 2
    return run(['explore', what], lambda g: g['status'] is not None, 3.0 if what != 'stop' else 8.0)


if __name__ == '__main__':
    sys.exit(main())
