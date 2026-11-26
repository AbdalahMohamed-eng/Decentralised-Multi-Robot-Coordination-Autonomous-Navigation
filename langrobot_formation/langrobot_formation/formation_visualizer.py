"""RViz markers: follower reference slots, actual positions (coloured by status), name labels,
spacing to the robot ahead and the driven trail of every robot (in its ID colour).

Publishes /langrobot/formation_markers (visualization_msgs/MarkerArray) at 5 Hz.
"""
import math
from collections import deque

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray

from langrobot_msgs.msg import FollowerState, LeaderState
from langrobot_formation.robot_colors import id_color

STATUS_COLOR = {
    FollowerState.STATUS_WAITING: (0.6, 0.6, 0.6),
    FollowerState.STATUS_TRACKING: (0.1, 0.5, 1.0),
    FollowerState.STATUS_HOLDING: (0.1, 0.8, 0.3),
    FollowerState.STATUS_COMM_LOST: (1.0, 0.1, 0.1),
    FollowerState.STATUS_SAFETY_STOP: (1.0, 0.6, 0.0),
    FollowerState.STATUS_ASSEMBLING: (0.7, 0.3, 0.9),
    FollowerState.STATUS_RECOVERING: (1.0, 0.9, 0.0),
}
STATUS_NAME = {0: 'WAIT', 1: 'TRACK', 2: 'HOLD', 3: 'COMM LOST', 4: 'SAFETY STOP', 5: 'ASSEMBLING', 6: 'RECOVERING'}


class FormationVisualizer(Node):

    def __init__(self):
        super().__init__('formation_visualizer')
        self.frame = self.declare_parameter('global_frame', 'map').value
        self.states = {}
        self.leader = None
        self.trail_points = int(self.declare_parameter('trail_points', 400).value)   # 0.1 m apart
        self.trails = {}
        self.pub = self.create_publisher(MarkerArray, '/langrobot/formation_markers', 10)
        self.create_subscription(FollowerState, '/langrobot/follower_states', self._on_f, 50)
        self.create_subscription(LeaderState, '/langrobot/leader_state', self._on_l, 10)
        self.create_timer(0.2, self._draw)

    def _on_f(self, m):
        self.states[m.robot_name] = m

    def _on_l(self, m):
        self.leader = m

    def _marker(self, ns, mid, mtype, rgb, a=1.0):
        m = Marker()
        m.header.frame_id = self.frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = ns, mid, mtype, Marker.ADD
        m.color.r, m.color.g, m.color.b, m.color.a = float(rgb[0]), float(rgb[1]), float(rgb[2]), float(a)
        m.pose.orientation.w = 1.0
        m.lifetime = Duration(seconds=1.0).to_msg()
        return m

    @staticmethod
    def _rid(name):
        """Stable marker id per robot: leader 0, follower_k k (slots can change in swarm mode)."""
        return 0 if name == 'leader' else int(name.rsplit('_', 1)[-1])

    def _trail_add(self, name, x, y):
        t = self.trails.setdefault(name, deque(maxlen=self.trail_points))
        if not t or math.hypot(x - t[-1][0], y - t[-1][1]) >= 0.1:
            t.append((x, y))

    def _draw(self):
        arr = MarkerArray()
        pos = {}                                   # name -> (x, y, slot)
        if self.leader is not None:
            pos['leader'] = (self.leader.pose.position.x, self.leader.pose.position.y, 0)
        for name, s in self.states.items():
            pos[name] = (s.pose.position.x, s.pose.position.y, s.slot_index)
        for name, (x, y, _) in pos.items():
            self._trail_add(name, x, y)
        for name, s in sorted(self.states.items()):
            i = self._rid(name)
            rgb = STATUS_COLOR.get(s.status, (1, 1, 1))
            ref = self._marker('reference', i, Marker.SPHERE, (0.2, 1.0, 0.2), 0.8)
            ref.pose.position = s.reference
            ref.scale.x = ref.scale.y = ref.scale.z = 0.12
            act = self._marker('actual', i, Marker.CYLINDER, rgb, 0.7)
            act.pose.position.x, act.pose.position.y, act.pose.position.z = s.pose.position.x, s.pose.position.y, 0.25
            act.scale.x = act.scale.y = 0.14
            act.scale.z = 0.05
            line = self._marker('error', i, Marker.LINE_LIST, (1.0, 1.0, 0.0), 0.9)
            line.scale.x = 0.02
            line.points = [Point(x=s.pose.position.x, y=s.pose.position.y, z=0.25),
                           Point(x=s.reference.x, y=s.reference.y, z=0.25)]
            txt = self._marker('label', i, Marker.TEXT_VIEW_FACING, id_color(name))
            txt.pose.position.x, txt.pose.position.y, txt.pose.position.z = s.pose.position.x, s.pose.position.y, 0.5
            txt.scale.z = 0.14
            txt.text = f'{name} [slot {s.slot_index}] {STATUS_NAME.get(s.status, "?")}'
            arr.markers += [ref, act, line, txt]
        if self.leader is not None:
            txt = self._marker('label', 0, Marker.TEXT_VIEW_FACING, id_color('leader'))
            txt.pose.position.x = self.leader.pose.position.x
            txt.pose.position.y = self.leader.pose.position.y
            txt.pose.position.z = 0.55
            txt.scale.z = 0.16
            txt.text = f'LEADER {self.leader.linear_velocity:.2f} m/s'
            arr.markers.append(txt)
        # Spacing: centre distance between each follower and the robot in the slot ahead of it.
        by_slot = {p[2]: (n, p) for n, p in pos.items()}
        for slot in sorted(by_slot):
            if slot == 0 or slot - 1 not in by_slot:
                continue
            (_, (x, y, _)), (_, (xa, ya, _)) = by_slot[slot], by_slot[slot - 1]
            d = math.hypot(x - xa, y - ya)
            ok = 0.6 <= d <= 1.0
            sp = self._marker('spacing', slot, Marker.LINE_LIST, (0.2, 1.0, 0.2) if ok else (1.0, 0.4, 0.1), 0.8)
            sp.scale.x = 0.015
            sp.points = [Point(x=x, y=y, z=0.1), Point(x=xa, y=ya, z=0.1)]
            st = self._marker('spacing_text', slot, Marker.TEXT_VIEW_FACING, (0.9, 0.9, 0.9))
            st.pose.position.x, st.pose.position.y, st.pose.position.z = (x + xa) / 2, (y + ya) / 2, 0.2
            st.scale.z = 0.1
            st.text = f'{d:.2f} m'
            arr.markers += [sp, st]
        for name, t in self.trails.items():
            if len(t) < 2:
                continue
            tr = self._marker('trail', self._rid(name), Marker.LINE_STRIP, id_color(name), 0.8)
            tr.scale.x = 0.03
            tr.points = [Point(x=px, y=py, z=0.02) for px, py in t]
            arr.markers.append(tr)
        self.pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = FormationVisualizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
