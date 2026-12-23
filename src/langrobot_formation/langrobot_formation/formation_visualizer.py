"""RViz markers for the formation (publishes /langrobot/formation_markers at 5 Hz).

Identity is the PERMANENT ROBOT ID (config/robots.yaml, passed as parameters by the launch file):
every robot carries a label "ID <n> <role> slot <k> <status> | <safety>". Colours only show
state (formation status / safety state) or, for trails, an optional per-robot tint.

Also drawn: follower reference slots and tracking error, spacing to the robot ahead, the driven
trail of every robot, and each robot's three ultrasonic cones (frame <ns>/base_footprint), sized to
the measured range and coloured by the robot's safety state.
"""
import math
from collections import deque

import rclpy
from geometry_msgs.msg import Point
from rclpy.duration import Duration
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray

from langrobot_msgs.msg import FollowerState, LeaderState, SafetyStatus
from langrobot_formation.ultrasonic_logic import DEFAULT_SENSORS, REAR_SENSORS

STATUS_COLOR = {
    FollowerState.STATUS_WAITING: (0.6, 0.6, 0.6),
    FollowerState.STATUS_TRACKING: (0.1, 0.5, 1.0),
    FollowerState.STATUS_HOLDING: (0.1, 0.8, 0.3),
    FollowerState.STATUS_COMM_LOST: (1.0, 0.1, 0.1),
    FollowerState.STATUS_SAFETY_STOP: (1.0, 0.6, 0.0),
    FollowerState.STATUS_ASSEMBLING: (0.7, 0.3, 0.9),
    FollowerState.STATUS_RECOVERING: (1.0, 0.9, 0.0),
    FollowerState.STATUS_NOT_LOCALIZED: (0.8, 0.0, 0.8),
}
STATUS_NAME = {0: 'WAIT', 1: 'TRACK', 2: 'HOLD', 3: 'COMM LOST', 4: 'SAFETY STOP', 5: 'ASSEMBLING', 6: 'RECOVERING', 7: 'NOT LOCALIZED'}
SAFETY_NAME = {0: 'CLEAR', 1: 'OBSTACLE', 2: 'SLOWING', 3: 'OBSTACLE STOP', 4: 'SENSOR FAIL', 5: 'HELD'}
SAFETY_COLOR = {0: (0.3, 0.9, 0.3), 1: (0.9, 0.9, 0.2), 2: (1.0, 0.6, 0.0), 3: (1.0, 0.1, 0.1), 4: (0.8, 0.0, 0.8), 5: (1.0, 0.3, 0.3)}


class FormationVisualizer(Node):

    def __init__(self):
        super().__init__('formation_visualizer')
        self.frame = self.declare_parameter('global_frame', 'map').value
        names = list(self.declare_parameter('robots', ['leader']).value)
        ids = list(self.declare_parameter('robot_ids', [1]).value)
        colors = list(self.declare_parameter('robot_colors', [0.8, 0.8, 0.8]).value)
        if len(ids) != len(names):
            raise ValueError('robots and robot_ids must have the same length')
        self.ids = dict(zip(names, (int(i) for i in ids), strict=False))
        self.colors = {n: tuple(colors[3 * k:3 * k + 3]) if len(colors) >= 3 * (k + 1) else (0.8, 0.8, 0.8)
                       for k, n in enumerate(names)}
        self.leader_name = names[0]
        self.trail_points = int(self.declare_parameter('trail_points', 400).value)   # 0.1 m apart
        self.states = {}
        self.leader = None
        self.safety = {}
        self.trails = {}
        self.pub = self.create_publisher(MarkerArray, '/langrobot/formation_markers', 10)
        self.create_subscription(FollowerState, '/langrobot/follower_states', self._on_f, 50)
        self.create_subscription(LeaderState, '/langrobot/leader_state', self._on_l, 10)
        for n in names:
            self.create_subscription(SafetyStatus, f'/{n}/safety_status', self._on_safety, 10)
        self.create_timer(0.2, self._draw)

    def _on_f(self, m):
        self.states[m.robot_name] = m

    def _on_l(self, m):
        self.leader = m

    def _on_safety(self, m):
        self.safety[m.robot_name] = (m, self.get_clock().now())

    def _marker(self, ns, mid, mtype, rgb, a=1.0, frame=None):
        m = Marker()
        m.header.frame_id = frame or self.frame
        # Markers in a moving robot frame (<ns>/base_footprint) carry stamp 0 = "latest transform":
        # stamped with now() RViz must extrapolate TF into the future and drops them
        # ("No transform to [...]"). Map-frame markers keep the current time.
        if frame is None:
            m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = ns, mid, mtype, Marker.ADD
        m.color.r, m.color.g, m.color.b, m.color.a = float(rgb[0]), float(rgb[1]), float(rgb[2]), float(a)
        m.pose.orientation.w = 1.0
        m.lifetime = Duration(seconds=1.0).to_msg()
        return m

    def _rid(self, name):
        return self.ids.get(name, 0)

    def _trail_add(self, name, x, y):
        t = self.trails.setdefault(name, deque(maxlen=self.trail_points))
        if not t or math.hypot(x - t[-1][0], y - t[-1][1]) >= 0.1:
            t.append((x, y))

    def _safety_text(self, name):
        s = self.safety.get(name)
        if s is None or (self.get_clock().now() - s[1]) > Duration(seconds=1.0):
            return ''
        return ' | ' + SAFETY_NAME.get(s[0].status, '?')

    def _cones(self, arr):
        for name, (st, rx) in self.safety.items():
            if (self.get_clock().now() - rx) > Duration(seconds=1.0):
                continue
            rgb = SAFETY_COLOR.get(st.status, (1, 1, 1))
            for k, g in enumerate(DEFAULT_SENSORS + REAR_SENSORS):
                r = st.ranges[k] if k < len(st.ranges) else math.nan
                reach = r if math.isfinite(r) else g.max_range
                m = self._marker('ultrasonic', self._rid(name) * 10 + k, Marker.LINE_STRIP, rgb,
                                 0.9 if math.isfinite(r) else 0.25, frame=f'{name}/base_footprint')
                m.scale.x = 0.012
                pts = [Point(x=g.x, y=g.y, z=0.09)]
                for i in range(7):
                    a = g.yaw - g.fov / 2 + g.fov * i / 6
                    pts.append(Point(x=g.x + reach * math.cos(a), y=g.y + reach * math.sin(a), z=0.09))
                pts.append(Point(x=g.x, y=g.y, z=0.09))
                m.points = pts
                arr.markers.append(m)

    def _draw(self):
        arr = MarkerArray()
        pos = {}                                   # name -> (x, y, slot)
        if self.leader is not None:
            pos[self.leader_name] = (self.leader.pose.position.x, self.leader.pose.position.y, 0)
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
            txt = self._marker('label', i, Marker.TEXT_VIEW_FACING, (1.0, 1.0, 1.0))
            txt.pose.position.x, txt.pose.position.y, txt.pose.position.z = s.pose.position.x, s.pose.position.y, 0.5
            txt.scale.z = 0.14
            txt.text = (f'ID {i} follower slot {s.slot_index} {STATUS_NAME.get(s.status, "?")}'
                        f'{self._safety_text(name)}')
            arr.markers += [ref, act, line, txt]
        if self.leader is not None:
            txt = self._marker('label', self._rid(self.leader_name), Marker.TEXT_VIEW_FACING, (1.0, 0.85, 0.2))
            txt.pose.position.x = self.leader.pose.position.x
            txt.pose.position.y = self.leader.pose.position.y
            txt.pose.position.z = 0.55
            txt.scale.z = 0.16
            txt.text = (f'ID {self._rid(self.leader_name)} LEADER slot 0 {self.leader.linear_velocity:.2f} m/s'
                        f'{self._safety_text(self.leader_name)}')
            arr.markers.append(txt)
        # Spacing: centre distance between each robot and the robot in the slot ahead of it.
        by_slot = {p[2]: p for p in pos.values()}
        for slot in sorted(by_slot):
            if slot == 0 or slot - 1 not in by_slot:
                continue
            (x, y, _), (xa, ya, _) = by_slot[slot], by_slot[slot - 1]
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
            tr = self._marker('trail', self._rid(name), Marker.LINE_STRIP, self.colors.get(name, (0.8, 0.8, 0.8)), 0.8)
            tr.scale.x = 0.03
            tr.points = [Point(x=px, y=py, z=0.02) for px, py in t]
            arr.markers.append(tr)
        self._cones(arr)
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
