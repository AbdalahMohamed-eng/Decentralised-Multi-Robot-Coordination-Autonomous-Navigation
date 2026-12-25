"""A minimal in-process stand-in for the parts of ROS 2 that the langrobot_mapscale Python nodes use, on a simulated
clock. For eval/fastsim.py only (offline tests of the real node code without Gazebo). Not a ROS implementation: no
threads, no QoS except latching, messages are delivered at once and in order.

A node's robot (parameter robot_name, or the owner given to Bus.make) can be muted or killed: see Bus.mute, Bus.dead."""
import sys
import types


class _AnyMeta(type):
    def __getattr__(cls, name):                       # constants such as Marker.SPHERE or ReliabilityPolicy.RELIABLE
        if name.startswith('__'):
            raise AttributeError(name)
        return name


NUMBERS = {'x', 'y', 'z', 'w', 'sec', 'nanosec', 'r', 'g', 'b', 'a', 'id', 'resolution', 'width', 'height'}
LISTS = {'markers', 'points', 'poses', 'colors', 'ranges'}


class Msg(metaclass=_AnyMeta):
    """Message with fields created on first use (numbers 0.0, lists [], everything else a nested message)."""

    def __init__(self, **kw):
        self.__dict__.update(kw)

    def __getattr__(self, name):
        if name.startswith('__'):
            raise AttributeError(name)
        value = 0.0 if name in NUMBERS else [] if name in LISTS else Msg()
        self.__dict__[name] = value
        return value


class GoalStatus:
    STATUS_SUCCEEDED, STATUS_CANCELED, STATUS_ABORTED = 4, 5, 6


class Future:
    def __init__(self):
        self.value, self.ready, self.then = None, False, []

    def set(self, value):
        self.value, self.ready = value, True
        for callback in self.then:
            callback(self)

    def add_done_callback(self, callback):
        if self.ready:
            callback(self)
        else:
            self.then.append(callback)

    def done(self):
        return self.ready

    def result(self):
        return self.value


class GoalHandle:
    def __init__(self, cancel):
        self.accepted, self.result_future, self._cancel = True, Future(), cancel

    def get_result_async(self):
        return self.result_future

    def cancel_goal_async(self):
        self._cancel(self)


class Bus:
    """Topics, timers, action servers and the clock. One per simulation."""
    current = None

    def __init__(self):
        self.t, self.subs, self.latched, self.timers, self.servers = 0.0, {}, {}, [], {}
        self.params, self.owner, self.dead, self.muted, self.quiet = {}, None, set(), {}, set()
        Bus.current = self

    def make(self, cls, owner=None, **params):
        self.params, self.owner = params, owner or params.get('robot_name')
        node = cls()
        self.params, self.owner = {}, None
        return node

    def silent(self, owner):
        return owner is not None and (owner in self.dead or self.muted.get(owner, -1.0) > self.t)

    def publish(self, topic, msg, owner=None, latch=False):
        if owner in self.dead:
            return
        cut = self.silent(owner)                       # muted: only the robot's own nodes hear it
        if latch and not cut:
            self.latched[topic] = msg
        for cb, who in list(self.subs.get(topic, [])):
            if who == owner or not (cut or self.silent(who)):
                cb(msg)

    def advance(self, t):
        self.t = t
        for tm in self.timers:
            if t + 1e-9 >= tm['next']:
                tm['next'] = max(tm['next'] + tm['period'], t)
                if tm['owner'] not in self.dead:
                    tm['cb']()


class Node:
    def __init__(self, name, **kw):
        self._bus, self._owner, self._name, self._declared = Bus.current, Bus.current.owner, name, set()

    def declare_parameter(self, name, default=None, *a):
        if name in self._declared:                       # as rclpy: the node would not start
            raise ValueError(f'parameter {name} is declared twice in {self._name}')
        self._declared.add(name)
        return types.SimpleNamespace(value=self._bus.params.get(name, default))

    def create_publisher(self, kind, topic, qos=None):
        latch = getattr(qos, 'durability', None) == 'TRANSIENT_LOCAL'
        return types.SimpleNamespace(publish=lambda m: self._bus.publish(topic, m, self._owner, latch))

    def create_subscription(self, kind, topic, cb, qos=None):
        self._bus.subs.setdefault(topic, []).append((cb, self._owner))
        if getattr(qos, 'durability', None) == 'TRANSIENT_LOCAL' and topic in self._bus.latched:
            cb(self._bus.latched[topic])

    def create_timer(self, period, cb):
        self._bus.timers.append({'period': period, 'next': self._bus.t + period, 'cb': cb, 'owner': self._owner})

    def get_clock(self):
        t = self._bus.t
        stamp = Msg(sec=int(t), nanosec=int((t % 1) * 1e9))
        return types.SimpleNamespace(now=lambda: types.SimpleNamespace(nanoseconds=t * 1e9, to_msg=lambda: stamp))

    def get_logger(self):
        def log(text):
            self._bus.log.append((round(self._bus.t, 1), self._name, self._owner, text)) \
                if hasattr(self._bus, 'log') else None
        return types.SimpleNamespace(info=log, warn=log, warning=log, error=log, debug=lambda text: None)

    def destroy_node(self):
        pass


class ActionClient:
    def __init__(self, node, kind, name):
        self._bus, self._name = Bus.current, name

    def server_is_ready(self):
        return self._name in self._bus.servers

    def send_goal_async(self, goal):
        return self._bus.servers[self._name](goal)


def install():
    """Put the stand-ins into sys.modules (before the node scripts are loaded)."""
    def mod(name, **attrs):
        m = types.ModuleType(name)
        m.__dict__.update(attrs)
        sys.modules[name] = m
    mod('rclpy', init=lambda *a, **k: None, spin=lambda *a: None, ok=lambda: False, shutdown=lambda: None)
    mod('rclpy.node', Node=Node)
    mod('rclpy.action', ActionClient=ActionClient)
    mod('rclpy.parameter', Parameter=Msg)
    mod('rclpy.executors', ExternalShutdownException=type('ExternalShutdownException', (Exception,), {}))
    mod('rclpy.qos', DurabilityPolicy=Msg, QoSProfile=Msg, ReliabilityPolicy=Msg, qos_profile_sensor_data=None)
    mod('action_msgs')
    mod('action_msgs.msg', GoalStatus=GoalStatus)

    class Action(Msg):
        Goal = Msg
    for pkg, names in (('nav_msgs', ['OccupancyGrid', 'Odometry', 'Path']), ('sensor_msgs', ['Imu', 'LaserScan']),
                       ('geometry_msgs', ['Point', 'PoseStamped', 'TransformStamped', 'Twist', 'TwistStamped', 'Vector3Stamped']),
                       ('std_msgs', ['ColorRGBA', 'String']), ('visualization_msgs', ['Marker', 'MarkerArray'])):
        mod(pkg)
        mod(pkg + '.msg', **{n: type(n, (Msg,), {}) for n in names})
    mod('tf2_ros', TransformBroadcaster=lambda node: types.SimpleNamespace(sendTransform=lambda t: None))
    mod('nav2_msgs')
    mod('nav2_msgs.action', ComputePathToPose=Action, FollowPath=Action)
