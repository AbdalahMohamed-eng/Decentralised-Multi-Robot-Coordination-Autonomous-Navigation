"""Starts a SLAM program that came up deaf again, before the mission (logic and reasons: langrobot_mapscale/slam_watch.py). A node without a process of its
own: scripts/static_frames.py runs it, because seven camera robots are close to the limit of processes (Fast DDS takes 100 participants on one computer).

Listens to /team/pose (slam: the robot is placed by its own SLAM). A silent slam_toolbox on this computer gets SIGINT, the launch file starts it again
(respawn). What the program had open is written to <out_dir>/slam_guard.json first: a shared memory port marked '(deleted)' proves the suspected cause."""
import json
import os
import signal
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from slam_watch import SlamWatch

PROGRAM = 'async_slam_toolbox_node'
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
KILL_AFTER_S = 5.0            # [s] wall: no reaction to SIGINT


def slam_pids(robot, proc='/proc') -> list:
    """Process ids of the robot's SLAM program on this computer."""
    out = []
    for pid in filter(str.isdigit, os.listdir(proc)):
        try:
            with open(f'{proc}/{pid}/cmdline', 'rb') as fh:
                args = fh.read().decode(errors='replace').split('\0')
        except OSError:
            continue                                   # it has just ended
        if os.path.basename(args[0]) == PROGRAM and f'__ns:=/{robot}' in args:
            out.append(int(pid))
    return out


def ports_of(pid, proc='/proc') -> list:
    """Shared memory of the DDS library that the program has open."""
    try:
        with open(f'{proc}/{pid}/maps') as fh:
            return sorted({line.split(None, 5)[5].strip() for line in fh if 'fastrtps' in line})
    except OSError as e:
        return [f'not readable: {e}']


class SlamGuard(Node):

    def __init__(self, robots, out_dir):
        super().__init__('slam_guard', use_global_arguments=False)      # else the launch file's name for the process renames it
        self.watch, self.out_dir = SlamWatch(robots), os.path.expanduser(out_dir)
        self.started, self.stopping, self.log = False, {}, []
        self.create_subscription(String, '/team/pose', self.on_pose, 100)
        self.create_subscription(String, '/team/start', self.on_start, LATCHED)
        self.create_timer(1.0, self.tick, clock=rclpy.clock.Clock(clock_type=rclpy.clock.ClockType.STEADY_TIME))

    def on_pose(self, msg):
        d = json.loads(msg.data)
        self.watch.on_pose(d['robot'], bool(d.get('slam', True)), time.monotonic())

    def on_start(self, _msg):
        self.started = True

    def tick(self):
        now = time.monotonic()
        for pid, t in list(self.stopping.items()):
            if not os.path.exists(f'/proc/{pid}'):
                del self.stopping[pid]
            elif now - t > KILL_AFTER_S:
                self.get_logger().warning(f'process {pid} ignored SIGINT: KILL')
                os.kill(pid, signal.SIGKILL)
        if self.started:
            return
        known = set(self.watch.given_up)
        for robot in self.watch.due(now):
            pids = slam_pids(robot)
            n = self.watch.tries[robot]
            self.log.append({'robot': robot, 'try': n, 'wall': time.strftime('%FT%T'), 'ports': {str(p): ports_of(p) for p in pids}})
            self.get_logger().error(f'{robot}: its SLAM takes in no scan, start it again (try {n}, processes {pids})')
            for pid in pids:
                os.kill(pid, signal.SIGINT)
                self.stopping[pid] = now
            self.write()
        for robot in self.watch.given_up - known:
            self.log.append({'robot': robot, 'given_up': True, 'wall': time.strftime('%FT%T')})
            self.get_logger().error(f'{robot}: its SLAM stays silent after {self.watch.tries[robot]} new starts')
            self.write()

    def write(self):
        os.makedirs(self.out_dir, exist_ok=True)
        with open(os.path.join(self.out_dir, 'slam_guard.json'), 'w') as fh:
            json.dump(self.log, fh, indent=1)
