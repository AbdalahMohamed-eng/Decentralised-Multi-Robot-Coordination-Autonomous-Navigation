#!/usr/bin/env python3
"""Saves the colour pictures of the robots with the place and direction of the camera (launch argument pictures:=true). A process of its own: a
fault here cannot stop a robot.

  in : /<robot>/color_<camera>/image        sensor_msgs/Image rgb8 or bgr8
       /<robot>/color_<camera>/depth_image  sensor_msgs/Image 32FC1 [m] or 16UC1 [mm], the same pixels, time stamp at most PAIR_S beside (save_depth)
       /<robot>/color_<camera>/camera_info  sensor_msgs/CameraInfo, only with camera_info: the lens data of a real camera
       TF map -> <robot>/base_footprint     where the robot itself believes to be; the camera's place follows from its mount. No ground truth
       <map_topic>                          the merged map, only with save_rule needed
       /team/pictures                       what the recorders of other robots saved, only with save_rule needed
  out: <out_dir>/pictures/<robot>/<camera>/color/000123.jpg, depth/000123.png (16 bit, mm), frames.csv, and camera.json, summary.json;
       with camera_info also covered.png: white where the real camera has a picture
       /team/pictures   std_msgs/String JSON {robot, camera, x, y, yaw, fov} of every saved picture, for view_planner.py

A picture is saved after step_m of driving or turn_deg of turning (pictures.Selection), with save_rule needed only when it shows a surface that is
not photographed enough yet (views.Wanted; parameter sides: one_side | three_sides, views.RULES). Without a map for MAP_SILENT_S everything is
saved, as with save_rule all. The rule is written into camera.json: with all, the converter chooses the photos that are enough (langrobot_depth3d/choose.py).
A picture waits at most WAIT_S for its position and is then left out and counted. At most max_rate_hz pictures a second are looked at.
Writing stops when the disk has less than min_free_gb left.
With camera_info every picture is brought into the shape of the simulated camera before it is saved (calibration.py: image, fov), so a model that
learned from the simulation sees the view it knows. No picture is saved before the lens data came.
With camera_info it also says in the log when nothing comes: no colour picture, or no depth picture that fits."""
import json
import math
import os
import shutil
from collections import deque

import calibration
import cv2
import numpy as np
import pictures
import rclpy
import views
from nav_msgs.msg import OccupancyGrid
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

WAIT_S = 3.0            # [s, stamp time] a picture waits this long for its position
PAIR_S = 0.02           # [s] a depth picture belongs to the colour picture at most this far away: some drivers do not stamp both the same
WAITING = 6             # pictures of one robot that may wait; the oldest is dropped (2 MB each)
MAP_S = 5.0             # [s] so often the map is read again: it takes 0.1 to 0.2 s, a robot drives 2 m in that time and sees 4 m ahead
MAP_SILENT_S = 30.0     # [s] no map for so long: everything is saved again. Better too many pictures than none
QOS = QoSProfile(depth=3, reliability=ReliabilityPolicy.RELIABLE)
QOS_REAL = QoSProfile(depth=3, reliability=ReliabilityPolicy.BEST_EFFORT)      # hears a camera driver of either kind
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
DEPTH = {'32FC1': ('f4', 1.0), '16UC1': ('u2', 0.001), 'mono16': ('u2', 0.001)}


def apart(a, b) -> float:
    """[s] from stamp b to stamp a, each (seconds, nanoseconds)"""
    return a[0] - b[0] + (a[1] - b[1]) * 1e-9


class PictureRecorder(Node):

    def __init__(self):
        super().__init__('picture_recorder')
        d = self.declare_parameter
        robots = list(d('robots', Parameter.Type.STRING_ARRAY).value or [])
        cameras, places = list(d('cameras', Parameter.Type.STRING_ARRAY).value or []), list(d('mounts', Parameter.Type.DOUBLE_ARRAY).value or [])
        if not robots or not cameras or len(places) != 5 * len(cameras):
            raise ValueError('robots, cameras: at least one name; mounts: x, y, z, yaw, up for every camera')
        self.mounts = {c: pictures.mount(*places[5 * i:5 * i + 5]) for i, c in enumerate(cameras)}
        self.views = [(r, c) for r in robots for c in cameras]                       # one stream of pictures each
        self.map_frame, self.base = str(d('map_frame', 'map').value), str(d('base_link', 'base_footprint').value)
        self.fov, self.quality = float(d('fov', 1.0711).value), int(d('jpeg_quality', 95).value)
        step, turn = float(d('step_m', 0.3).value), math.radians(float(d('turn_deg', 15.0).value))
        self.min_free, self.with_depth = float(d('min_free_gb', 3.0).value) * 1e9, bool(d('save_depth', True).value)
        self.out = os.path.join(os.path.expanduser(str(d('out_dir', '').value) or '.'), 'pictures')
        self.keys, hold = {v: pictures.Selection(step, turn) for v in self.views}, float(d('hold_s', views.HOLD_S).value)
        rule = str(d('save_rule', 'all').value)
        self.rule = rule
        if rule not in ('needed', 'all'):
            raise ValueError(f'save_rule {rule!r}: needed or all')
        self.wanted, self.map_msg, self.map_heard, self.map_read = views.Wanted() if rule == 'needed' else None, None, None, None
        self.best = {v: views.BestView(self.wanted, self.keys[v], hold) for v in self.views} if self.wanted and hold > 0 else {}
        self.map_silent, self.sides = False, views.RULES[str(d('sides', views.STANDARD).value)]
        if self.wanted:
            self.create_subscription(OccupancyGrid, str(d('map_topic', '/map_planning').value), self.on_map, LATCHED)
            self.create_subscription(String, '/team/pictures', self.on_other, 200)
        self.color, self.depth = {v: {} for v in self.views}, {v: {} for v in self.views}      # stamp -> message, until the partner is there
        self.queue = {v: deque(maxlen=WAITING) for v in self.views}
        self.shortest, self.newest = 1.0 / float(d('max_rate_hz', 5.0).value), {}     # view -> stamp of the last picture that was looked at
        self.before = {v: (0, 0) for v in self.views}                                 # view -> (received, pairs) at the last summary
        self.count = {v: dict(received=0, pairs=0, saved=0, not_needed=0, no_position=0, no_partner=0, too_slow=0) for v in self.views}
        self.camera, self.full, self.files = None, False, {}
        self.with_info = bool(d('camera_info', False).value)
        self.want = calibration.ideal(*[int(v) for v in d('image', [640, 400]).value], self.fov)
        self.lens = {}                                                               # view -> (camera, table), from its CameraInfo
        qos = QOS_REAL if self.with_info else QOS
        self.told = self.create_publisher(String, '/team/pictures', 200)
        for v in self.views:
            for sub in ('color', 'depth') if self.with_depth else ('color',):
                os.makedirs(os.path.join(self.out, *v, sub), exist_ok=False)          # a run is never overwritten
            self.files[v] = open(os.path.join(self.out, *v, 'frames.csv'), 'w', buffering=1)
            self.files[v].write('file,t,x,y,z,qx,qy,qz,qw\n')
            topic = '/{}/color_{}'.format(*v)
            self.create_subscription(Image, topic + '/image', lambda m, v=v: self.on_image(v, self.color, m), qos)
            if self.with_info:
                self.count[v]['no_lens_data'] = 0
                self.create_subscription(CameraInfo, topic + '/camera_info', lambda m, v=v: self.on_info(v, m), qos)
            if self.with_depth:
                self.create_subscription(Image, topic + '/depth_image', lambda m, v=v: self.on_image(v, self.depth, m), qos)
        self.tf = Buffer(cache_time=rclpy.duration.Duration(seconds=30.0))
        TransformListener(self.tf, self)
        # wall clock: the simulation may be slow or stand still, the queues are worked off all the same
        self.create_timer(0.1, self.work, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.create_timer(10.0, self.summary, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_map(self, msg):
        self.map_msg, self.map_heard = msg, self.now()

    def on_other(self, msg):
        p = json.loads(msg.data)
        if (p['robot'], p['camera']) not in self.count:                               # our own are counted when they are saved
            self.wanted.saved((p['x'], p['y'], p['yaw'], p['fov']))

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def needed(self, view, shot):
        """The question for pictures.Selection, or None when it cannot be asked: save_rule all, or no map."""
        if self.wanted is None:
            return None
        now = self.now()
        silent = self.map_heard is None or now - self.map_heard > MAP_SILENT_S
        if silent != self.map_silent:
            self.map_silent = silent
            if silent:
                self.get_logger().warning('no map: every picture is saved until there is one')
            else:
                self.get_logger().info('the map is there: only pictures that are needed are saved')
        if silent:
            return None
        if self.map_read is None or now - self.map_read >= MAP_S:
            self.map_read, m = now, self.map_msg
            o = m.info.origin.position
            self.wanted.use_map(views.ViewMap(np.asarray(m.data, np.int8).reshape(m.info.height, m.info.width), m.info.resolution, (o.x, o.y), self.sides))

        def ask():
            ok = self.wanted.wants(shot)
            self.count[view]['not_needed'] += not ok
            return ok
        return ask

    def on_info(self, view, msg):
        try:
            real = calibration.from_info(msg.width, msg.height, msg.k, msg.d, msg.distortion_model)
        except ValueError as e:
            self.get_logger().error(f'{"/".join(view)}: {e}: no picture is saved', throttle_duration_sec=10.0)
            return
        if view not in self.lens or self.lens[view][0] != real:
            self.lens[view] = (real, calibration.lookup(real, self.want))
            cv2.imwrite(os.path.join(self.out, *view, 'covered.png'), ((self.lens[view][1][0] > -1) * 255).astype(np.uint8))
            self.get_logger().info(f'{"/".join(view)}: lens data {real.w} x {real.h}, {math.degrees(calibration.fov(real)):.1f} deg wide, covers '
                                   f'{100 * calibration.covered(self.lens[view][1]):.0f} % of the picture that is expected')

    def on_image(self, view, box, msg):
        stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        if box is self.color:
            self.count[view]['received'] += 1
        box[view][stamp] = msg
        color, depth = self.color[view], self.depth[view]
        c, e = (min(b, key=lambda s: abs(apart(s, stamp)), default=None) for b in (color, depth))     # one of them is the picture that just came
        if c is not None and (not self.with_depth or e is not None and abs(apart(c, e)) <= PAIR_S):
            self.count[view]['pairs'] += 1
            pair = (c, color.pop(c), depth.pop(e, None))
            if view not in self.newest or not 0 <= apart(c, self.newest[view]) < 0.9 * self.shortest:
                self.newest[view], q = c, self.queue[view]
                self.count[view]['too_slow'] += len(q) == q.maxlen
                q.append(pair)
            for b, own in ((color, c), (depth, e)):                                   # older ones have lost their partner
                for s in [s for s in b if s < own]:
                    del b[s]
                    self.count[view]['no_partner'] += 1
        elif len(box[view]) > WAITING:
            del box[view][min(box[view])]
            self.count[view]['no_partner'] += 1

    def work(self):
        for v in self.views:
            q = self.queue[v]
            while q:
                stamp, color, depth = q[0]
                try:
                    t = self.tf.lookup_transform(self.map_frame, f'{v[0]}/{self.base}', Time(seconds=stamp[0], nanoseconds=stamp[1])).transform
                except TransformException:
                    newest = q[-1][0]
                    if apart(newest, stamp) < WAIT_S and len(q) < WAITING:
                        break                                                         # its position may still come
                    q.popleft()
                    self.count[v]['no_position'] += 1
                    continue
                q.popleft()
                p, o = t.translation, t.rotation
                # the base is on the floor, z = 0. TF puts it 19 mm lower (base_link is at 0 there), and so was every camera until 2026-12-25
                pose = pictures.camera_of_robot(((p.x, p.y, 0.0), (o.x, o.y, o.z, o.w)), self.mounts[v[1]])
                yaw = pictures.heading(pose[1])
                shot = (pose[0][0], pose[0][1], yaw, self.fov)
                if self.full:
                    continue
                place, needed = (p.x, p.y, yaw), self.needed(v, shot)
                waited = needed is not None and v in self.best
                if waited:
                    best = self.best[v].offer(stamp[0] + 1e-9 * stamp[1], place, shot, (stamp, color, depth, pose))
                    if best is None:
                        self.count[v]['not_needed'] = self.best[v].left_out
                        continue
                    place, shot, (stamp, color, depth, pose) = best
                elif not self.keys[v].wants(*place, needed):
                    continue
                if self.save(v, stamp, color, depth, pose):
                    if waited:
                        self.best[v].saved(best)
                    else:
                        self.keys[v].saved(*place)
                        if self.wanted:
                            self.wanted.saved(shot)
                    self.told.publish(String(data=json.dumps({'robot': v[0], 'camera': v[1], 'x': round(shot[0], 3), 'y': round(shot[1], 3),
                                                              'yaw': round(shot[2], 4), 'fov': self.fov})))

    def save(self, view, stamp, color, depth, pose):
        """True when the picture is on the disk."""
        if color.encoding not in ('rgb8', 'bgr8'):
            self.get_logger().error(f'colour picture encoding {color.encoding!r} is not supported: nothing saved', throttle_duration_sec=10.0)
            return False
        img = np.frombuffer(bytes(color.data), np.uint8).reshape(color.height, color.step)[:, :3 * color.width].reshape(color.height, color.width, 3)
        if color.encoding == 'rgb8':
            img = img[:, :, ::-1]
        table = None
        if self.with_info:
            real, table = self.lens.get(view, (None, None))
            if real is None or (real.w, real.h) != (color.width, color.height):
                self.count[view]['no_lens_data'] += 1
                self.get_logger().error('no lens data that fit the picture: not saved', throttle_duration_sec=10.0)
                return False
            img = cv2.remap(img, *table, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)
        if self.camera is None:
            self.describe(img.shape[1], img.shape[0])
        name = f'{self.count[view]["saved"] + 1:06d}'
        folder = os.path.join(self.out, *view)
        ok = cv2.imwrite(os.path.join(folder, 'color', name + '.jpg'), img, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
        if ok and depth is not None:
            if depth.encoding not in DEPTH or (depth.width, depth.height) != (color.width, color.height):
                self.get_logger().error(f'depth picture {depth.encoding} {depth.width} x {depth.height} does not fit: not saved', throttle_duration_sec=10.0)
            else:
                kind, scale = DEPTH[depth.encoding]
                d = np.frombuffer(bytes(depth.data), ('>' if depth.is_bigendian else '<') + kind)
                d = d.reshape(depth.height, depth.step // d.itemsize)[:, :depth.width] * scale
                d = d if table is None else calibration.nearest(d, table)
                ok = cv2.imwrite(os.path.join(folder, 'depth', name + '.png'), pictures.depth_to_png(d), [cv2.IMWRITE_PNG_COMPRESSION, 1])
        if not ok:
            self.get_logger().error('a picture could not be written', throttle_duration_sec=10.0)
            return False
        self.files[view].write(f'{name},{stamp[0]}.{stamp[1]:09d},' + ','.join(f'{v:.6f}' for v in (*pose[0], *pose[1])) + '\n')
        self.count[view]['saved'] += 1
        return True

    def describe(self, width, height):
        """camera.json: what a model needs to know about the cameras. All robots carry the same ones."""
        self.camera = dict(pictures.intrinsics(width, height, self.fov), save_rule=self.rule, fov_rad=self.fov, distortion='none',
                           depth_unit_m=pictures.DEPTH_UNIT_M,
                           real_cameras={'/'.join(v): vars(c) for v, (c, _) in self.lens.items()},
                           mounts={c: {'position': list(p), 'quaternion_xyzw': list(q)} for c, (p, q) in self.mounts.items()},
                           mount_note=f'camera link (x forward, y left, z up) in {self.base}, which is on the floor',
                           robots=sorted({r for r, _ in self.views}),
                           frames_csv='pose of the camera link in the map, as the robot estimated it, at the time t of the picture')
        with open(os.path.join(self.out, 'camera.json'), 'w') as fh:
            json.dump(self.camera, fh, indent=1)

    def say_silence(self):
        """A wrong topic name gives no error by itself: the drive would end without a picture. Real camera only, the simulation may stand still."""
        for v in self.views:
            (was, pairs), c = self.before[v], self.count[v]
            topic = self.resolve_topic_name('/{}/color_{}'.format(*v) + '/image')
            if c['received'] == was:
                self.get_logger().error(f'no colour picture on {topic} for 10 s: nothing is saved')
            elif c['pairs'] == pairs:
                self.get_logger().error(f'colour pictures come on {topic}, but no depth picture within {PAIR_S * 1000:.0f} ms of one on '
                                        f'{self.resolve_topic_name("/{}/color_{}".format(*v) + "/depth_image")}: nothing is saved')
            self.before[v] = (c['received'], c['pairs'])

    def summary(self):
        if self.with_info:
            self.say_silence()
        free = shutil.disk_usage(self.out).free
        if free < self.min_free and not self.full:
            self.full = True
            self.get_logger().error(f'only {free / 1e9:.1f} GB left on the disk: no more pictures are saved, the mission goes on')
        with open(os.path.join(self.out, 'summary.json.new'), 'w') as fh:
            json.dump({'cameras': {'/'.join(v): c for v, c in self.count.items()}, 'saved': sum(c['saved'] for c in self.count.values()),
                       'stopped_disk_full': self.full}, fh, indent=1)
        os.replace(os.path.join(self.out, 'summary.json.new'), os.path.join(self.out, 'summary.json'))


def main():
    rclpy.init()
    node = PictureRecorder()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.summary()


if __name__ == '__main__':
    main()
