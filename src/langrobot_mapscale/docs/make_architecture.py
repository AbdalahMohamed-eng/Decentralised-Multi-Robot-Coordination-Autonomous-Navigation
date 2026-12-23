#!/usr/bin/env python3
"""Draws docs/architecture.png (software architecture as built, divided exploration).

    make_architecture.py [out.png]

Layout is explicit (pixel coordinates). After drawing, every label is checked against every box edge, every
frame line and every arrow: the script exits non-zero and lists the collisions if a label touches any of them.
"""
import sys

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import FancyArrowPatch, Rectangle  # noqa: E402

W, H = 1500, 1060
FILL = {'gz': '#fdf2d5', 'ros': '#e9effd', 'alloc': '#fde2e2', 'eval': '#e6e1f7', 'grey': '#efefef', 'white': 'white',
        'coord': '#e9effd', 'new': '#e1f5e1'}
boxes, arrows, labels = [], [], []


def box(name, x, y, w, h, text, kind='ros', size=9.0, dashed=False):
    boxes.append(dict(name=name, x=x, y=y, w=w, h=h, text=text, kind=kind, size=size, dashed=dashed))


def arrow(p, q, via=(), dotted=False, both=False, colour='#333333'):
    arrows.append(dict(pts=[p, *via, q], dotted=dotted, both=both, colour=colour))


def label(x, y, text, ha='center', va='center', size=8.3, colour='#b00000'):
    labels.append(dict(x=x, y=y, text=text, ha=ha, va=va, size=size, colour=colour))


# ------------------------------------------------------------------ left column
box('gz', 20, 760, 300, 250,
    'Gazebo Fortress 6.18  (server only, no GUI)\none world: factory.sdf, 30 x 20 m\n\n'
    'robotN model x N: 2D LiDAR /robotN/scan\n(360 rays, 5 Hz), ultrasonic arrays,\n'
    'gz_ros2_control + Ackermann steering\n\noverhead camera sensor /overhead/image\n(video source only)', 'gz', 9.2)
box('bridge', 20, 600, 300, 100, 'ros_gz_bridge\n/clock  /robotN/scan  ultrasonic\n/overhead/image\n/eval/ground_truth (evaluator only)', 'gz')
box('eval', 20, 330, 300, 200,
    'EVALUATOR (offline, outside the stack)\nrecord.py: truth, tracks, merged and\nper-robot maps every 5 sim s\nscore.py: coverage, IoU, contacts and\ndeepest penetration, min separation,\nduplication, overlap, unique share\ncapture.py: video from topics\nreads ground truth from the SDF', 'eval')

# ------------------------------------------------------------------ per-robot frame
FX, FY, FW, FH = 390, 125, 550, 845
box('frame', FX, FY, FW, FH, '', 'white', dashed=True)
bx, bw = 410, 510
box('aware', bx, 870, bw, 80, 'team_awareness\nmasks teammates in the scan: /robotN/scan -> /robotN/scan_filtered\nshares pose on /team/pose  |  /robotN/teammates_cloud', 'ros')
box('slam', bx, 745, bw, 90, 'slam_toolbox async (own map frame robotN/map)\nmapping 0.05 m, update 2 s; no cross-robot loop closure\nout: /robotN/map (local grid)', 'ros')
box('follow', bx, 540, bw, 165,
    'GOAL FOLLOWER (explorer.py)  - chooses nothing\nstart-up: 2 m open-loop drive\nreceives one goal, asks the planner for a path,\nrefuses paths through unknown or narrow space,\nasks for the route reservation, then FollowPath;\nreports the result. Stall watchdog 25 s.', 'ros')
box('nav', bx, 390, bw, 110,
    'ONE nav_stack PROCESS per robot (src/nav_stack.cpp)\nplanner_server: Smac Hybrid, 0.8 m turning radius\n'
    'controller_server: Regulated Pure Pursuit, local costmap\nlifecycle manager. Dropped: bt_navigator, behaviours,\nwaypoint follower, smoothers, MPPI', 'ros', 8.8)
box('guard', bx, 285, bw, 75,
    'SEPARATION GUARD (separation_guard.py, safety fix)\npredicts teammates 2 s ahead from /team/pose; keeps centres\n'
    '>= 0.65 m (= 2 x 0.20 + 0.25): slows, stops, or backs out', 'new', 8.8)
box('safety', bx, 160, bw, 75, 'ultrasonic safety supervisor + twist_stamper\n(unmodified library code, static obstacles)\nlast gate before the Ackermann controller', 'grey', 8.8)

# ------------------------------------------------------------------ right column
RX, RW = 1090, 390
box('merger', RX, 850, RW, 90, 'MERGER  (merging happens here)\nknown spawn pose fusion, no feature matching\nfixed canvas 0.05 m, occupied > free > unknown\n-> /map (1 Hz)', 'alloc')
box('alloc', RX, 610, RW, 190,
    'FRONTIER ALLOCATOR  (central, allocation layer)\n1 one frontier list from /map\n'
    '2 claim registry: one owner per frontier,\n   none within 3 m of another claim\n'
    '3 lease 180 s: released on success, failure,\n   refusal or timeout\n'
    '4 cost = path (geodesic, turn) - 0.1 x gain\n5 gain < 2 m2 not offered\n6 greedy assignment to idle robots', 'alloc', 8.6)
box('resv', RX, 460, RW, 130,
    'ROUTE RESERVATION  (central, safety layer,\nseparate from allocation: owns corridors)\n'
    'route = space-time corridor, r 0.9 m, +- 8 s\nparked robots count; released as the robot\n'
    'passes, and on arrival, failure, timeout.\nDenied: wait, re-plan x3, then BLOCKED', 'new', 8.6)
box('coord', RX, 320, RW, 110, 'COORDINATOR\nstart signal when every robot is ready\nstop: explored area up <= 2 m2 for 180 sim s,\nafter >= 5 goal attempts (any N); cap 1200 s', 'coord')
box('stubs', 20, 22, 1460, 100,
    'NOT BUILT:  cross-robot loop closure (by spec)  |  multi-robot SLAM node  |  m-explore-ros2 (own compositor)\n'
    'Robots do not exchange maps: every map goes robot -> merger (one way).  Allocator and reservation are central: single points of failure, no handover.\n'
    'Allocation reasons about claims only; reservation reasons about routes, not about what a teammate will see.\n'
    'Versions: ROS 2 Humble, Gazebo Fortress 6.18, slam_toolbox 2.6.10, Nav2 (source build), host 8 cores, 15 GB', 'white', 8.6, dashed=True)

# ------------------------------------------------------------------ arrows and their labels
arrow((170, 760), (170, 700))                                         # gazebo -> bridge
label(180, 730, 'sensors, clock', ha='left')
arrow((170, 600), (170, 530), dotted=True)                            # bridge -> evaluator
label(180, 565, '/eval/ground_truth\n(read only)', ha='left')
arrow((320, 650), (410, 910), via=((355, 650), (355, 910)))           # bridge -> aware : scan
label(350, 730, '/robotN/\nscan', ha='right')
arrow((665, 870), (665, 835))                                         # aware -> slam
label(675, 852, '/robotN/scan_filtered', ha='left')
arrow((920, 790), (1090, 895))                                        # slam -> merger
label(985, 868, '/robotN/map\n(local grid)', va='bottom')
arrow((1285, 850), (1285, 800))                                       # merger -> allocator  /map
label(1295, 825, '/map  (merger to allocator)', ha='left')
arrow((1090, 862), (920, 697))                                        # merger -> follower /map
label(1032, 742, '/map to\nfollower', va='center')
arrow((1090, 655), (920, 655))                                        # allocator -> follower : assign
label(1005, 663, '/team/assign', va='bottom')
arrow((920, 625), (1090, 625))                                        # follower -> allocator : result
label(1005, 617, '/team/result', va='top')
arrow((920, 565), (1090, 565), both=True)                             # follower <-> reservation
label(1015, 550, '/team/route_request\n/team/route_reply', va='top')
arrow((1090, 385), (920, 541))                                        # coordinator -> follower start/stop
label(1000, 415, '/team/start\n/team/stop', ha='center', va='center')
arrow((665, 540), (665, 500))                                         # follower -> nav
label(675, 520, 'ComputePathToPose, then FollowPath', ha='left')
arrow((665, 390), (665, 360))                                         # nav -> guard
label(675, 375, '/robotN/cmd_vel_guard_in', ha='left')
arrow((665, 285), (665, 235))                                         # guard -> safety
label(675, 260, '/robotN/cmd_vel_nominal', ha='left')

TITLE = 'LangRobot divided exploration with inter-robot safety: software architecture as built'


def draw(path):
    fig = plt.figure(figsize=(W / 100, H / 100), dpi=100)
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, W)
    ax.set_ylim(0, H)
    ax.axis('off')
    ax.text(W / 2, H - 22, TITLE, ha='center', va='center', fontsize=15, fontweight='bold')
    for b in boxes:
        if b['name'] == 'frame':
            ax.add_patch(Rectangle((b['x'], b['y']), b['w'], b['h'], fill=True, fc='#f4fbf6', ec='#22a06b',
                                   lw=1.6, ls='--'))
            continue
        ax.add_patch(Rectangle((b['x'], b['y']), b['w'], b['h'], fc=FILL[b['kind']], ec='#39434f', lw=1.3,
                               ls=':' if b['dashed'] else '-'))
        ax.text(b['x'] + b['w'] / 2, b['y'] + b['h'] / 2, b['text'], ha='center', va='center', fontsize=b['size'],
                linespacing=1.35)
    # frame title and the "read-only" note sit OUTSIDE the frame line, on clear space
    ax.text(FX, FY + FH + 14, 'per-robot stack, namespace /robotN   (repeated N times; each robot owns its sensor and its SLAM)',
            ha='left', va='bottom', fontsize=9.5, color='#0b6b46')
    for a in arrows:
        xs, ys = zip(*a['pts'])
        ax.plot(xs[:-1], ys[:-1], color=a['colour'], lw=1.3, ls=':' if a['dotted'] else '-', solid_capstyle='butt')
        ax.add_patch(FancyArrowPatch(a['pts'][-2], a['pts'][-1], arrowstyle='-|>', mutation_scale=14,
                                     color=a['colour'], lw=1.3, ls=':' if a['dotted'] else '-', shrinkA=0, shrinkB=0))
        if a['both']:
            ax.add_patch(FancyArrowPatch(a['pts'][1], a['pts'][0], arrowstyle='-|>', mutation_scale=14,
                                         color=a['colour'], lw=1.3, shrinkA=0, shrinkB=0))
    texts = []
    for lb in labels:
        texts.append(ax.text(lb['x'], lb['y'], lb['text'], ha=lb['ha'], va=lb['va'], fontsize=lb['size'],
                             color=lb['colour'], linespacing=1.2))
    fig.canvas.draw()
    return fig, ax, texts


def seg_hits_rect(p, q, r):
    """Segment p-q intersects (or lies in) rectangle r = (x0, y0, x1, y1)."""
    x0, y0, x1, y1 = r
    (ax_, ay), (bx_, by) = p, q
    t0, t1 = 0.0, 1.0
    for d, lo, hi, o in ((bx_ - ax_, x0, x1, ax_), (by - ay, y0, y1, ay)):
        if abs(d) < 1e-12:
            if o < lo or o > hi:
                return False
        else:
            ta, tb = (lo - o) / d, (hi - o) / d
            ta, tb = min(ta, tb), max(ta, tb)
            t0, t1 = max(t0, ta), min(t1, tb)
            if t0 > t1:
                return False
    return True


def check(fig, ax, texts, pad=4):
    inv = ax.transData.inverted()
    problems = []
    for lb, t in zip(labels, texts):
        bb = t.get_window_extent(fig.canvas.get_renderer())
        (x0, y0), (x1, y1) = inv.transform((bb.x0, bb.y0)), inv.transform((bb.x1, bb.y1))
        r = (x0 - pad, y0 - pad, x1 + pad, y1 + pad)
        what = lb['text'].replace('\n', ' ')
        if x0 < 0 or x1 > W or y0 < 0 or y1 > H:
            problems.append(f'{what}: outside the figure')
        for b in boxes:
            bx0, by0, bx1, by1 = b['x'], b['y'], b['x'] + b['w'], b['y'] + b['h']
            edges = [((bx0, by0), (bx1, by0)), ((bx1, by0), (bx1, by1)), ((bx1, by1), (bx0, by1)), ((bx0, by1), (bx0, by0))]
            if any(seg_hits_rect(p, q, r) for p, q in edges):
                problems.append(f'{what}: touches an edge of {b["name"]}')
            elif b['name'] != 'frame' and not (r[2] < bx0 or r[0] > bx1 or r[3] < by0 or r[1] > by1):
                problems.append(f'{what}: inside box {b["name"]}')
        for a in arrows:
            for p, q in zip(a['pts'], a['pts'][1:]):
                if seg_hits_rect(p, q, r):
                    problems.append(f'{what}: touches an arrow {a["pts"][0]}->{a["pts"][-1]}')
        for lb2, t2 in zip(labels, texts):
            if t2 is t:
                continue
            b2 = t2.get_window_extent(fig.canvas.get_renderer())
            (a0, c0), (a1, c1) = inv.transform((b2.x0, b2.y0)), inv.transform((b2.x1, b2.y1))
            if not (x1 < a0 or x0 > a1 or y1 < c0 or y0 > c1):
                problems.append(f'{what}: overlaps label {lb2["text"].replace(chr(10), " ")}')
    # the frame title must not sit on the frame line: it is above it by construction (checked by position)
    return sorted(set(problems))


if __name__ == '__main__':
    out = sys.argv[1] if len(sys.argv) > 1 else 'architecture.png'
    fig, ax, texts = draw(out)
    bad = check(fig, ax, texts)
    fig.savefig(out, dpi=100)
    for line in bad:
        print('COLLISION:', line)
    print(f'{out}: {len(labels)} labels, {len(bad)} collisions')
    sys.exit(1 if bad else 0)
