"""Gazebo scenario ``uf_assemble`` = the ONE new trial type 'assemble_scattered_then_navigate'
(docs/EXPERIMENT_FORMATION_ASSEMBLY.md). One fresh session = one (layout seed, formation).

  regress.sh <prefix> uf_assemble:<formation>:<seed>@warehouse#<seed>        (GUI=1 for Gazebo GUI + RViz)

Steps (every number from simulation ground truth, label GAZEBO-EXECUTED):
  1. the swarm is deployed at the seed's scattered layout (checked against prior_map.deployment);
  2. t0 = the EXECUTE request of ConfigureFormation (first assembly from AWAITING_FORMATION);
  3. assembled = all 7 within the mission's slot tolerances for 10 s continuously (HoldTracker);
  4. assembly metrics are frozen; ONE navigation goal D-03 (W1) is sent directly;
  5. a static formation that did not move: NAV_REFUSED_STATIC + the exact phase text / events (nothing tuned);
  6. separate step 'return-to-column + navigate' (NOT part of the assembly time) for static formations.
Simulation evidence only (not physical safety)."""

import json
import math
import os
import re
import subprocess
import time
from datetime import datetime

from visualization_msgs.msg import Marker, MarkerArray

from langrobot_formation import assembly_experiment as ae
from langrobot_formation import formation_catalog as fc

from probe import OUT, ROBOTS
from probe_demo import GOAL_STATUS, Mission, wait_ready
from probe_faults import goal_pub
from probe_safety import watch_motion
from probe_universal import UF, plan_dict, run_transition, slot_errors

TOL_POS, TOL_YAW = 0.15, 0.25
_HERE = os.path.dirname(
    os.path.realpath(__file__)
)  # swarm_warehouse.yaml assembly.position_tolerance / yaw_tolerance


def sh(cmd, timeout=20):
    try:
        p = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout, shell=isinstance(cmd, str))
        return (p.stdout + p.stderr).strip()
    except Exception as ex:  # noqa: BLE001
        return f'ERR {ex}'


def git_state():
    here = _HERE
    top = sh(['git', '-C', here, 'rev-parse', '--show-toplevel'])
    return {
        'toplevel': top,
        'commit': sh(['git', '-C', top, 'rev-parse', 'HEAD']),
        'branch': sh(['git', '-C', top, 'rev-parse', '--abbrev-ref', 'HEAD']),
        'dirty_files': [
            ln for ln in sh(['git', '-C', top, 'status', '--porcelain']).splitlines() if ln.strip()
        ],
    }


def code_hashes():
    """SHA-256 of the code that runs the trial, taken when the probe starts (module import)."""
    import langrobot_formation

    pkg = os.path.dirname(os.path.realpath(langrobot_formation.__file__))
    files = [
        os.path.join(_HERE, f)
        for f in (
            'probe.py',
            'probe_assembly.py',
            'probe_universal.py',
            'probe_demo.py',
            'probe_safety.py',
            'probe_faults.py',
        )
    ]
    files += [
        os.path.join(pkg, f)
        for f in (
            'swarm_mission.py',
            'assembly_experiment.py',
            'formation_feasibility.py',
            'multi_robot_assembly.py',
            'formation_catalog.py',
            'trajectory.py',
            'follower_controller.py',
        )
    ]
    return {
        os.path.relpath(f, os.path.dirname(pkg))
        if f.startswith(pkg)
        else os.path.basename(f): ae.sha256_file(f)
        for f in files
    }


def package_paths():
    import langrobot_formation
    import langrobot_msgs

    out = {
        'langrobot_formation': ae.package_origin(langrobot_formation),
        'langrobot_msgs': ae.package_origin(langrobot_msgs),
        'ros2 pkg prefix langrobot_formation': sh('ros2 pkg prefix langrobot_formation'),
        'ros2 pkg prefix langrobot_bringup': sh('ros2 pkg prefix langrobot_bringup'),
        'swarm_mission process': sh('pgrep -af "lib/langrobot_formation/swarm_mission" | head -1'),
        'PYTHONPATH_head': os.environ.get('PYTHONPATH', '').split(':')[:3],
    }
    out['from_live_tree'] = any('/ackermann_ws/src/ackermann_robot/' in str(v) for v in out.values())
    return out


def bash_out(text):
    return text[-1500:]


def frame_gazebo(x, y, z):
    """Gazebo GUI camera straight down over (x, y) at height z (the default view shows 7 dots)."""
    req = (f'pose: {{position: {{x: {x:.2f}, y: {y:.2f}, z: {z}}}, '
           'orientation: {x: 0, y: 0.7071068, z: 0, w: 0.7071068}}')
    r = sh(['ign', 'service', '-s', '/gui/move_to/pose', '--reqtype', 'ignition.msgs.GUICamera',
            '--reptype', 'ignition.msgs.Boolean', '--timeout', '4000', '--req', req], 10)
    time.sleep(8.0)                 # the GUI animates the move slowly at a low real-time factor
    return r


def gazebo_png(path):
    """Gazebo's own Screenshot plugin (renders the 3D view; no screen grab, so no XWayland artefacts)."""
    r = sh(['ign', 'service', '-s', '/gui/screenshot', '--reqtype', 'ignition.msgs.StringMsg',
            '--reptype', 'ignition.msgs.Boolean', '--timeout', '5000', '--req', f'data: "{path}"'], 12)
    for _ in range(20):
        if os.path.exists(path) and os.path.getsize(path) > 0:
            break
        time.sleep(0.5)
    return r


VIEW = {'centre': (-2.4, 0.0)}      # set per layout from the scattered starts (ae.view_centre)
CAMERA_Z = {'start_scattered': 12.0, 'assembled': 6.0, 'failed': 6.0}


def evidence(n, tag, shots=False):
    """ros2 node list + topic hz (CLAUDE.md s.1 evidence) and, with a display, Gazebo + RViz images."""
    d = os.path.dirname(os.path.abspath(__file__))
    out = {
        'tag': tag,
        'ros2_node_list': sh('ros2 node list'),
        'topic_hz_clock': bash_out(sh('timeout 8 ros2 topic hz --window 20 /clock', 12)),
        'topic_hz_formation_plan': 'latched, event driven (no hz)',
    }
    if shots and os.environ.get('GUI') == '1':
        cx, cy = VIEW['centre']
        out['gazebo_camera'] = frame_gazebo(cx, cy, CAMERA_Z.get(tag, 6.0))
        sd = os.path.join(OUT, 'screens', tag)
        os.makedirs(sd, exist_ok=True)
        out['gazebo_screenshot_service'] = gazebo_png(os.path.join(sd, 'gazebo.png'))
        which = 'RViz Gazebo' if os.environ.get('SHOT_COMPARE') == '1' else 'RViz'
        out['screenshots'] = sh(f'QT_QPA_PLATFORM=xcb python3 {d}/screenshot.py {sd} {which}', 90)
        if os.environ.get('SHOT_COMPARE') == '1':
            os.replace(os.path.join(sd, 'gazebo.png'), os.path.join(sd, 'gazebo_xwd.png'))
            gazebo_png(os.path.join(sd, 'gazebo.png'))
    return out


def planned_row(seed, formation):
    p = os.environ.get('ASSEMBLY_PLANNED')
    if not p or not os.path.exists(p):
        return None
    doc = json.load(open(p))
    for r in doc['plans']:
        if r['seed'] == seed and r['formation'] == formation:
            return r
    return None


def drive(n, m, uf, goal, timeout_sim=300.0):
    """One NavigateToPose goal (world frame, yaw in degrees as in tier2_matrix.W). Ground-truth goal error."""
    gx, gy, gyaw = goal[0], goal[1], math.radians(goal[2])
    n.wait_for(lambda: goal_pub(n).get_subscription_count() >= 1, 180, 'bt_navigator goal subscription')
    uf.reset_monitor()
    t0, w0 = n.now(), time.time()
    before = m.nav[0] if m.nav else None
    m.goal_world(gx, gy, gyaw)
    started, st, d0 = False, None, n.gt['leader']
    while n.now() - t0 < timeout_sim and time.time() - w0 < 8 * timeout_sim:
        n.spin(0.2)
        uf.monitor()
        if m.nav and m.nav[0] != before:
            st = m.nav[1]
            started |= st in (1, 2)
            if started and st in (4, 5, 6) and all(n.speed(r) < 0.02 for r in ROBOTS):
                break
    n.spin(1.0)
    x, y, _ = n.gt['leader']
    return {
        'result': GOAL_STATUS.get(st, 'NO GOAL') if m.nav and m.nav[0] != before else 'NO GOAL',
        'started': started,
        'time_to_goal_sim_s': round(n.now() - t0, 1),
        'wall_s': round(time.time() - w0, 1),
        'goal_world': [gx, gy, gyaw],
        'goal_error_m': round(math.hypot(x - gx, y - gy), 3),
        'leader_start': [round(v, 3) for v in d0],
        'leader_end': [round(x, 3), round(y, 3)],
        'min_footprint_gap_m': round(uf.min_gap['pair'], 3),
        'min_gap_pair': uf.min_gap['who'],
        'min_obstacle_gap_m': round(uf.min_gap['obstacle'], 3),
        'collisions': list(n.collisions),
        'contacts': list(n.contacts),
    }


def launch_log_tail(since_lines):
    p = os.path.join(OUT, 'launch.log')
    try:
        with open(p, errors='replace') as fh:
            lines = fh.read().splitlines()
    except OSError:
        return [], 0
    return lines[since_lines:], len(lines)


class SlotMarkers:
    """Slot ghosts for RViz (topic /assembly_experiment/slots): the mission draws none after an EXECUTE.
    Green = the robot of that slot is within tolerance (ground truth), red = not yet."""

    def __init__(self, n, m):
        self.n, self.m, self.last = n, m, -1e9
        self.pub = n.create_publisher(MarkerArray, '/assembly_experiment/slots', 10)

    def publish(self, plan, errors, tol_p, tol_y, force=False):
        if not force and self.n.now() - self.last < 0.5:
            return
        self.last = self.n.now()
        owner = {int(k): int(r) for r, k in zip(plan.robot_id, plan.slot, strict=True)}
        arr = MarkerArray()
        for k in range(len(plan.slot_x)):
            mx, my, myaw = (float(v) for v in self.m.to_map(plan.slot_x[k], plan.slot_y[k], plan.slot_yaw[k]))
            e = errors.get(ROBOTS[owner[k] - 1]) if k in owner else None
            ok = e is not None and e[0] <= tol_p and e[1] <= tol_y
            col = (0.1, 0.9, 0.2) if ok else (1.0, 0.25, 0.1)
            for ns, kind in (('slot', Marker.CUBE), ('slot_label', Marker.TEXT_VIEW_FACING)):
                mk = Marker()
                mk.header.frame_id, mk.header.stamp = 'map', self.n.get_clock().now().to_msg()
                mk.ns, mk.id, mk.type, mk.action = ns, k, kind, Marker.ADD
                mk.pose.position.x, mk.pose.position.y = mx, my
                mk.color.r, mk.color.g, mk.color.b = col
                if kind == Marker.CUBE:
                    mk.pose.position.z = 0.05
                    mk.pose.orientation.z, mk.pose.orientation.w = math.sin(myaw / 2), math.cos(myaw / 2)
                    mk.scale.x, mk.scale.y, mk.scale.z = 0.34, 0.21, 0.06
                    mk.color.a = 0.7
                else:
                    mk.pose.position.z = 0.5
                    mk.scale.z, mk.color.a = 0.22, 1.0
                    mk.text = f'slot {k}' + (f' ID{owner[k]}' if k in owner else '')
                arr.markers.append(mk)
        self.pub.publish(arr)


# captured at probe start, BEFORE the simulation is ready: what the run really executes
PROBE_START = {'git': None, 'code_sha256': None}


def probe_start_state():
    PROBE_START['git'] = git_state()
    PROBE_START['code_sha256'] = code_hashes()
    PROBE_START['at'] = datetime.now().astimezone().isoformat()


def sc_assemble(n, args):
    if PROBE_START['git'] is None:
        probe_start_state()
    a = args.rest[0].split(':') if args.rest else []
    env, name, seed = (a + ['warehouse', 'column', '1'][len(a) :])[:3]
    seed = int(seed)
    wall0 = time.time()
    res = {
        'trial_type': 'assemble_scattered_then_navigate',
        'label': ae.EXECUTED,
        'env': env,
        'formation': name,
        'seed': seed,
        'pass': False,
    }
    m, uf = Mission(n), UF(n, env)
    slots = SlotMarkers(n, m)
    res['ready'] = wait_ready(n, m)
    if not res['ready']:
        res['status'], res['reason'] = 'FAILED', 'deployment / fleet did not become ready'
        return res
    # ---- manifest (written once, exclusive) ---------------------------------------------------------------
    import yaml
    from ament_index_python.packages import get_package_share_directory as share

    world = os.path.join(share('ackermann_simulation'), 'worlds/warehouse.sdf')
    b = share('langrobot_bringup')
    cfg = yaml.safe_load(open(os.path.join(b, 'config/swarm_warehouse.yaml')))
    planner = ae.OfflinePlanner(cfg, world, os.path.join(b, 'config/robots.yaml'))
    layout = planner.layout(seed, world)
    observed = {r: n.gt[r] for r in ROBOTS}
    res['layout'] = {
        'sha256': layout['sha256'],
        'max_position_difference_to_spawn_m': round(ae.pose_difference(layout, observed), 3),
    }
    planned = planned_row(seed, name)
    res['planned_recomputed'] = planned
    res['planned_layout_matches'] = bool(planned) and planned['layout_sha256'] == layout['sha256']
    man = ae.build_manifest(
        trial_type='assemble_scattered_then_navigate',
        git_commit=PROBE_START['git']['commit'],
        git_dirty=bool(PROBE_START['git']['dirty_files']),
        git=PROBE_START['git'],
        git_at_manifest_time=git_state()['commit'],
        code_sha256_at_probe_start=PROBE_START['code_sha256'],
        probe_started_at=PROBE_START['at'],
        rviz_config=os.environ.get('RVIZ_CONFIG', ''),
        world_file=world,
        world_sha256=ae.sha256_file(world),
        swarm_config_sha256=ae.sha256_file(os.path.join(b, 'config/swarm_warehouse.yaml')),
        seed=seed,
        layout_sha256=layout['sha256'],
        layout=layout,
        formation=name,
        order_in_layout=os.environ.get('ASSEMBLY_ORDER', ''),
        attempt=os.environ.get('ASSEMBLY_ATTEMPT', '1'),
        ros_distro=os.environ.get('ROS_DISTRO'),
        ros_core_version=sh('dpkg-query -W -f=\'${Version}\' ros-humble-ros-core'),
        gazebo_version=sh('ign gazebo --versions'),
        start_time=datetime.now().astimezone().isoformat(),
        package_paths=package_paths(),
        gui=os.environ.get('GUI') == '1',
        tolerances={
            'position_m': TOL_POS,
            'yaw_rad': TOL_YAW,
            'static_yaw_rad': ae.STATIC_YAW_TOL,
            'hold_s': ae.HOLD_S,
            'source': 'swarm_warehouse.yaml assembly.*; swarm_mission.py static_yaw_tolerance',
        },
    )
    ae.write_new(os.path.join(OUT, 'manifest.json'), man)
    res['manifest_package_paths'] = man['package_paths']
    if man['package_paths']['from_live_tree']:
        res['status'], res['reason'] = 'FAILED', 'run imports from the live tree, not the worktree: aborted'
        return res
    n.spin(3.0)
    VIEW['centre'] = ae.view_centre([(n.gt[r][0], n.gt[r][1]) for r in ROBOTS])
    res['view_centre_world'] = VIEW['centre']
    res['evidence_start'] = evidence(n, 'start_scattered', shots=True)
    # ---- step 1: assemble ---------------------------------------------------------------------------------
    shape = fc.build(name, {})
    drivable = bool(shape.drivable)
    tol_y = TOL_YAW if drivable else ae.STATIC_YAW_TOL
    tracker = ae.HoldTracker(len(ROBOTS), TOL_POS, tol_y, ae.HOLD_S)
    uf.reset_monitor()
    t0, w0, ev0 = n.now(), time.time(), len(n.events)
    log0 = launch_log_tail(0)[1]
    req = uf.request(name, {}, execute=True)
    res['request'] = req
    res['t0_sim_s'] = round(t0, 2)
    if not req['accepted']:
        res['status'], res['reason'] = 'FAILED', 'request refused by the mission: ' + str(req['reason'])
        return res
    rid, last, state_at = req['request_id'], None, {}
    why = ''
    while True:
        n.spin(0.1)
        uf.monitor()
        mine = [p for p in uf.plans if p.request_id == rid]
        if mine:
            last = mine[-1]
            state_at.setdefault(last.state, round(n.now() - t0, 1))
            if last.slot_x:
                errs_now = slot_errors(n, last)
                tracker.update(n.now() - t0, errs_now)
                slots.publish(last, errs_now, TOL_POS, tol_y)
        if tracker.assembled_at is not None:
            break
        if last is not None and last.state in ('FROZEN', 'FAILED', 'REJECTED'):
            why = f'plan state {last.state}: {last.reason}'
            break
        if n.now() - t0 > ae.ASSEMBLY_TIMEOUT_SIM_S or time.time() - w0 > 8 * ae.ASSEMBLY_TIMEOUT_SIM_S:
            why = f'TIMEOUT: not assembled within {ae.ASSEMBLY_TIMEOUT_SIM_S:.0f} s sim time'
            break
    asm = {
        'status': 'ASSEMBLED' if tracker.assembled_at is not None else 'FAILED',
        'reason': why,
        'assembled_at_s': None if tracker.assembled_at is None else round(tracker.assembled_at, 2),
        'executed_assembly_time_s': None if tracker.assembled_at is None else round(tracker.assembled_at, 1),
        'planning_latency_s': state_at.get('EXECUTING'),
        'executing_to_assembled_s': None
        if tracker.assembled_at is None or 'EXECUTING' not in state_at
        else round(tracker.assembled_at - state_at['EXECUTING'], 1),
        'hold_s': ae.HOLD_S,
        'hold_window_breaks': tracker.breaks,
        'tolerance': [TOL_POS, tol_y],
        'drivable': drivable,
        'plan_state_times_s': state_at,
        'wall_s': round(time.time() - w0, 1),
        'plan': plan_dict(last),
        'slot_errors_gt_end': slot_errors(n, last) if last is not None and last.slot_x else {},
        'min_footprint_gap_m': round(uf.min_gap['pair'], 3),
        'min_gap_pair': uf.min_gap['who'],
        'min_obstacle_gap_m': round(uf.min_gap['obstacle'], 3),
        'collisions': list(n.collisions),
        'contacts': list(n.contacts),
        'travelled_gt_m': {r: round(n.travelled(r, t0), 3) for r in ROBOTS},
        'fleet_events': list(n.events[ev0:]),
    }
    asm['total_path_m'] = round(sum(asm['travelled_gt_m'].values()), 3)
    lines, _ = launch_log_tail(log0)
    asm['correction_passes_log'] = sum('FORMATION CORRECTION pass' in ln for ln in lines)
    asm['replans_log'] = sum(bool(re.search(r'replan|re-plan', ln, re.I)) for ln in lines)
    asm['metrics_correction_passes'] = (asm['plan'] or {}).get('metrics', {}).get('correction_passes')
    res['assembly'] = asm
    res['status'] = asm['status']
    res['reason'] = why
    if asm['status'] != 'ASSEMBLED':
        res['evidence_end'] = evidence(n, 'failed', shots=True)
        return res
    # the mission's own terminal state (static: STATIC_HOLD; drivable: READY after the column verification)
    if drivable:
        res['mission_phase_after'] = m.wait_phase(('READY', 'FAILED', 'STUCK'), 600)
    else:
        n.wait_for(
            lambda: m.phase in ('STATIC_HOLD', 'TRANSITION_FROZEN', 'FAILED'), 120, 'mission terminal phase'
        )
        res['mission_phase_after'] = m.phase
    asm['mission_phase_after'] = res['mission_phase_after']
    asm['mission_terminal_time_s'] = round(n.now() - t0, 1)
    res['evidence_assembled'] = evidence(n, 'assembled', shots=True)
    res['hold_still'] = watch_motion(n, 3.0)
    # ---- step 2: ONE navigation goal D-03 straight after the assembly ------------------------------------
    lines0 = launch_log_tail(0)[1]
    ev1, ph0 = len(n.events), n.phase
    if drivable:
        d = drive(n, m, uf, ae.ROUTE_D03[2])
        res['nav'] = dict(ae.nav_record(True, None, d['result']), route=ae.ROUTE_D03[0], **d)
    else:
        x0, y0, _ = n.gt['leader']
        before = m.nav[0] if m.nav else None
        m.goal_world(ae.ROUTE_D03[2][0], ae.ROUTE_D03[2][1], math.radians(ae.ROUTE_D03[2][2]))
        mot = watch_motion(n, 10.0)
        new_lines, _ = launch_log_tail(lines0)
        msg = {
            'phase_text_after_goal': n.phase,
            'phase_text_before_goal': ph0,
            'fleet_events': list(n.events[ev1:]),
            'launch_log_lines_mentioning_goal_or_static': [
                ln[-260:] for ln in new_lines if re.search(r'goal|static|refus', ln, re.I)
            ][:12],
            'nav2_goal_status': GOAL_STATUS.get(m.nav[1])
            if m.nav and m.nav[0] != before
            else 'no new Nav2 goal',
            'leader_moved_m': mot['moved_m']['leader'],
            'motion': mot,
        }
        refused = mot['moved_m']['leader'] < 0.03
        res['nav'] = dict(
            ae.nav_record(False, json.dumps(msg) if refused else None, None if refused else 'MOVED'),
            route=ae.ROUTE_D03[0],
            observed=msg,
        )
        if not refused:  # unexpected: record, then stop the goal; tune nothing
            res['nav']['outcome'] = 'NAV_MOVED_STATIC_UNEXPECTED'
            n.spin(0.1)
        res['evidence_nav_static'] = evidence(n, 'nav_static')
        # ---- step 3 (separate; not part of the assembly time): return-to-column + navigate ---------------
        rc = {'label': 'return-to-column + navigate (separate step, not assembly timing)'}
        rc['transition'], mc = run_transition(n, uf, 'column', {})
        rc['transition_outcome'] = (
            'executed'
            if rc['transition'].get('mission_phase_after') == 'READY'
            else (
                'refused'
                if not rc['transition'].get('request', {}).get('accepted')
                else 'planned_not_executed'
            )
        )
        if rc['transition_outcome'] == 'executed':
            rc['nav'] = drive(n, m, uf, ae.ROUTE_D03[2])
        res['return_to_column'] = rc
    res['evidence_end'] = evidence(n, 'end')
    a_ = res['assembly']
    res['violation'] = bool(a_['collisions'] or a_['contacts'] or a_['min_footprint_gap_m'] < 0.10)
    res['pass'] = bool(res['status'] == 'ASSEMBLED' and not res['violation'])
    res['wall_total_s'] = round(time.time() - wall0, 1)
    return res


SCENARIOS = {'uf_assemble': sc_assemble}
