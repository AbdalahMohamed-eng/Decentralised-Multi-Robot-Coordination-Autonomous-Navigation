"""ROS-free logic of the experiment 'assemble from a scattered start, then navigate'
(docs/EXPERIMENT_FORMATION_ASSEMBLY.md). The Gazebo side is ``probe_assembly.py`` (scenario ``uf_assemble``).

Nothing here talks to ROS or Gazebo. Result labels (never mix them):
  PLANNED (recomputed)  the mission's own feasibility check + multi-robot planner, run offline on the exact
  poses
                        the simulator spawns for a seed (``prior_map.deployment``); NOT the Tier 1 numbers
  GAZEBO-EXECUTED       measured in a Gazebo run from ground truth
"""

import hashlib
import json
import math
import os
import random
import re
import statistics

from langrobot_formation.assembly_params import HOLD_S, STATIC_YAW_TOLERANCE_RAD

PLANNED = 'PLANNED (recomputed, offline)'
_SEED_PARAM = re.compile(r'Integer value is:\s*(-?\d+)')
_SEED_LOG = re.compile(r'\[sim_positioning\].*noise seed (\d+)')


def seed_from_param_output(text):
    """Seed from ``ros2 param get /sim_positioning seed`` output, None when the call failed."""
    m = _SEED_PARAM.search(text or '')
    return int(m[1]) if m else None


def seed_from_launch_log(lines):
    """Seed from sim_positioning's start-up line ('... noise seed N') in the launch log, None if absent."""
    for ln in lines:
        m = _SEED_LOG.search(ln)
        if m:
            return int(m[1])
    return None


EXECUTED = 'GAZEBO-EXECUTED'

# Experiment constants (decided 2026-12-18; tolerances are the code's, see
# docs/EXPERIMENT_FORMATION_ASSEMBLY.md)
ASSEMBLY_TIMEOUT_SIM_S = 600.0
STATIC_YAW_TOL = STATIC_YAW_TOLERANCE_RAD
ROUTE_D03 = ('D-03', 'W1', (4.0, 0.0, 0.0))  # tier2_matrix.py W['W1'], S06 'column route W1'

# nav outcomes
NAV_REFUSED_STATIC = 'NAV_REFUSED_STATIC'
NAV_SUCCEEDED, NAV_FAILED, NAV_NOT_RUN = 'SUCCEEDED', 'FAILED', 'NOT_RUN'


# ---------------------------------------------------------------- hashes and layouts
def sha256_file(path):
    h = hashlib.sha256()
    with open(path, 'rb') as fh:
        for chunk in iter(lambda: fh.read(1 << 16), b''):
            h.update(chunk)
    return h.hexdigest()


def sha256_json(obj):
    return hashlib.sha256(json.dumps(obj, sort_keys=True, separators=(',', ':')).encode()).hexdigest()


def layout_from_poses(seed, poses, namespaces):
    """Canonical, hashable record of a start layout. poses[0] is the leader (prior_map.deployment)."""
    if len(poses) != len(namespaces):
        raise ValueError(f'{len(poses)} poses for {len(namespaces)} robots')
    body = {ns: [round(float(v), 4) for v in p] for ns, p in zip(namespaces, poses, strict=True)}
    return {
        'seed': int(seed),
        'source': 'prior_map.deployment (the simulator spawn poses)',
        'poses': body,
        'sha256': sha256_json(body),
    }


def pose_difference(layout, observed):
    """Largest position difference [m] between the layout and observed ground-truth poses {ns: (x, y,
    yaw)}."""
    return max(
        math.hypot(observed[ns][0] - p[0], observed[ns][1] - p[1]) for ns, p in layout['poses'].items()
    )


def trial_order(seed, formations, master_seed):
    """Randomised formation order within one layout; reproducible from (master_seed, seed) and recorded."""
    names = sorted(formations)
    random.Random(f'{master_seed}|{seed}').shuffle(names)
    return names


# ---------------------------------------------------------------- assembled = in tolerance for HOLD_S
class HoldTracker:
    """Feeds on (t, {robot: (position error, yaw error)}). ``assembled_at`` is the START of the first
    window of
    ``hold_s`` seconds during which every robot was within tolerance at every sample (None until then)."""

    def __init__(self, n_robots, tol_pos, tol_yaw, hold_s=HOLD_S):
        self.n, self.tol_p, self.tol_y, self.hold = n_robots, tol_pos, tol_yaw, hold_s
        self.start = None
        self.assembled_at = None
        self.breaks = 0

    def ok(self, errors):
        return len(errors) == self.n and all(
            e[0] <= self.tol_p and e[1] <= self.tol_y for e in errors.values()
        )

    def update(self, t, errors):
        if self.assembled_at is not None:
            return True
        if self.ok(errors):
            if self.start is None:
                self.start = t
            if t - self.start >= self.hold:
                self.assembled_at = self.start
                return True
        else:
            if self.start is not None:
                self.breaks += 1
            self.start = None
        return False


# ---------------------------------------------------------------- offline planned values
class OfflinePlanner:
    """Runs exactly what swarm_mission does for a first assembly from AWAITING_FORMATION
    (swarm_mission.py:1649):
    anchor = the rendezvous, a single anchor step (0.0), MultiParams from the config transformed by
    transition_multi_params, FeasibilityParams(plan_clearance)."""

    def __init__(self, cfg, world_sdf, registry_file):
        from langrobot_formation import formation_feasibility as ff
        from langrobot_formation.assembly_planner import AssemblyPlanner, PlannerParams
        from langrobot_formation.multi_robot_assembly import MultiParams
        from langrobot_formation.prior_map import load_prior_map
        from langrobot_formation.robot_registry import load_registry

        self.ff, self.cfg = ff, cfg
        a, pm = cfg['assembly'], cfg['prior_map']
        self.reg = load_registry(registry_file)
        self.namespaces = [self.reg.leader.namespace] + [r.namespace for r in self.reg.followers]
        self.grid = load_prior_map(
            world_sdf,
            pm['bounds'],
            pm.get('resolution', 0.05),
            [tuple(b) for b in pm.get('extra_obstacles', [])],
        )
        self.planner = AssemblyPlanner(
            self.grid, PlannerParams(margin=float(a['plan_clearance']) - PlannerParams.circle_radius)
        )
        sim = a.get('simultaneous', {}) or {}
        mp = MultiParams(
            **{
                k: type(getattr(MultiParams, k))(v)
                for k, v in sim.items()
                if k in MultiParams.__dataclass_fields__
            }
        )
        self.mp = ff.transition_multi_params(mp)
        self.fp = ff.FeasibilityParams(slot_clearance=float(a['plan_clearance']))
        self.rendezvous = tuple(float(v) for v in a['rendezvous'])

    def layout(self, seed, world_sdf):
        from langrobot_formation.prior_map import deployment

        poses, _, _ = deployment(self.cfg, world_sdf, seed)
        return layout_from_poses(seed, poses, self.namespaces)

    def plan(self, formation, layout, params=None):
        """-> dict with label PLANNED; level / reason are the planner's own.

        ``params``: catalogue parameters."""
        from langrobot_formation import formation_catalog as fc
        from langrobot_formation.multi_robot_assembly import schedule_record

        out = {
            'label': PLANNED,
            'formation': formation,
            'seed': layout['seed'],
            'layout_sha256': layout['sha256'],
        }
        try:
            shape = fc.build(formation, params, robot_count=len(self.namespaces))
        except fc.FormationError as ex:
            return dict(out, level=fc.GEOMETRY_INVALID, assemblable=False, drivable=None, reason=str(ex))
        starts = {self.reg.id_of(ns): tuple(layout['poses'][ns]) for ns in self.namespaces}
        rep, tried = self.ff.find_assembly(
            shape,
            self.rendezvous,
            self.grid,
            self.planner,
            starts,
            self.reg.leader.id,
            self.mp,
            self.fp,
            (0.0,),
        )
        keys = (
            'planned_makespan_s',
            'total_path_m',
            'max_path_m',
            'min_footprint_gap_m',
            'min_obstacle_gap_m',
            'planned_min_disc_distance_m',
            'sequential_time_s',
            'cusps',
        )
        return dict(
            out,
            level=rep.level,
            assemblable=rep.level == fc.ASSEMBLABLE,
            drivable=shape.drivable,
            reason=rep.problems[0][1] if rep.problems else '',
            n_problems=len(rep.problems),
            priority=rep.metrics.get('priority'),
            schedule=schedule_record(rep.schedule) if rep.schedule is not None else None,
            poses_used={i: [round(v, 4) for v in p] for i, p in starts.items()},
            **{k: rep.metrics.get(k) for k in keys},
        )


# ---------------------------------------------------------------- manifest
def build_manifest(**kw):
    """Plain dict, written once per run, never overwritten (the caller refuses an existing file)."""
    required = (
        'git_commit',
        'git_dirty',
        'world_file',
        'world_sha256',
        'seed',
        'layout_sha256',
        'formation',
        'ros_distro',
        'gazebo_version',
        'start_time',
        'package_paths',
    )
    missing = [k for k in required if k not in kw]
    if missing:
        raise ValueError(f'manifest lacks {missing}')
    return dict(kw)


def write_new(path, obj):
    """Create ``path`` exclusively: a run record is never overwritten."""
    with open(path, 'x') as fh:
        json.dump(obj, fh, indent=1, default=str)


def package_origin(module):
    return os.path.realpath(module.__file__)


# ---------------------------------------------------------------- classification of a trial
def verdict(executed):
    """executed = dict of the probe's assembly record -> 'ASSEMBLED' | 'FAILED' (never INFEASIBLE: that is
    decided
    offline, before any session)."""
    return 'ASSEMBLED' if executed.get('assembled_at_s') is not None else 'FAILED'


def nav_record(drivable, refused_message=None, result=None):
    """Navigation outcome of the direct goal after assembly."""
    if refused_message and not drivable:
        return {'outcome': NAV_REFUSED_STATIC, 'message': refused_message}
    if result is None:
        return {'outcome': NAV_NOT_RUN}
    return {'outcome': NAV_SUCCEEDED if result == 'SUCCEEDED' else NAV_FAILED, 'nav_result': result}


# ---------------------------------------------------------------- screenshot framing
COLUMN_TAIL_X = -4.8  # swarm_warehouse.yaml: the column at the rendezvous (0, 0) runs back to x = -4.8


def view_centre(xy_points):
    """World-frame centre of one fixed view per layout: bounding box of the scattered starts and of the
    assembled column (rendezvous and its tail). Used for RViz and for the Gazebo camera, start and end."""
    pts = list(xy_points) + [(0.0, 0.0), (COLUMN_TAIL_X, 0.0)]
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    return ((min(xs) + max(xs)) / 2.0, (min(ys) + max(ys)) / 2.0)


# ---------------------------------------------------------------- navigation session + limits
# Navigation session type (column and two_teams only). Goal: world frame, yaw in degrees. Chosen from the
# warehouse prior map: 6.0 m from the assembly anchor (0, 0), straight ahead, clearance >= 0.70 m along the
# whole corridor x -4.8 .. 6.0 (the tugbot box limits it) and 0.96 m at the goal; column_clearance is 0.5.
NAV_GOAL = ('N-01', (6.0, 0.0, 0.0))
NAV_XY_TOLERANCE_M = 0.25  # leader_nav2_params.yaml general_goal_checker xy_goal_tolerance
NAV_MIN_TRAVEL_M = 5.0  # leader ground-truth path length that must be driven
NAV_SUCCESS = 'NAV_SUCCESS'
NAV_FAIL_GOAL_ERROR = 'NAV_FAIL_GOAL_ERROR'
NAV_FAIL_TRAVEL = 'NAV_FAIL_TRAVEL'
NAV_INVALID_FOREIGN_GOAL = 'NAV_INVALID_FOREIGN_GOAL'
TIMEOUT = 'TIMEOUT'
# wall-clock limits [s] (a slow GUI run is ~0.1 x real time: sim-second limits are not limits)
SESSION_WALL_LIMIT_S = 2700.0  # 45 min from the probe start
STEP_WALL_LIMIT_S = {'terminal_phase': 180.0, 'evidence': 180.0, 'hold_still': 60.0, 'nav': 900.0}


class Deadline:
    """Wall-clock limit for one step, bounded by the session limit. ``clock`` is injectable for tests."""

    def __init__(self, step_limit_s, session_end, clock=None):
        import time as _t

        self.clock = clock or _t.time
        self.end = min(self.clock() + step_limit_s, session_end)
        self.session_end = session_end

    def expired(self):
        return self.clock() >= self.end

    def reason(self, step):
        which = 'session limit' if self.end >= self.session_end else 'step limit'
        return f'{TIMEOUT}: {step} ({which})'


def judge_nav(goal_xy, leader_end_xy, travelled_m, foreign_goal=False, timed_out=False):
    """Navigation outcome from ground truth only (the mission / Nav2 status is logged, never used).
    Success = leader within NAV_XY_TOLERANCE_M of the goal AND travelled >= NAV_MIN_TRAVEL_M."""
    err = math.hypot(leader_end_xy[0] - goal_xy[0], leader_end_xy[1] - goal_xy[1])
    if foreign_goal:
        out = NAV_INVALID_FOREIGN_GOAL
    elif timed_out:
        out = TIMEOUT
    elif err >= NAV_XY_TOLERANCE_M:
        out = NAV_FAIL_GOAL_ERROR
    elif travelled_m < NAV_MIN_TRAVEL_M:
        out = NAV_FAIL_TRAVEL
    else:
        out = NAV_SUCCESS
    return {
        'outcome': out,
        'goal_error_gt_m': round(err, 3),
        'travelled_gt_m': round(travelled_m, 3),
        'xy_tolerance_m': NAV_XY_TOLERANCE_M,
        'min_travel_m': NAV_MIN_TRAVEL_M,
    }


def foreign_goal_ids(status_goal_ids, own_goal_ids):
    """Goal ids seen on the action status topic that the probe did not send (e.g. an RViz 2D Goal Pose)."""
    return sorted(set(status_goal_ids) - set(own_goal_ids))


def realtime_factor(samples):
    """samples: [(sim_s, wall_s), ...] in time order. Overall factor and the factor of each interval."""
    if len(samples) < 2:
        return {'rtf_overall': None, 'rtf_intervals': []}
    iv = []
    for (s0, w0), (s1, w1) in zip(samples, samples[1:], strict=False):
        iv.append(round((s1 - s0) / (w1 - w0), 3) if w1 > w0 else None)
    (s0, w0), (s1, w1) = samples[0], samples[-1]
    return {'rtf_overall': round((s1 - s0) / (w1 - w0), 3) if w1 > w0 else None, 'rtf_intervals': iv}


# ---------------------------------------------------------------- analysis
def _ms(vals):
    vals = [v for v in vals if v is not None]
    if not vals:
        return None, None, 0
    return (statistics.fmean(vals), statistics.stdev(vals) if len(vals) > 1 else 0.0, len(vals))


def summarise(rows):
    """rows: one dict per (layout, formation) with keys seed, formation, status in
    {ASSEMBLED, FAILED, INFEASIBLE}, executed_s, planned_s. Returns per-formation mean/sd over ASSEMBLED rows
    (counts of FAILED / INFEASIBLE reported separately) and per-layout ranks of the executed time."""
    forms = sorted({r['formation'] for r in rows})
    table = {}
    for f in forms:
        mine = [r for r in rows if r['formation'] == f]
        ok = [r for r in mine if r['status'] == 'ASSEMBLED']
        em, es, en = _ms([r['executed_s'] for r in ok])
        pm, ps, pn = _ms([r.get('planned_s') for r in ok])
        table[f] = {
            'executed_mean_s': em,
            'executed_sd_s': es,
            'n_assembled': en,
            'planned_mean_s': pm,
            'planned_sd_s': ps,
            'n_failed': sum(r['status'] == 'FAILED' for r in mine),
            'n_infeasible': sum(r['status'] == 'INFEASIBLE' for r in mine),
        }
    ranks = {}
    for seed in sorted({r['seed'] for r in rows}):
        ok = sorted(
            (r for r in rows if r['seed'] == seed and r['status'] == 'ASSEMBLED'),
            key=lambda r: r['executed_s'],
        )
        ranks[seed] = {r['formation']: i + 1 for i, r in enumerate(ok)}
    return {
        'label': EXECUTED,
        'per_formation': table,
        'ranks_by_layout': ranks,
        'caveat': 'a handful of layouts gives an indicative ranking, not statistical proof; executed times '
        'may differ from planned ones',
    }
