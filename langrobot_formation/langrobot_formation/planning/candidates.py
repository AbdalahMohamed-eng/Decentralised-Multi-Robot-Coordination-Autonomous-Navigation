"""Plan from several independent averages of the start poses and keep the shortest feasible plan (ROS-free).

Why: the path search is discrete, so a few millimetres in a start pose can select other paths and change
the makespan by tens of seconds (docs/formation/OFFLINE_SPREAD.md). A larger safety distance does not cure
that and makes formations infeasible. Every candidate passes the same collision and footprint checks, so
choosing among them never trades safety for time."""
from concurrent.futures import ProcessPoolExecutor
from multiprocessing import get_context

from langrobot_formation import formation_catalog as fc
from langrobot_formation import formation_feasibility as ff


def _plan(job):
    return ff.find_assembly(*job)


def choose(results):
    """Index of the best (report, tried): assemblable with the shortest makespan, else the first."""
    ok = [(r.metrics['planned_makespan_s'], i) for i, (r, _) in enumerate(results)
          if r.level == fc.ASSEMBLABLE]
    return min(ok)[1] if ok else 0


def plan_candidates(shape, leader_pose, grid, planner, starts_list, leader_id, mp, fp, ahead, parallel=True):
    """find_assembly for every start set; returns (report, tried) of the best one.

    ``report.metrics['candidates']`` lists every candidate. Each runs in its own process (the search is pure
    Python, threads would take turns); if processes cannot be used the plans are made one after another."""
    jobs = [(shape, leader_pose, grid, planner, s, leader_id, mp, fp, ahead) for s in starts_list]
    results = None
    if parallel and len(jobs) > 1:
        try:
            with ProcessPoolExecutor(len(jobs), mp_context=get_context('spawn')) as pool:
                results = list(pool.map(_plan, jobs))
        except (OSError, RuntimeError):
            results = None
    if results is None:
        results = [_plan(j) for j in jobs]
    best = choose(results)
    rep, tried = results[best]
    rep.metrics['candidates'] = {'chosen': best, 'level': [r.level for r, _ in results],
                                 'makespan_s': [r.metrics.get('planned_makespan_s') for r, _ in results]}
    return rep, tried
