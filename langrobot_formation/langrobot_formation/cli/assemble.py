"""Assemble the robots into a formation in the warehouse simulation.

Examples
  assemble --formation diamond                              Gazebo + RViz, 7 robots, 0.8 m apart, layout 2
  assemble --formation wedge --layout 4 --offline-only      plan only: predicted schedule and its spread
  assemble --formation column --robots 5 --spacing 1.0 --headless --seed 11
  assemble --formation v --dry-run                          check the arguments, print the configuration

Exit codes: 0 done / assembled, 1 session failed, 2 wrong arguments, 3 INFEASIBLE (nothing was started)."""
import argparse
import json
import os
import secrets
import shutil
import subprocess
import sys
from datetime import datetime

from langrobot_formation import assembly_params as ap

EXIT_OK, EXIT_FAILED, EXIT_USAGE, EXIT_INFEASIBLE = 0, 1, 2, 3
SESSION_TIMEOUT_S = 3600          # wall clock; the probe's own limit (45 min) ends a session first


class _Parser(argparse.ArgumentParser):
    def error(self, message):
        self.exit(EXIT_USAGE, f'error: {message} (--help shows every option)\n')


def build_parser():
    p = _Parser(prog='assemble', description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--formation', required=True, metavar='NAME', help='one of: ' + ', '.join(ap.FORMATIONS))
    p.add_argument('--robots', type=int, default=ap.DEFAULT_ROBOTS, metavar='N',
                   help=f'number of robots, {ap.MIN_ROBOTS}..{ap.MAX_ROBOTS}; some formations need more than '
                        f'{ap.MIN_ROBOTS} (default {ap.DEFAULT_ROBOTS})')
    p.add_argument('--spacing', type=float, default=ap.DEFAULT_SPACING_M, metavar='METRES',
                   help=f'distance between neighbouring robots, above 0 and up to {ap.MAX_SPACING_M:g}; '
                        f'below {ap.MIN_SPACING_M} is physically impossible '
                        f'(default {ap.DEFAULT_SPACING_M})')
    p.add_argument('--layout', type=int, default=ap.DEFAULT_LAYOUT, metavar='L',
                   help=f'scattered start layout, {ap.LAYOUTS[0]}..{ap.LAYOUTS[-1]} '
                        f'(default {ap.DEFAULT_LAYOUT})')
    p.add_argument('--seed', type=int, default=None, metavar='INT',
                   help=f'positioning-noise seed, 0..{ap.MAX_SEED} (default: random, printed and logged)')
    g = p.add_mutually_exclusive_group()
    g.add_argument('--gui', dest='gui', action='store_true', default=True,
                   help='open Gazebo and RViz (default)')
    g.add_argument('--headless', dest='gui', action='store_false', help='no windows and no screenshots')
    m = p.add_mutually_exclusive_group()
    m.add_argument('--offline-only', action='store_true', help='plan and print the schedule, start nothing')
    m.add_argument('--dry-run', action='store_true',
                   help='check the arguments and print the configuration only')
    p.add_argument('--draws', type=int, default=5, metavar='N',
                   help='--offline-only: noisy plans, 0..50 (default 5)')
    p.add_argument('--out', default='~/.ros/langrobot_assembly', metavar='DIR',
                   help='results (default %(default)s)')
    return p


def parse(argv):
    """(AssemblyRequest, options); exits with code 2 and one line on a wrong argument."""
    p = build_parser()
    o = p.parse_args(argv)
    try:
        if not 0 <= o.draws <= 50:
            raise ap.ParameterError(f'draws = {o.draws} is outside 0..50')
        return ap.AssemblyRequest(o.formation, o.robots, o.spacing, o.layout, o.seed), o
    except ap.ParameterError as ex:
        p.error(str(ex))


# --------------------------------------------------------------------------------------------- planning
def write_configs(req, bringup, out_dir):
    """(robots.yaml, swarm yaml) for this robot count; the shipped files are used unchanged for 7 robots."""
    import yaml
    robots = os.path.join(bringup, 'config', 'robots.yaml')
    swarm = os.path.join(bringup, 'config', 'swarm_warehouse.yaml')
    if req.robots == ap.DEFAULT_ROBOTS:
        return robots, swarm
    with open(robots) as fh:
        reg = yaml.safe_load(fh)
    with open(swarm) as fh:
        cfg = yaml.safe_load(fh)
    reg['robots'], cfg['num_followers'] = reg['robots'][:req.robots], req.robots - 1
    out = []
    for name, doc in (('robots.yaml', reg), ('swarm_warehouse.yaml', cfg)):
        out.append(os.path.join(out_dir, name))
        with open(out[-1], 'w') as fh:
            yaml.safe_dump(doc, fh, sort_keys=False)
    return tuple(out)


def plan_offline(req, robots_file, swarm_file, world, poses=None):
    import yaml

    from langrobot_formation import assembly_experiment as ae
    with open(swarm_file) as fh:
        planner = ae.OfflinePlanner(yaml.safe_load(fh), world, robots_file)
    layout = planner.layout(req.layout, world)
    if poses is not None:
        layout = dict(layout, poses=poses(layout['poses']))
    return planner.plan(req.formation, layout, req.catalogue_params())


def mission_input(swarm_file):
    """(pose readings averaged, plan candidates) the mission uses (assembly.planning in the swarm config)."""
    import yaml
    with open(swarm_file) as fh:
        plan_cfg = (yaml.safe_load(fh).get('assembly', {}) or {}).get('planning', {}) or {}
    return max(1, int(plan_cfg.get('pose_samples', 1))), max(1, int(plan_cfg.get('candidates', 1)))


def _noisy_plan(job):
    """The plan the mission would keep for one noisy draw: like the mission, every candidate averages its own
    readings and the shortest feasible candidate wins."""
    from langrobot_formation.experiment.assembly_plan_spread import best_of, noisy_poses
    req, files, draw = job
    samples, candidates = mission_input(files[1])
    plans = [plan_offline(req, *files, poses=lambda p, c=c: noisy_poses(
        p, req.seed, req.layout, draw if c == 0 else f'{draw}/{c}', samples)) for c in range(candidates)]
    return best_of(plans)


def print_plan(plan, out=print):
    out(f'PLANNED (offline, exact start poses, not executed): {plan["planned_makespan_s"]} s, '
        f'{"can" if plan["drivable"] else "cannot"} be driven after assembly')
    s = plan['schedule']
    out('  robot  slot  start delay [s]  drive time [s]')
    for r in s['reservation_order']:
        out(f'  {r:5d}  {s["assignment"][r]:4d}  {s["start_delay_s"][r]:15.1f}  {s["drive_time_s"][r]:14.1f}')


def print_spread(req, files, draws):
    from multiprocessing import Pool

    from langrobot_formation.experiment.assembly_plan_spread import summarise_pair
    with Pool(max(1, min(draws, (os.cpu_count() or 3) - 2))) as pool:
        plans = pool.map(_noisy_plan, [(req, files, d) for d in range(draws)], chunksize=1)
    r = summarise_pair(req.formation, req.layout, plans[0], plans)
    if r['status'] == 'INFEASIBLE':
        print(f'PLANNED spread: all {draws} noisy plans are infeasible: {r["reason"]}')
    else:
        samples, candidates = mission_input(files[1])
        print(f'PLANNED spread over {draws} noisy start poses (seed {req.seed}; {samples} readings averaged, '
              f'best of {candidates} plans, as the mission): {r["min_s"]}-{r["max_s"]} s, '
              f'median {r["median_s"]} s, {r["n_infeasible_draws"]} infeasible')


# --------------------------------------------------------------------------------------------- session
def session_command(req, gui, robots_file, swarm_file):
    """(launch arguments, probe command) for sim_run.sh."""
    show = 'true' if gui else 'false'
    launch = (f'langrobot_bringup swarm_sim.launch.py environment:=warehouse seed:={req.layout} '
              f'explore:=false gui:={show} rviz:={show} noise_seed:={req.seed} robots_config:={robots_file} '
              f'swarm_config:={swarm_file}')
    return launch, (f'timeout {SESSION_TIMEOUT_S} python3 -u probe.py uf_assemble '
                    f'warehouse:{req.formation}:{req.layout}')


def run_session(req, gui, files, run_dir, plan):
    from ament_index_python.packages import get_package_prefix
    here = os.path.dirname(os.path.realpath(files[1])) if req.robots == ap.DEFAULT_ROBOTS else None
    scripts = _scripts_dir(here)
    plan_file = os.path.join(run_dir, 'planned.json')
    with open(plan_file, 'x') as fh:
        json.dump({'plans': [plan]}, fh, indent=1)
    launch, probe = session_command(req, gui, *files[:2])
    overlay = os.path.join(os.path.dirname(get_package_prefix('langrobot_formation')), 'setup.bash')
    env = dict(os.environ, LOG_ROOT=run_dir, GUI='1' if gui else '0', ASSEMBLY_PLANNED=plan_file,
               ASSEMBLY_REQUEST=json.dumps(req.to_dict()), ASSEMBLY_ROBOTS_FILE=files[0])
    env.setdefault('OVERLAY', overlay)
    env.setdefault('WS', os.path.dirname(os.path.dirname(env['OVERLAY'])))
    for k in ('RVIZ_CONFIG', 'GUI_CONFIG', 'RVIZ_SOFTWARE_GL'):
        env.pop(k, None)
    rc = subprocess.run(['./sim_run.sh', 'session', launch, probe], cwd=scripts, env=env,
                        stdout=subprocess.DEVNULL).returncode
    if rc == 3:
        return None, 'another simulation is running: wait for it to finish'
    path = os.path.join(run_dir, 'session', 'result.json')
    if not os.path.exists(path):
        return None, f'no result.json; see {run_dir}/session/launch.log and probe.log'
    with open(path) as fh:
        return json.load(fh), ''


def _scripts_dir(config_dir=None):
    from ament_index_python.packages import get_package_share_directory as share
    config = config_dir or os.path.dirname(os.path.realpath(
        os.path.join(share('langrobot_bringup'), 'config', 'swarm_warehouse.yaml')))
    for d in (os.path.join(config, '..', 'scripts', 'validation'),
              os.path.join(share('langrobot_bringup'), 'scripts', 'validation')):
        if os.path.exists(os.path.join(d, 'sim_run.sh')):
            return os.path.normpath(d)
    raise FileNotFoundError('langrobot_bringup/scripts/validation/sim_run.sh not found '
                            '(build with --symlink-install)')


def main(argv=None):
    req, opt = parse(argv)
    if req.seed is None:
        req = ap.AssemblyRequest(req.formation, req.robots, req.spacing, req.layout,
                                 secrets.randbelow(ap.MAX_SEED))
    if opt.dry_run:
        mode = 'dry run'
    elif opt.offline_only:
        mode = 'offline only'
    else:
        mode = 'gui' if opt.gui else 'headless'
    print(json.dumps(dict(req.to_dict(), mode=mode)))
    if opt.dry_run:
        return EXIT_OK
    from ament_index_python.packages import get_package_share_directory as share
    stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    run_dir = os.path.join(os.path.abspath(os.path.expanduser(opt.out)),
                           f'{stamp}_{req.formation}_n{req.robots}_sp{req.spacing:g}_l{req.layout}')
    os.makedirs(run_dir)
    world = os.path.join(share('ackermann_simulation'), 'worlds', 'warehouse.sdf')
    files = (*write_configs(req, share('langrobot_bringup'), run_dir), world)
    from langrobot_formation.experiment.provenance import code_provenance
    code = code_provenance()           # before anything is launched: the code this run executes
    plan = plan_offline(req, *files)
    with open(os.path.join(run_dir, 'request.json'), 'x') as fh:
        json.dump(dict(req.to_dict(), mode=mode, command=sys.argv if argv is None else list(argv),
                       code_at_request=code, plan=plan), fh, indent=1)
    if not plan['assemblable']:
        print(f'INFEASIBLE (planned, offline): {plan["reason"]}')
        return EXIT_INFEASIBLE
    print_plan(plan)
    if opt.offline_only:
        if opt.draws:
            print_spread(req, files, opt.draws)
        return EXIT_OK
    if shutil.which('ign') is None:
        print('error: Gazebo Fortress (ign) is not installed')
        return EXIT_FAILED
    print(f'starting the simulation; results in {run_dir}', flush=True)
    result, why = run_session(req, opt.gui, files, run_dir, plan)
    state = ap.end_state(result)
    a = (result or {}).get('assembly', {})
    print(f'GAZEBO-EXECUTED: {state} {why or a.get("reason", "")}'.rstrip())
    if state == 'ASSEMBLED':
        print(f'  assembled {a["assembled_at_s"]} s after the request (simulated time)')
    return EXIT_OK if state == 'ASSEMBLED' else EXIT_FAILED


if __name__ == '__main__':
    sys.exit(main())
