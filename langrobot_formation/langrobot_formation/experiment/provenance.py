"""Which code a run executes: git commit, dirty files and the sha256 of the files that plan and execute it.

Taken by the ``assemble`` CLI before the simulation is launched (the probe takes its own record later)."""
import hashlib
import os
import subprocess

FILES = ('swarm_mission.py', 'assembly_experiment.py', 'formation_feasibility.py', 'multi_robot_assembly.py',
         'assembly_params.py', 'planning/robust_input.py', 'planning/candidates.py', 'sim_positioning.py',
         'formation_catalog.py', 'trajectory.py', 'follower_controller.py')


def sha256_file(path: str) -> str:
    with open(path, 'rb') as fh:
        return hashlib.sha256(fh.read()).hexdigest()


def _git(cwd: str, *args: str) -> str:
    p = subprocess.run(['git', '-C', cwd, *args], capture_output=True, text=True, timeout=20)
    return p.stdout.strip() if p.returncode == 0 else ''


def code_provenance(pkg_dir: 'str | None' = None) -> dict:
    """{'commit', 'branch', 'dirty_files', 'code_sha256'} of the langrobot_formation sources in use."""
    pkg = os.path.realpath(pkg_dir or os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    status = _git(pkg, 'status', '--porcelain', '--untracked-files=no')
    return {'commit': _git(pkg, 'rev-parse', 'HEAD'),
            'branch': _git(pkg, 'rev-parse', '--abbrev-ref', 'HEAD'),
            'dirty_files': [ln for ln in status.splitlines() if ln.strip()],
            'code_sha256': {f: sha256_file(os.path.join(pkg, f)) for f in FILES
                            if os.path.exists(os.path.join(pkg, f))}}
