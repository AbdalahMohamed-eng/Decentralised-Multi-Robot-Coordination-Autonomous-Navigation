"""Truly unknown environment (owner, 2026-12-19): no runtime node may use a prebuilt map, a world file, ground truth or
a per-world setting. Ground truth is allowed only in eval/ (scoring, offline diagnosis).

Runtime = the nodes in scripts/, the modules in langrobot_mapscale/ and the langrobot_formation modules they import.
The launch file is the simulation harness: it may give the world file to Gazebo, bridge /eval/ground_truth for the
evaluator and use config/worlds.yaml for Gazebo/RViz props, but must not pass any of it to a runtime node.
Static checks (ast): string constants (docstrings excluded), imports, open() modes, launch parameters."""
import ast
import os

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
FORMATION = os.path.join(os.path.dirname(PKG), 'langrobot_formation', 'langrobot_formation')

RUNTIME = sorted([os.path.join(PKG, 'scripts', f) for f in os.listdir(os.path.join(PKG, 'scripts')) if f.endswith('.py')]
                 + [os.path.join(PKG, 'langrobot_mapscale', f)
                    for f in os.listdir(os.path.join(PKG, 'langrobot_mapscale')) if f.endswith('.py')]
                 + [os.path.join(FORMATION, f) for f in ('frontiers.py', 'mission_logic.py')])
FORBIDDEN_TEXT = ('.sdf', '.world', 'worlds.yaml', 'start_layouts.yaml', 'ground_truth', '/eval/', '/model/',
                  'truth.csv', 'ground_truth/')
FORBIDDEN_MODULES = ('worldmap', 'check_worlds', 'score', 'record', 'manifest', 'drive_through', 'robot_shapes',
                     'eval', 'xml', 'sdformat')
PRIOR_MAP_ALLOWED = {'geodesic_distance'}          # pure graph search on a mask; the rest of prior_map reads SDF
LAYOUTS_ALLOWED = {'names', 'robot_index', 'unflat', 'flat', 'colours', 'colours_bgr'}   # no load / poses / jitter


def tree(path):
    with open(path) as fh:
        return ast.parse(fh.read(), path)


def docstring_nodes(t):
    out = set()
    for n in ast.walk(t):
        if isinstance(n, (ast.Module, ast.FunctionDef, ast.ClassDef, ast.AsyncFunctionDef)) and n.body and \
                isinstance(n.body[0], ast.Expr) and isinstance(n.body[0].value, ast.Constant):
            out.add(id(n.body[0].value))
    return out


def about_programs(name) -> bool:
    """f'/proc/{pid}/...': what the system says about a running program (slam_guard.py finds the SLAM program of a robot with it). Nothing about the world."""
    return isinstance(name, ast.JoinedStr) and isinstance(name.values[0], ast.Constant) and str(name.values[0].value).startswith('/proc/')


def problems(path):
    t, out = tree(path), []
    docs = docstring_nodes(t)
    for n in ast.walk(t):
        if isinstance(n, ast.Constant) and isinstance(n.value, str) and id(n) not in docs:
            out += [f'string {n.value!r} ({w})' for w in FORBIDDEN_TEXT if w in n.value]
        elif isinstance(n, ast.Import):
            out += [f'import {a.name}' for a in n.names if a.name.split('.')[0] in FORBIDDEN_MODULES]
        elif isinstance(n, ast.ImportFrom):
            mod = n.module or ''
            if mod.split('.')[0] in FORBIDDEN_MODULES or mod.split('.')[-1] in FORBIDDEN_MODULES:
                out.append(f'from {mod} import ...')
            if mod.endswith('prior_map'):
                out += [f'from prior_map import {a.name}' for a in n.names if a.name not in PRIOR_MAP_ALLOWED]
            if mod == 'layouts' and '/scripts/' in path:
                out += [f'from layouts import {a.name}' for a in n.names if a.name not in LAYOUTS_ALLOWED]
        elif isinstance(n, ast.Call) and isinstance(n.func, ast.Name) and n.func.id == 'open' and '/scripts/' in path:
            mode = n.args[1].value if len(n.args) > 1 and isinstance(n.args[1], ast.Constant) else 'r'
            if not any(m in mode for m in 'wa') and not about_programs(n.args[0]):
                out.append(f'open(...) for reading (line {n.lineno})')
    return [f'{os.path.relpath(path, PKG)}: {p}' for p in out]


def launch_problems(text):
    """World config (wcfg) may reach Gazebo props and RViz only; never a node of this package."""
    t, out = ast.parse(text), []
    for n in ast.walk(t):
        if isinstance(n, ast.Call) and getattr(n.func, 'id', '') == 'Node':
            kw = {k.arg: k.value for k in n.keywords}
            pkg = kw.get('package')
            if isinstance(pkg, ast.Constant) and pkg.value == 'langrobot_mapscale':
                src = ast.unparse(kw.get('parameters', ast.Constant(None)))
                # the one exception: a command-line-only diagnostic (default empty, never from config/worlds.yaml;
                # test_diagnostic_fixed_canvas_is_off_by_default_and_never_from_world_config)
                src = src.replace('diagnostic_fixed_canvas=diag_canvas', '')
                out += [f'line {n.lineno}: {w} in the parameters of a runtime node'
                        for w in ('wcfg', 'world', '.sdf', 'score_box', 'canvas') if w in src]
    return out


def launch_text():
    with open(os.path.join(PKG, 'launch', 'mapscale.launch.py')) as fh:
        return fh.read()


def test_runtime_code_uses_no_world_file_ground_truth_or_eval_code():
    found = [p for path in RUNTIME for p in problems(path)]
    assert not found, '\n'.join(found)


def test_launch_passes_no_world_information_to_runtime_nodes():
    found = launch_problems(launch_text())
    assert not found, '\n'.join(found)


def test_diagnostic_fixed_canvas_is_off_by_default_and_never_from_world_config():
    text = launch_text()
    assert "DeclareLaunchArgument('diagnostic_fixed_canvas', default_value=''," in text
    line = next(ln for ln in text.splitlines() if ln.strip().startswith('diag_canvas ='))
    assert 'wcfg' not in line and "lc('diagnostic_fixed_canvas')" in line


def test_the_launch_check_catches_the_old_per_world_canvas():
    """Regression: the merger used to receive config/worlds.yaml's canvas (removed 2026-12-19)."""
    old = launch_text().replace("diagnostic_fixed_canvas=diag_canvas, **plan_params)])",
                                "canvas_size=[int(v) for v in wcfg['canvas']['size']], **plan_params)])")
    assert old != launch_text() and launch_problems(old)


def test_the_audit_catches_a_ground_truth_subscription(tmp_path):
    d = tmp_path / 'scripts'
    d.mkdir()
    bad = d / 'bad.py'
    bad.write_text("from layouts import poses\nimport worldmap\n"
                   "def f(node):\n    node.create_subscription(None, '/eval/ground_truth', print, 1)\n"
                   "    node.create_subscription(None, f'/model/{node.ns}/ground_truth/pose', print, 1)\n"
                   "    open('worlds/warehouse.sdf')\n")
    found = problems(str(bad))
    for w in ('/eval/', '/model/', 'import worldmap', 'layouts import poses', 'for reading'):
        assert any(w in p for p in found), (w, found)
