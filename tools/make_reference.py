#!/usr/bin/env python3
"""Writes docs/reference/nodes.md: every node of the langrobot packages with its topics, services, actions and parameters, read from the source.

    python3 tools/make_reference.py            write the file
    python3 tools/make_reference.py --check    exit code 1 if the file does not match the source (a test runs this)

The source is parsed, not executed: no ROS is needed. A name that is put together at run time is shown with its parts in <brackets>."""
import ast
import os
import re
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
OUT = os.path.join(ROOT, 'docs', 'reference', 'nodes.md')
FOLDERS = (('langrobot_mapscale', 'src/langrobot_mapscale/scripts', 'Exploring, mapping and sector division'),
           ('langrobot_formation', 'src/langrobot_formation/langrobot_formation', 'Leader, followers, formations and safety'))
CALLS = {'create_publisher': 'publishes', 'create_subscription': 'listens to', 'create_service': 'offers service', 'create_client': 'uses service',
         'ActionClient': 'uses action', 'ActionServer': 'offers action'}


def name_of(node: ast.AST) -> str:
    """The last part of a dotted name: self.create_publisher -> create_publisher."""
    return node.attr if isinstance(node, ast.Attribute) else node.id if isinstance(node, ast.Name) else ''


def topic_text(node: ast.AST) -> str:
    """The topic as text; parts known only at run time become <part>."""
    if isinstance(node, ast.Constant):
        return str(node.value)
    if isinstance(node, ast.JoinedStr):
        return ''.join(str(v.value) if isinstance(v, ast.Constant) else f'<{ast.unparse(v.value).replace("self.", "")}>' for v in node.values)
    text = ast.unparse(node).replace('self.', '')
    default = re.search(r"\('(\w+)', '([^']+)'\)\.value", text)               # d('map_topic', '/map').value: a parameter that holds the topic
    return f'{default.group(2)} (parameter {default.group(1)})' if default else f'<{text}>'


def calls_in_order(tree: ast.AST) -> list:
    return sorted((n for n in ast.walk(tree) if isinstance(n, ast.Call)), key=lambda n: (n.lineno, n.col_offset))


def describe(path: str) -> dict:
    """{'about', 'node', 'links': [(what, type, topic)], 'params': [(name, default)]} of one source file."""
    with open(path) as fh:
        tree = ast.parse(fh.read())
    declare = {'declare_parameter'}
    for n in ast.walk(tree):                                                     # d = self.declare_parameter
        if isinstance(n, ast.Assign) and name_of(n.value) == 'declare_parameter':
            declare |= {name_of(t) for t in n.targets}
    links, params, node = [], [], ''
    for c in calls_in_order(tree):
        f = name_of(c.func)
        if f in CALLS:
            args = c.args[1:] if f.startswith('Action') else c.args
            if len(args) >= 2:
                row = (CALLS[f], ast.unparse(args[0]), topic_text(args[1]))
                if row not in links:
                    links.append(row)
        elif f in declare and c.args and isinstance(c.args[0], ast.Constant):
            row = (str(c.args[0].value), ast.unparse(c.args[1]) if len(c.args) > 1 else '(required)')
            if row[0] not in [p[0] for p in params]:
                params.append(row)
        elif f == '__init__' and c.args and isinstance(c.args[0], ast.Constant) and isinstance(c.args[0].value, str) and not node:
            node = c.args[0].value
        elif f == 'create_node' and c.args and isinstance(c.args[0], ast.Constant) and not node:
            node = c.args[0].value
    about = re.split(r'\n\s*\n|(?<=[.:])\s', (ast.get_docstring(tree) or '').strip())[0]
    return {'about': ' '.join(about.split()), 'node': node, 'links': links, 'params': params}


def cell(text: str) -> str:
    return text.replace('|', '\\|')


def render() -> str:
    out = ['# Nodes, topics and parameters', '',
           'Written by `tools/make_reference.py` from the source code. Do not edit it by hand: change the code and run the tool again.',
           'What each team topic means is in [ROS_TOPICS.md](../ROS_TOPICS.md). Nodes of Nav2, SLAM Toolbox and Gazebo are listed in the',
           '[system design](../system-design.md).', '']
    for package, folder, title in FOLDERS:
        out += [f'## {title} (`{package}`)', '']
        for name in sorted(os.listdir(os.path.join(ROOT, folder))):
            if not name.endswith('.py'):
                continue
            d = describe(os.path.join(ROOT, folder, name))
            if not d['links']:
                continue                                                         # a module without ROS
            out += [f"### {d['node'] or name[:-3]}", '', f"`{folder}/{name}`. {d['about']}", '', '| | Type | Name |', '|---|---|---|']
            out += [f'| {a} | {cell(b)} | `{cell(c)}` |' for a, b, c in d['links']]
            if d['params']:
                out += ['', '| Parameter | Default |', '|---|---|'] + [f'| {a} | `{cell(b)}` |' for a, b in d['params']]
            out.append('')
    return '\n'.join(out).rstrip() + '\n'


def main() -> int:
    text = render()
    if '--check' in sys.argv[1:]:
        try:
            with open(OUT) as fh:
                same = fh.read() == text
        except FileNotFoundError:
            same = False
        if not same:
            sys.stderr.write('docs/reference/nodes.md does not match the source: run python3 tools/make_reference.py\n')
        return 0 if same else 1
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    with open(OUT, 'w') as fh:
        fh.write(text)
    return 0


if __name__ == '__main__':
    sys.exit(main())
