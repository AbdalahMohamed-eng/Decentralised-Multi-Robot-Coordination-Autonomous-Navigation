"""The documents match the code: generated reference up to date, every local link leads somewhere."""
import os
import re
import subprocess
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..'))


def test_node_reference_is_up_to_date():
    p = subprocess.run([sys.executable, os.path.join(ROOT, 'tools', 'make_reference.py'), '--check'], capture_output=True, text=True, check=False)
    assert p.returncode == 0, p.stderr


def test_local_links_lead_somewhere():
    dead = []
    files = [os.path.join(ROOT, 'README.md')]
    for folder, _, names in os.walk(os.path.join(ROOT, 'docs')):
        files += [os.path.join(folder, n) for n in names if n.endswith('.md')]
    for path in files:
        with open(path) as fh:
            text = fh.read()
        for link in re.findall(r'\]\(([^)\s]+)\)', text):
            if re.match(r'https?:|#|mailto:', link):
                continue
            target = os.path.normpath(os.path.join(os.path.dirname(path), link.split('#')[0]))
            if not os.path.exists(target):
                dead.append(f'{os.path.relpath(path, ROOT)} -> {link}')
    assert not dead, '\n'.join(dead)
