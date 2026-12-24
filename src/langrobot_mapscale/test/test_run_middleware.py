"""Regression: run n7_final (2026-12-21) inherited RMW_IMPLEMENTATION=rmw_cyclonedds_cpp from the caller's shell, 86 of its
processes found no free DDS participant index and the team never started; the manifest did not say which middleware
was used. rviz_check.sh must choose the middleware itself and manifest.py must record it. No ROS, no Gazebo."""
import json
import os
import subprocess
import sys
from xml.etree import ElementTree

import pytest

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WORLD = os.path.join(PKG, 'worlds', 'warehouse.sdf')
DDS = os.path.join(PKG, 'config', 'dds_one_computer.xml')


def stub(folder, name, body):
    path = folder / name
    path.write_text(f'#!/bin/bash\n{body}\n')
    path.chmod(0o755)


@pytest.mark.parametrize('inherited', ['rmw_cyclonedds_cpp', None])
def test_rviz_check_sets_the_middleware_itself(tmp_path, inherited):
    """Runs the real script up to its manifest call; the stub records the environment there and stops the script."""
    bin_dir = tmp_path / 'bin'
    bin_dir.mkdir()
    seen = tmp_path / 'seen'
    stub(bin_dir, 'python3', 'case "$1" in */manifest.py) echo "$RMW_IMPLEMENTATION $FASTRTPS_DEFAULT_PROFILES_FILE $ROS_LOCALHOST_ONLY"'
                             ' > "$SEEN"; exit 1;; esac\n'
                             f'exec "{sys.executable}" "$@"')
    stub(bin_dir, 'pgrep', 'exit 1')         # the pre-run check must not depend on what else runs on this machine
    stub(bin_dir, 'flock', 'exit 0')
    stub(bin_dir, 'fuser', 'exit 0')         # every message file counts as in use: a test must not clean up beside a running simulation
    env = dict(os.environ, HOME=str(tmp_path), PATH=f'{bin_dir}:{os.environ["PATH"]}', SEEN=str(seen),
               LOAD_MAX='100000', HEADLESS='1')
    env.pop('RMW_IMPLEMENTATION', None)
    if inherited:
        env['RMW_IMPLEMENTATION'] = inherited
    p = subprocess.run(['bash', os.path.join(PKG, 'eval', 'rviz_check.sh'), str(tmp_path / 'run'), '7', '300',
                        'world:=warehouse'], env=env, capture_output=True, text=True, timeout=30, check=False)
    assert p.returncode == 2, p.stderr       # stopped at the stubbed manifest: nothing was launched
    assert seen.read_text().split() == ['rmw_fastrtps_cpp', DDS, '0']


def test_the_messages_of_a_run_stay_on_this_computer_and_its_programs_get_time_to_answer():
    """n7_pictures_ware1 (2026-12-24): the simulated clock stopped arriving during the start, twice."""
    ns = {'d': 'http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles'}
    root = ElementTree.parse(DDS).getroot()
    assert [t.text for t in root.iterfind('.//d:transport_descriptor/d:type', ns)] == ['SHM', 'UDPv4']
    assert int(root.find('.//d:healthy_check_timeout_ms', ns).text) == 10000
    assert int(root.find('.//d:segment_size', ns).text) > 640 * 400 * 4 * 3                 # several pictures fit
    assert [a.text for a in root.iterfind('.//d:interfaceWhiteList/d:address', ns)] == ['127.0.0.1']
    assert root.find('.//d:useBuiltinTransports', ns).text == 'false'
    assert root.find('.//d:participant', ns).get('is_default_profile') == 'true'


@pytest.mark.parametrize('value, recorded', [('rmw_cyclonedds_cpp', 'rmw_cyclonedds_cpp'), (None, None)])
def test_manifest_records_the_middleware_of_the_run(tmp_path, value, recorded):
    env = {k: v for k, v in os.environ.items() if k != 'RMW_IMPLEMENTATION'}
    env['ALLOW_STALE_INSTALL'] = '1'                     # this test is about the middleware, not about the build
    env['ARGS'] = 'pictures:=true camera_noise:=true'
    env['FASTRTPS_DEFAULT_PROFILES_FILE'] = DDS
    if value:
        env['RMW_IMPLEMENTATION'] = value
    out = tmp_path / 'run'
    subprocess.run([sys.executable, os.path.join(PKG, 'eval', 'manifest.py'), str(out), '1', '--world', WORLD,
                    '--time-limit', '1', '--layout', 'spread'], env=env, check=True, capture_output=True, timeout=60)
    m = json.loads((out / 'manifest.json').read_text())
    assert 'rmw_implementation' in m
    assert m['extra_launch_arguments'] == 'pictures:=true camera_noise:=true'       # n7_pictures_real1 2026-12-24: only meta.txt had them
    assert m['dds_profile'] == 'dds_one_computer.xml'
    assert m['rmw_implementation'] == recorded          # None: not set, ROS 2 chose its default
    assert 'rmw-cyclonedds-cpp' in m['ros_package_versions_apt']
