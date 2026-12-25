"""eval/sequence.sh starts a run again whose team never started (n7_rel_r15 2026-12-22) and keeps the first try. A copy without the check for
other simulations is run, so that the test does not wait for one."""
import json
import os
import subprocess

import pytest

SCRIPT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'eval', 'sequence.sh')


@pytest.mark.parametrize('codes, end, kept', [('4 0', 0, 1), ('4 4 4 0', 4, 2), ('0', 0, 0), ('1 0', 1, 0)])
def test_run_that_never_started_is_started_again(tmp_path, codes, end, kept):
    with open(SCRIPT) as fh:
        text = fh.read()
    line = next(x for x in text.splitlines() if x.startswith('busy()'))
    script = tmp_path / 'sequence.sh'
    script.write_text(text.replace(line, 'busy() { false; }'))
    fake = tmp_path / 'run.sh'
    fake.write_text(f'n=$(cat {tmp_path}/n 2>/dev/null || echo 0); echo $((n + 1)) > {tmp_path}/n\n'
                    f'mkdir {tmp_path}/log/r || exit 9; set -- {codes}; shift $n; echo $n > {tmp_path}/log/r/try; exit $1\n')
    subprocess.run(['bash', str(script), str(tmp_path / 'log'), 'r', 'bash', str(fake)], check=True, timeout=60,
                   env={**os.environ, 'RETRY_WAIT_S': '0'})
    log = (tmp_path / 'log' / 'sequence.log').read_text()
    assert f'end r exit {end}' in log
    assert sorted(p.name for p in (tmp_path / 'log').glob('r_nostart?')) == [f'r_nostart{k + 1}' for k in range(kept)]
    assert (tmp_path / 'log' / 'r' / 'try').read_text().strip() == str(kept)        # the last try has the run's name


@pytest.mark.parametrize('line, lost', [
    ('[robot_state_publisher-8] [WARN] [1798229668.602944336] [robot1.robot_state_publisher.rclcpp]: failed to send response to '
     '/robot1/robot_state_publisher/get_parameters (timeout): client will not receive response', True),
    ('[spawner-24] [WARN] [1.0] [x]: failed to send response to /robot1/controller_manager/list_controllers (timeout)', False),
    ('[ign gazebo-1] [INFO] [1.0] [robot1.gz_ros2_control]: Received URDF from param server', False)])
def test_a_start_with_a_lost_answer_is_recognised_at_once(tmp_path, line, lost):
    """n7_fact_dc 2026-12-25 (its own line): Gazebo stood still from the first robot on, and the script would have waited 900 s."""
    with open(os.path.join(os.path.dirname(SCRIPT), 'rviz_check.sh')) as fh:
        rule = next(x for x in fh.read().splitlines() if x.startswith('lost_answer()'))
    (tmp_path / 'launch.log').write_text('first line\n' + line + '\n')
    assert (subprocess.run(['bash', '-c', f'{rule}; lost_answer {tmp_path}/launch.log'], check=False).returncode == 0) == lost


def rule(name):
    with open(os.path.join(os.path.dirname(SCRIPT), 'rviz_check.sh')) as fh:
        text = fh.read()
    a = text.index(f'{name}() {{')
    return text[a:text.index('; }\n', a) + 3]


@pytest.mark.parametrize('line, lost', [
    ('[slam-62] 2026-12-25 22:36:54.144 [RTPS_TRANSPORT_SHM Error] Failed init_port fastrtps_port26711: open_and_lock_file failed', True),
    ('[slam-62] [INFO] [1.0] [robot1.slam_toolbox]: Message Filter dropping message', False)])
def test_a_lost_message_box_is_recognised(tmp_path, line, lost):
    (tmp_path / 'launch.log').write_text(line + '\n')
    assert (subprocess.run(['bash', '-c', f'{rule("lost_box")}; lost_box {tmp_path}/launch.log'], check=False).returncode == 0) == lost


@pytest.mark.parametrize('start, end, jobs, stop', [(None, 50.0, 0, False), (14.0, 60.0, 0, False), (14.0, 80.0, 0, True), (14.0, 80.0, 3, False)])
def test_a_mission_without_any_job_is_ended(tmp_path, start, end, jobs, stop):
    """n7_fact_dc2 2026-12-25: seven robots stood still for more than an hour."""
    (tmp_path / 'run.json').write_text(json.dumps({'t_start': start, 't_end': end, 'messages_published': {'assign': jobs}}))
    assert (subprocess.run(['bash', '-c', f'{rule("no_job")}; no_job {tmp_path} 60'], check=False).returncode == 0) == stop
