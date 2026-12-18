import json

import numpy as np

import report as r
import resources
import worldmap as w

WORLD = """<sdf version='1.8'><world name='t'>
<model name='s'><pose>0 -2.1 1 0 0 0</pose><link name='l'><collision name='c'><geometry><box><size>4.4 0.2 2</size></box></geometry></collision></link></model>
<model name='n'><pose>0 2.1 1 0 0 0</pose><link name='l'><collision name='c'><geometry><box><size>4.4 0.2 2</size></box></geometry></collision></link></model>
<model name='w'><pose>-2.1 0 1 0 0 0</pose><link name='l'><collision name='c'><geometry><box><size>0.2 4 2</size></box></geometry></collision></link></model>
<model name='e'><pose>2.1 0 1 0 0 0</pose><link name='l'><collision name='c'><geometry><box><size>0.2 4 2</size></box></geometry></collision></link></model>
</world></sdf>"""


def test_run_with_a_perfect_map(tmp_path):
    world = tmp_path / 't.sdf'
    world.write_text(WORLD)
    truth = w.true_map(str(world))
    start = (0.5, -0.5, 0.0)          # map frame = leader start pose
    origin = (truth.origin[0] - start[0], truth.origin[1] - start[1])
    for name, t, data in (('map_000010.npz', 10, np.full_like(truth.data, -1)), ('map.npz', 20, truth.data)):
        np.savez(tmp_path / name, data=data, res=truth.res, origin=origin, t=t)
    (tmp_path / 'poses.jsonl').write_text(json.dumps({'t': 0, 'p': {'leader': list(start)}}) + '\n')
    (tmp_path / 'result.json').write_text(json.dumps({'pass': True, '_sim_time_s': 20, '_wall_time_s': 40}))
    out = r.report(str(tmp_path), str(world))
    assert out['verdict'] == 'PASS' and out['real_time_factor'] == 0.5
    assert out['mapping']['coverage'] > 0.99 and out['mapping']['time_to_90_s'] == 20
    assert out['mapping']['wall_recall'] > 0.99 and out['mapping']['wall_precision'] > 0.99


def test_missing_result_is_listed(tmp_path):
    assert r.report(str(tmp_path))['verdict'] == 'NO RESULT'


def test_resource_summary():
    rows = [{'cpu': 10.0, 'ram_mb': 100, 'lo': 0}, {'cpu': 30.0, 'ram_mb': 200, 'lo': 2_000_000}]
    assert resources.summarise(rows) == {'cpu_mean_pct': 20.0, 'cpu_max_pct': 30.0,
                                         'ram_max_mb': 200, 'lo_total_mb': 2.0}


def test_unscorable_world_still_gives_a_report(tmp_path):
    world = tmp_path / 'inc.sdf'
    world.write_text(WORLD.replace("<world name='t'>", "<world name='t'><include><uri>model://x</uri></include>"))
    np.savez(tmp_path / 'map.npz', data=np.zeros((2, 2), np.int8), res=0.1, origin=(0.0, 0.0), t=1)
    (tmp_path / 'poses.jsonl').write_text(json.dumps(
        {'t': 1.0, 'p': {'leader': [0, 0, 0]}, 'e': {'leader': [0.03, 0.04, 0, 1.0]}}) + '\n')
    out = r.report(str(tmp_path), str(world))
    assert 'mapping' not in out and '<include>' in out['mapping_error']
    assert out['position_rmse_m'] == {'leader': 0.05}
    assert json.loads((tmp_path / 'report.json').read_text()) == out
    assert r.unscored_list([out]).startswith('Mapping not scored\n\n- ')
    assert r.unscored_list([{'run': 'fine'}]) == ''
