"""From the files of a run to a 3D hall: a made-up run, a stand-in for the neural network."""
import json
import os
import shutil
import sys

import cv2
import numpy as np
import pytest
from langrobot_depth3d import cloud, convert, draw, network, recording
from langrobot_mapscale import camera_noise, pictures
from test_cloud import CAM, PLACES, WRONG, camera, view

MOUNT = pictures.mount(0.0, 0.0, 0.35, 0.0, 0.0)


@pytest.fixture
def run(tmp_path):
    """A run of one robot: 8 pictures of a wall and a box, exact depth, the places it believed in 3 cm beside the true ones."""
    d = tmp_path / 'run' / 'pictures' / 'robot1' / 'front'
    for sub in ('color', 'depth'):
        os.makedirs(d / sub)
    rows, frames = ['file,t,x,y,z,qx,qy,qz,qw'], []
    for i, m in enumerate(PLACES):
        name = f'{i + 1:06d}'
        depth = view(m)
        cv2.imwrite(str(d / 'color' / f'{name}.jpg'), np.where(depth[..., None] < 3, (0, 0, 255), (90, 90, 90)).astype(np.uint8))
        cv2.imwrite(str(d / 'depth' / f'{name}.png'), pictures.depth_to_png(depth))
        rows.append(f'{name},{i}.0,{m[0, 3] + 0.03},{m[1, 3]},0.35,' + ','.join(str(v) for v in MOUNT[1]))
        frames.append({'file_path': f'robot1/front/color/{name}.jpg', 'transform_matrix': pictures.opengl(m).tolist()})
    (d / 'frames.csv').write_text('\n'.join(rows) + '\n')
    top = tmp_path / 'run' / 'pictures'
    (top / 'camera.json').write_text(json.dumps(dict(CAM, robots=['robot1'], mounts={'front': {}})))
    (top / 'transforms.json').write_text(json.dumps({'frames': frames}))
    return tmp_path / 'run'


class Guess:
    """In place of the network: the exact depth, but every picture a few percent wrong."""
    calls = 0

    def __init__(self, *_):
        self.left = [view(m) * k for m, k in zip(PLACES, WRONG, strict=True)]

    def __call__(self, rgb):
        assert rgb.shape == (CAM['h'], CAM['w'], 3)
        Guess.calls += 1
        return self.left.pop(0)


def fine(folder):
    """Settings that use every pixel (eight small pictures have few), and a file in place of the weights."""
    weights, config = folder / 'w.pt', folder / 'c.yaml'
    weights.write_bytes(b'weights')
    config.write_text(open(convert.CONFIG).read().replace('~/LangRobot_2d3d/weights.pt', str(weights)).replace('step_px: 4 ', 'step_px: 1 '))
    return config, weights


def reports(run):
    return [json.loads((run / 'hall_3d' / d / 'report.json').read_text()) for d in sorted(os.listdir(run / 'hall_3d')) if not d.startswith('depth')]


def test_reader_gives_the_places_the_robot_believed_in(run):
    cam, shots = recording.read(str(run / 'pictures'))
    assert cam == CAM and [s.name for s in shots[:2]] == ['robot1/front/000001', 'robot1/front/000002']
    assert shots[0].pose[:3, 3] == pytest.approx([0.03, -0.6, 0.35]) and np.allclose(shots[0].pose[:3, :3], camera(0, 0)[:3, :3])
    assert np.allclose(recording.true_poses(str(run / 'pictures'))['robot1/front/000001'], PLACES[0])
    assert shots[0].rgb()[50, 55, 0] > 200 and shots[0].covered() is None               # the box is red


def test_a_line_that_was_cut_off_is_left_out(run):
    with open(run / 'pictures' / 'robot1' / 'front' / 'frames.csv', 'a') as fh:
        fh.write('000009,9.0,1.0,2.')
    assert len(recording.read(str(run / 'pictures'))[1]) == len(PLACES)


def test_sensor_depth_becomes_the_hall(run):
    assert convert.main([str(run), '--source', 'sensor']) == 0
    r, = reports(run)
    assert r['pictures'] == 8 and r['places'] == 'corrected with the measured depth'
    assert r['compared_with_the_true_hall']['right_within_10_cm_pct'] > 99                # 3 cm beside
    folder = next(p for p in (run / 'hall_3d').iterdir())
    p, _ = cloud.read_ply(str(folder / 'hall.ply'))
    assert len(p) == r['points'] and cv2.imread(str(folder / 'hall.png')).shape == (900, 1600, 3)


def test_the_network_is_asked_once_per_picture_and_corrected(run, monkeypatch, tmp_path):
    config, weights = fine(tmp_path)
    monkeypatch.setattr(network, 'DepthNetwork', Guess)
    Guess.calls = 0
    assert convert.main([str(run), '--config', str(config), '--places', 'true']) == 0
    assert convert.main([str(run), '--config', str(config)]) == 0
    assert Guess.calls == 8                                                               # the second time from the files
    true_places, believed = sorted(reports(run), key=lambda r: r['places'], reverse=True)
    assert true_places['places'] == 'true' and true_places['weights_sha256'] == network.sha256(str(weights))
    assert true_places['compared_with_the_true_hall']['right_within_20_cm_pct'] > 90
    assert believed['compared_with_the_true_hall']['right_within_20_cm_pct'] > 85


def test_the_folder_of_a_real_robot_has_no_true_places_and_perhaps_no_depth(run, monkeypatch, tmp_path):
    os.remove(run / 'pictures' / 'transforms.json')
    shutil.rmtree(run / 'pictures' / 'robot1' / 'front' / 'depth')
    monkeypatch.setattr(network, 'DepthNetwork', Guess)
    config = str(fine(tmp_path)[0])
    assert convert.main([str(run), '--config', config]) == 0
    r, = reports(run)
    assert r['points'] > 0 and 'compared_with_the_true_hall' not in r
    assert convert.main([str(run), '--config', config, '--places', 'true']) == 2          # nobody knows them


def test_only_the_pictures_of_one_list(run):
    """The network is judged at places it has never seen; the joined hall has to be judged there too."""
    names = [f'robot1/front/color/{i + 1:06d}.jpg' for i in range(len(PLACES))]
    (run / 'pictures' / 'split.json').write_text(json.dumps({'train': names[:3], 'val': [], 'test': names[3:]}))
    assert convert.main([str(run), '--source', 'sensor', '--list', 'test']) == 0
    r, = reports(run)
    assert r['pictures'] == len(PLACES) - 3 and r['list'] == 'test'
    assert convert.main([str(run), '--source', 'sensor', '--list', 'val']) == 2                 # empty: said, not a crash


def test_the_errors_of_a_real_camera_spoil_the_depth_but_not_the_truth(run):
    cam, shots = recording.read(str(run / 'pictures'))
    noisy = recording.with_camera_errors(shots, cam, camera_noise.Noise())
    exact, seen = shots[0].measured(), noisy[0].measured()
    both = (exact > 0) & (seen > 0)
    assert 0.001 < np.abs(seen - exact)[both].mean() < 0.05 and (seen[exact > 0] == 0).any()    # holes too
    assert (seen == noisy[0].measured()).all()                                                  # read twice: the same errors
    assert convert.main([str(run), '--source', 'sensor', '--camera-errors']) == 0
    r, = reports(run)
    assert r['camera_errors']['baseline_m'] == 0.095
    assert r['compared_with_the_true_hall']['right_within_10_cm_pct'] > 97


def test_a_picture_whose_depth_is_missing_is_left_out_and_counted(run):
    os.remove(run / 'pictures' / 'robot1' / 'front' / 'depth' / '000001.png')
    assert convert.main([str(run), '--source', 'sensor']) == 0
    r, = reports(run)
    assert r['pictures'] == len(PLACES) - 1 and r['left_out_without_depth'] == 1


def test_half_a_file_is_never_taken_for_a_result(tmp_path, monkeypatch):
    path = tmp_path / 'a' / '1.png'

    def stopped(name, *_):
        open(name, 'wb').write(b'half')
        raise KeyboardInterrupt
    with monkeypatch.context() as m:
        m.setattr(cv2, 'imwrite', stopped)
        with pytest.raises(KeyboardInterrupt):
            recording.write_depth(str(path), np.ones((4, 4)))
    assert not path.exists()
    recording.write_depth(str(path), np.ones((4, 4)))
    assert recording.read_depth(str(path)) == pytest.approx(np.ones((4, 4)))


@pytest.mark.parametrize('break_it, message', [(lambda r: os.remove(r / 'pictures' / 'camera.json'), 'no pictures were saved'),
                                               (lambda r: shutil.rmtree(r / 'pictures' / 'robot1' / 'front' / 'depth'), 'was not saved')])
def test_missing_files_are_named(run, capsys, break_it, message):
    break_it(run)
    assert convert.main([str(run), '--source', 'sensor']) == 2
    assert message in capsys.readouterr().err


def test_what_the_real_camera_does_not_see_is_left_out(run):
    seen = np.zeros((CAM['h'], CAM['w']), np.uint8)
    seen[:, :80] = 255
    cv2.imwrite(str(run / 'pictures' / 'robot1' / 'front' / 'covered.png'), seen)
    d = recording.view(recording.read(str(run / 'pictures'))[1][0], None).depth()
    assert (d[:, 80:] == 0).all() and (d[:, :80] > 0).any()


def test_a_damaged_mask_of_the_camera_is_said(run, capfd):
    _, shots = recording.read(str(run / 'pictures'))
    assert shots[0].covered() is None and capfd.readouterr().err == ''             # no mask is normal and no reason for a warning
    (run / 'pictures' / 'robot1' / 'front' / 'covered.png').write_bytes(b'half')
    with pytest.raises(FileNotFoundError, match='damaged'):
        shots[0].covered()


def test_network_input_has_the_shape_it_learned():
    x = network.prepare(np.full((400, 640, 3), 255, np.uint8), (336, 210))
    assert x.shape == (3, 210, 336) and x.dtype == np.float32 and x[0, 0, 0] == pytest.approx((1 - 0.485) / 0.229)
    with pytest.raises(ValueError):
        network.prepare(np.zeros((400, 640, 3), np.uint8), (340, 210))


def test_few_measured_pictures_give_more_points_each():
    """n7_pictures_real2, 504 of 3414 pictures: 95 instead of 86 % of the hall found (2026-12-24)."""
    s = convert.settings()[1]
    few, many = convert.for_few(s, 504), convert.for_few(s, 3414)
    assert (few.step_px, few.min_agree) == (2, 2) and many == s and few.cube_m == s.cube_m


def test_the_report_names_the_settings_that_were_used(run):
    assert convert.main([str(run), '--source', 'sensor']) == 0
    folder = max((run / 'hall_3d').glob('sensor_*'))
    used = json.loads((folder / 'report.json').read_text())['settings']
    assert (used['step_px'], used['align_rounds']) == (2, 0)


def test_only_the_network_itself_needs_pytorch():
    assert 'torch' not in sys.modules


def test_near_points_cover_far_ones():
    p = np.array([[2.0, 0.0, 0.0], [4.0, 0.0, 0.0]])
    c = np.array([[255, 0, 0], [0, 0, 255]], np.uint8)
    img = draw.draw(p, c, np.array([0.0, 0.0, 0.0]), np.array([1.0, 0.0, 0.0]), size=(100, 80), dot_m=0.2)
    assert tuple(img[40, 50]) == (255, 0, 0) and tuple(img[0, 0]) == (245, 245, 245)
