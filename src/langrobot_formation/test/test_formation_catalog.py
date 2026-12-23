"""Universal formation catalogue: generation, validation, footprints, drivability, custom files (no ROS)."""
import json
import math

import pytest

from langrobot_formation import formation_catalog as fc
from langrobot_formation import formation_geometry as fg

STATIC_ONLY = sorted(set(fc.CATALOG) - {'column', 'two_teams', 'custom'})
PROMPT_EXAMPLE = [[0, 0], [-0.8, 0.8], [-0.8, -0.8], [-1.6, 1.6], [-1.6, 0], [-1.6, -1.6], [-2.4, 0]]


def test_catalog_covers_the_required_types():
    required = {'column', 'double_column', 'triple_column', 'row', 'rectangle', 'grid', 'square', 'v', 'inverted_v',
                'diamond', 'wedge', 'circle', 'semicircle', 'staggered', 'echelon_left', 'echelon_right', 'arrow',
                'cross', 'two_teams', 'two_teams_side', 'three_teams', 'custom'}
    assert required <= set(fc.CATALOG)


@pytest.mark.parametrize('name', sorted(set(fc.CATALOG) - {'custom'}))
def test_every_default_formation_is_geometrically_valid_for_seven_robots(name):
    s = fc.build(name)
    assert s.level in (fc.GEOMETRY_VALID, fc.DRIVABLE), s.problems
    assert len(s.slots) == fc.N_ROBOTS
    assert (s.slots[0].x, s.slots[0].y) == (0.0, 0.0)
    assert s.min_centre_distance >= fc.DEFAULT_MIN_CLEARANCE - 1e-9
    assert s == fc.build(name)                    # deterministic


def test_only_single_lane_formations_with_the_leader_in_front_are_drivable():
    assert fc.build('column').drivable and fc.build('two_teams').drivable
    for name in STATIC_ONLY:
        s = fc.build(name)
        assert not s.drivable and s.level == fc.GEOMETRY_VALID, name
    assert not fc.build('column', {'leader_slot': 3}).drivable          # leader in the middle: static only
    assert not fc.build('column', {'orientation_deg': 90}).drivable
    assert not fc.build('column', {'spacing': 0.6}).drivable           # below the driving minimum 0.7 m
    assert 'side lanes' in fc.build('v').drive_reason


def _as_set(slots):
    return sorted((round(q.x, 6) + 0.0, round(q.y, 6) + 0.0) for q in slots)


def test_existing_numbered_formations_give_the_same_slots():
    """Backward compatibility with formation_geometry.py (path coordinates: x = -s, y = d)."""
    assert _as_set(fc.build('column', {'spacing': 0.9}).slots) == \
        _as_set([fc.Slot(-q.s, q.d) for q in fg.build(0, {'spacing': 0.9}).slots])
    assert _as_set(fc.build('three_abreast', {'lateral_spacing': 0.75, 'longitudinal_spacing': 0.8}).slots) == \
        _as_set([fc.Slot(-q.s, q.d) for q in fg.build(4, {}).slots])
    g = fg.build(1, {'rows': 4, 'cols': 2, 'lateral_spacing': 0.75, 'longitudinal_spacing': 0.8})
    assert _as_set(fc.build('grid', {'rows': 4, 'columns': 2, 'lateral_spacing': 0.75,
                                     'longitudinal_spacing': 0.8}).slots) == _as_set([fc.Slot(-q.s, q.d) for q in g.slots])
    for number in range(5):
        assert fc.resolve(number).existing_id == number


@pytest.mark.parametrize('name,params,text', [
    ('pentagon', {}, 'unknown formation'),
    ('column', {'radius': 1.0}, 'does not use'),
    ('column', {'spacing': 0.2}, 'outside'),
    ('column', {'spacing': float('nan')}, 'not a finite'),
    ('grid', {'rows': 2.5}, 'whole number'),
    ('grid', {'rows': 2, 'columns': 3}, 'positions for 7'),
    ('v', {'angle_deg': 90}, 'outside'),
    ('column', {'leader_slot': 9}, 'outside'),
    ('cross', {'arm_rear': 1}, 'hold'),
    ('two_teams', {'team_sizes': [3, 3]}, 'summing to 7'),
    ('three_teams', {'team_sizes': [5, 2]}, '3 teams'),
    ('column', {'empty_cells': [1]}, 'does not use empty_cells'),
    ('row', {'positions': PROMPT_EXAMPLE}, 'custom'),
])
def test_invalid_parameters_are_rejected_with_a_reason(name, params, text):
    with pytest.raises(fc.FormationError, match=text):
        fc.build(name, params)


def test_grid_with_more_positions_than_robots():
    s = fc.build('grid', {'rows': 2, 'columns': 4})                     # 8 positions, 7 robots: one rear cell empty
    assert len(s.slots) == 7 and sum(1 for q in s.slots if abs(q.x + 0.8) < 1e-9) == 3
    t = fc.build('grid', {'rows': 2, 'columns': 4, 'empty_cells': [0]})   # front-left cell empty instead
    assert sum(1 for q in t.slots if abs(q.x) < 1e-9) == 3
    with pytest.raises(fc.FormationError, match='6 positions for 7'):
        fc.build('grid', {'rows': 2, 'columns': 4, 'empty_cells': [0, 1]})
    with pytest.raises(fc.FormationError, match='8 positions left'):      # explicit empty cells must leave exactly 7
        fc.build('grid', {'rows': 3, 'columns': 3, 'empty_cells': [0]})
    with pytest.raises(fc.FormationError, match='outside'):
        fc.build('grid', {'rows': 2, 'columns': 4, 'empty_cells': [8]})


def test_team_sizes_are_configurable():
    s = fc.build('two_teams', {'team_sizes': [3, 4], 'spacing': 0.85})
    assert [q.team for q in s.slots] == ['A'] * 3 + ['B'] * 4
    s = fc.build('three_teams', {'team_sizes': [3, 2, 2]})
    assert [q.team for q in s.slots].count('C') == 2


def test_footprint_overlap_and_clearance_name_the_affected_slots():
    pts = [[0, 0], [-0.8, 0], [-1.6, 0], [-2.4, 0], [-3.2, 0], [-4.0, 0], [-4.2, 0]]
    s = fc.build('custom', {'positions': pts})
    assert s.level == fc.GEOMETRY_INVALID
    assert any(ix == [5, 6] and 'overlap' in txt for ix, txt in s.to_dict()['problems'])
    dup = fc.build('custom', {'positions': [[0, 0]] * 2 + PROMPT_EXAMPLE[2:]})
    assert any('same position' in txt for _, txt in dup.problems)
    side = fc.build('custom', {'positions': [[0, 0], [0, 0.45]] + [[-1.0 * k, 0] for k in range(1, 6)]})
    assert any('centres 0.45' in txt for _, txt in side.problems)   # footprints 0.24 m apart, centres too close
    # rotated robots: 90 deg yaw makes the 0.34 m length point sideways
    rot = fc.build('custom', {'positions': [[0, 0, 0], [0, 0.42, math.pi / 2]] + [[-1.0 * k, 0] for k in range(1, 6)]})
    assert any(ix == (0, 1) and 'footprints' in txt for ix, txt in rot.problems)


def test_polygon_gap():
    a = fc.footprint(fc.Slot(0, 0))
    assert fc.polygon_gap(a, fc.footprint(fc.Slot(1.0, 0))) == pytest.approx(1.0 - fc.FOOTPRINT_LENGTH)
    assert fc.polygon_gap(a, fc.footprint(fc.Slot(0, 0.5))) == pytest.approx(0.5 - fc.FOOTPRINT_WIDTH)
    assert fc.polygon_gap(a, fc.footprint(fc.Slot(0.1, 0.1))) == 0.0
    assert fc.polygon_gap(a, fc.footprint(fc.Slot(0, 0, math.pi / 4))) == 0.0


def test_custom_file_with_the_example_from_the_requirements():
    params = fc.load_custom(json.dumps({'name': 'example', 'positions': PROMPT_EXAMPLE}))
    s = fc.build('custom', params)
    assert s.level == fc.GEOMETRY_VALID and not s.drivable
    assert s.min_centre_distance == pytest.approx(0.8)


@pytest.mark.parametrize('text,msg', [
    ('{not json', 'not valid JSON'),
    ('[1, 2]', 'object'),
    ('{"positions": [[0, 0]], "colour": 1}', 'unknown keys'),
    ('{"positions": [1, 2]}', 'list of'),
])
def test_custom_file_errors(text, msg):
    with pytest.raises(fc.FormationError, match=msg):
        fc.load_custom(text)


@pytest.mark.parametrize('pts,msg', [
    (PROMPT_EXAMPLE[:6], 'needs 7 positions'),
    (PROMPT_EXAMPLE[:6] + [[0.0, float('inf')]], 'not finite'),
    (PROMPT_EXAMPLE[:6] + [[1.0]], 'expected'),
])
def test_custom_positions_are_validated(pts, msg):
    with pytest.raises(fc.FormationError, match=msg):
        fc.build('custom', {'positions': pts})


def test_orientation_scale_and_leader_position():
    s = fc.build('row', {'orientation_deg': 90})
    assert all(abs(q.y) < 1e-9 or abs(q.x) > 0 for q in s.slots) and max(abs(q.y) for q in s.slots) < 1e-9
    assert all(abs(q.yaw - math.pi / 2) < 1e-9 for q in s.slots)
    big = fc.build('column', {'scale': 1.5})
    assert big.slots[1].x == pytest.approx(-1.2)
    led = fc.build('column', {'leader_slot': 3})
    assert (led.slots[0].x, led.slots[0].y) == (0.0, 0.0)
    assert sorted(round(q.x, 6) for q in led.slots) == [-2.4, -1.6, -0.8, 0.0, 0.8, 1.6, 2.4]


def test_describe_catalog_lists_parameters():
    text = fc.describe_catalog()
    assert '--angle ' in text and 'echelon_left' in text and 'SetFormation 0' in text


def test_spacing_shorthand_for_row_and_lane_formations():
    """Requirement example: "preview --formation diamond --spacing 0.90"."""
    s = fc.build('diamond', {'spacing': 0.9})
    assert s.params['longitudinal_spacing'] == 0.9 and s.params['lateral_spacing'] == 0.9
    g = fc.build('grid', {'spacing': 0.9, 'lateral_spacing': 0.8})          # explicit value wins
    assert g.params['longitudinal_spacing'] == 0.9 and g.params['lateral_spacing'] == 0.8
    with pytest.raises(fc.FormationError, match='does not use'):
        fc.build('circle', {'spacing': 0.9})
