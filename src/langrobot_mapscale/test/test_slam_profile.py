"""slam_profile:=light must change slam_toolbox's parameters (regression: the overrides were first written beside
ros__parameters, where slam_toolbox ignores them; run s2_n7_headless_rtf0.1_slamlight, 2026-12-19, invalid)."""
import os
import sys

import pytest
import yaml

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(PKG, 'langrobot_mapscale'))
import layouts  # noqa: E402


def test_light_profile_lands_inside_ros_parameters():
    base = {'ros__parameters': {'transform_publish_period': 0.02, 'minimum_time_interval': 0.2, 'throttle_scans': 1,
                                'map_update_interval': 5.0}}
    with open(os.path.join(PKG, 'config', 'slam_light.yaml')) as fh:
        light = yaml.safe_load(fh)
    out = layouts.merge_ros_params(base, light)
    assert set(out) == {'ros__parameters'}
    assert out['ros__parameters'] == {'transform_publish_period': 0.1, 'minimum_time_interval': 0.5,
                                      'throttle_scans': 2, 'map_update_interval': 5.0}
    assert base['ros__parameters']['throttle_scans'] == 1          # the base is not modified


def test_unknown_override_is_refused():
    with pytest.raises(ValueError):
        layouts.merge_ros_params({'ros__parameters': {'a': 1}}, {'tranform_publish_period': 0.1})
