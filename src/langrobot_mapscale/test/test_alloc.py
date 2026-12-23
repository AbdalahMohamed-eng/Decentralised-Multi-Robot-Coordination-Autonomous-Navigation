"""Claim registry: claims that do not reserve frontier space (skip). Pure, no ROS.
Regression of the 2026-12-20 depot run (strategy sector_division): the rear robots' measurement claims closed every
frontier within the claim radius of the rear point, so robots 4/5 had nothing offered and were never re-assigned."""
import os
import sys
from types import SimpleNamespace

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'langrobot_mapscale'))
import alloc  # noqa: E402


def registry_with_measure_claim():
    reg = alloc.ClaimRegistry(radius=3.0)
    assert reg.grant('robot7', (-6.7, 0.0), (-6.7, 0.0, 3.14), 0.0, exclusive=False) is not None
    return reg


def test_owner_near_default_sees_every_claim():
    reg = registry_with_measure_claim()
    assert reg.owner_near((-4.5, 1.0), ignore='robot4') == 'robot7'


def test_owner_near_skips_listed_robots():
    reg = registry_with_measure_claim()
    assert reg.owner_near((-4.5, 1.0), ignore='robot4', skip={'robot7'}) is None


def test_offered_passes_skip_through():
    reg = registry_with_measure_claim()
    fm = SimpleNamespace(frontiers=[SimpleNamespace(centroid=(-4.5, 1.0))], keys=[(0, 0)], gain_m2=[20.0])
    assert alloc.offered(fm, lambda k: False, reg, 'robot4') == []
    assert alloc.offered(fm, lambda k: False, reg, 'robot4', skip={'robot7'}) == [0]
