"""langrobot_mapscale/dds_numbers.py: a message box of its own for every program (n7_fact_dc2 2026-12-25: the allocator inherited one and was deaf)."""
import os
import re
import sys
import xml.etree.ElementTree as ET

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'langrobot_mapscale'))
import dds_numbers  # noqa: E402

PROFILE = os.path.join(HERE, '..', 'config', 'dds_one_computer.xml')


def number(path):
    with open(path) as fh:
        text = fh.read()
    ET.fromstring(text.encode())                      # still a well-formed file
    return int(re.search(r'<participantID>(\d+)<', text)[1])


def test_every_program_gets_another_number(tmp_path):
    n = dds_numbers.Numbers(PROFILE, str(tmp_path / 'dds'))
    got = [number(n.env()[dds_numbers.ENV]) for _ in range(105)]
    assert len(set(got)) == 105 and min(got) == dds_numbers.FIRST and max(got) <= dds_numbers.LAST


def test_the_rest_of_the_profile_stays(tmp_path):
    with open(PROFILE) as fh:
        before = fh.read()
    after = dds_numbers.with_number(before, 42)
    assert after.replace('<participantID>42</participantID>', '') == before


def test_too_many_programs_are_refused(tmp_path):
    n = dds_numbers.Numbers(PROFILE, str(tmp_path))
    n.next = dds_numbers.LAST
    n.env()
    with pytest.raises(ValueError, match='no message box left'):
        n.env()


def test_a_profile_without_a_place_for_the_number_is_refused():
    with pytest.raises(ValueError):
        dds_numbers.with_number('<dds/>', 3)
    with open(PROFILE) as fh, pytest.raises(ValueError):
        dds_numbers.with_number(dds_numbers.with_number(fh.read(), 3), 4)


def test_a_program_that_is_started_again_gets_another_number(tmp_path):
    n = dds_numbers.Numbers(PROFILE, str(tmp_path))
    path = n.env()[dds_numbers.ENV]
    other = number(n.env()[dds_numbers.ENV])
    first = number(path)
    assert n.renew(path) and number(path) not in (first, other)
    n.next = dds_numbers.LAST + 1
    before = number(path)
    assert not n.renew(path) and number(path) == before          # none left: it starts all the same


def test_without_a_profile_only_the_number_is_set(tmp_path):
    path = dds_numbers.Numbers(None, str(tmp_path)).env()[dds_numbers.ENV]
    assert number(path) == dds_numbers.FIRST
    with open(path) as fh:
        assert 'transport' not in fh.read()
