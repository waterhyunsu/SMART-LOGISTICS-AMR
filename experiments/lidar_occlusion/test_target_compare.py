"""Artificial target controls. No hardware or stored site data."""
from math import radians
from types import SimpleNamespace

import pytest

from .supports import Support
from .target_compare import target_contrast


def window(start, value):
    def frame(n):
        stamp = SimpleNamespace(sec=n // 10, nanosec=(n % 10) * 100000000)
        return SimpleNamespace(header=SimpleNamespace(frame_id='base_scan', stamp=stamp),
                               angle_min=radians(-180), angle_increment=radians(1.5),
                               ranges=[2.] * 120 + [value] + [2.] * 119,
                               range_min=.16, range_max=8.)
    return [frame(n) for n in range(start, start + 5)]


def compare(*windows, **kwargs):
    return target_contrast(*windows, bearing_deg=360., distance_m=.17,
                           tolerance_m=.002, **kwargs)


def test_target_on_and_off_or_hidden_by_proposed_post():
    data = window(10, 2.), window(20, .17), window(30, 2.)
    result = compare(*data)
    assert result.status == 'observed_change' and result.during.near == 5
    assert not result.motion_authorized
    conflict = compare(*data, supports=[Support(.173, 0., .006)])
    assert conflict.status == 'mask_conflict' and conflict.during.masked == 5
    assert data[1][0].ranges[120] == .17


@pytest.mark.parametrize('value,status', [(.17, 'baseline_overlap'),
                                          (0., 'inconclusive'), (.12, 'inconclusive'),
                                          (.161, 'inconclusive'), (float('nan'), 'inconclusive')])
def test_persistent_missing_and_closer_echoes(value, status):
    r = compare(window(10, value), window(20, .17), window(30, 2.))
    assert r.status == status and not r.motion_authorized
    assert r.before.near == (5 if 0 < value <= .30 else 0)


def test_flank_does_not_prove_centre_observation():
    middle = window(20, 2.)
    for frame in middle:
        frame.ranges[121] = .17
    assert compare(window(10, 2.), middle, window(30, 2.)).status == 'inconclusive'


def test_timing_and_geometry_checks():
    before, during, after = window(10, 2.), window(20, .17), window(30, 2.)
    with pytest.raises(ValueError):
        compare(before, during, before)
    with pytest.raises(ValueError):
        compare(before, during[:4], after)
    for frame in during:
        frame.ranges.pop()
        frame.ranges.pop()
        frame.ranges.pop()
        frame.ranges.pop()
    assert compare(before, during, after).status == 'inconclusive'
    during[1].header.frame_id = 'other'
    with pytest.raises(ValueError):
        compare(before, during, after)
