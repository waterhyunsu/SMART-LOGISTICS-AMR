"""Artificial pairs and windows. No sensor driver or captured data."""
from math import inf, nan

import pytest

from .occlusion import Scan, Sector, observe
from .recurring import classify, evidence, fit


def frame(bearing=46., distance=.175, *, yaw=0., start=-.5, count=360, changes=None):
    rays = [2.] * count
    index = int(round((bearing - .5 - start) % 360))
    rays[index] = rays[(index + 1) % count] = distance
    for i, value in (changes or {}).items():
        rays[i] = value
    return Scan(yaw, start, 1., tuple(rays), .0)


def window(**kwargs):
    return [frame(**kwargs) for _ in range(10)]


def calibration():
    return fit({'desk': window(), 'floor': window(yaw=75., start=-30.5, count=359)})


def test_sensor_frame_repeat_does_not_modify_obstacle():
    templates = calibration()
    match, = templates
    assert match.bearing_deg == pytest.approx(46.)
    assert match.range_m == pytest.approx(.175)
    assert dict(match.counts) == {'desk': 10, 'floor': 10}
    scan = frame(46., .177, yaw=22., start=-15.5)
    assert classify(scan, templates) == ((61, 62),)
    assert observe(scan, Sector(68., 1.), (), .30).state == 'obstacle'
    assert scan.ranges[61:63] == (.177, .177)


def test_angle_and_range_both_required():
    for options in ({'bearing': 51.}, {'distance': .204}):
        assert classify(frame(**options), calibration()) == ()
        assert fit({'desk': window(), 'floor': window(**options)}) == ()


def test_transient_or_reused_window_cannot_establish_recurrence():
    repeated = window()
    assert not fit({'desk': repeated})
    assert not fit({'desk': repeated, 'floor': repeated[:]})
    assert not fit({'desk': repeated, 'floor': window()[:1] + window(bearing=90.)})
    assert not fit({'desk': repeated, 'floor': []})


@pytest.mark.parametrize('changes', [{45: .22}, {48: .25}, {45: 0.}, {48: inf},
                                     {48: nan}, {47: 2.}, {46: .16, 47: .19}])
def test_near_clusters_missing_flanks_and_large_range_jumps_excluded(changes):
    assert classify(frame(changes=changes), calibration()) == ()


def test_short_arc_and_unbracketed_endpoints_excluded():
    assert classify(frame(count=150), calibration()) == ()
    assert classify(frame(count=359, start=45.5), calibration()) == ()
    assert classify(frame(start=46.5), calibration()) == ()


def test_sensor_angle_wrap_is_distinct_from_index_wrap():
    templates = fit({'desk': window(bearing=180.), 'floor': window(bearing=181.)})
    assert len(templates) == 1
    assert classify(frame(179.), templates) == ((179, 180),)


def test_two_disjoint_pairs_survive_background_change():
    options = {300: .152, 301: .155}
    templates = fit({'desk': window(changes=options),
                     'floor': window(changes={**options, 45: .51, 48: 1.2})})
    assert len(templates) == 2
    assert classify(frame(changes=options), templates) == ((46, 47), (300, 301))
    assert classify(frame(changes=options), iter(templates)) == ((46, 47), (300, 301))


def test_mixed_frame_preserves_unclassified_returns():
    scan = frame(changes={75: .18, 110: .15, 111: .16, 112: nan,
                          210: .19, 211: .19, 212: .19})
    proof = evidence(scan, calibration())
    assert proof.candidates == ((46, 47),)
    assert proof.single == (75,)
    assert proof.unknown_neighbor == (110, 111)
    assert proof.other == (210, 211, 212)
    assert proof.near == (46, 47, 75, 110, 111, 210, 211, 212)


def test_boundary_pairs_are_not_joined_or_discarded():
    scan = frame(changes={0: .19, 1: .19, 358: .20, 359: .20})
    result = evidence(scan, calibration())
    assert result.other == (0, 1, 358, 359)
    assert result.near == (0, 1, 46, 47, 358, 359)
