"""Synthetic range returns only. Field recordings stay outside the repository."""
from math import radians
from types import SimpleNamespace

import pytest

from .field_compare import changed_cells, reobserved


def scan(values, bearing=0, step=1):
    return SimpleNamespace(header=SimpleNamespace(frame_id='base_scan'),
                           ranges=values, angle_min=radians(bearing),
                           angle_increment=radians(step), range_min=0., range_max=8.)


def test_clear_then_transient_then_clear_without_removing_simultaneous_near():
    ref = [scan([.16, 1.4, 1.4])] * 8
    event = [scan([.16, .41, .411])] * 4 + ref[:4]
    result = changed_cells(ref, event, ref)
    assert len(result) == 1 and result[0].frames == 4
    assert result[0].status == 'temporary'
    assert event[0].ranges == [.16, .41, .411]


@pytest.mark.parametrize('after,status', [(.41, 'persistent'), (0., 'unknown'),
                                          (float('nan'), 'unknown'), (.2, 'unknown')])
def test_absence_does_not_prove_clear(after, status):
    ref = [scan([2., 2.])] * 8
    e = [scan([.41, 0.])] * 8
    assert changed_cells(ref, e, [scan([after, 0.])] * 8)[0].status == status


def test_unobserved_reference_and_single_outlier_are_uncertain():
    a = [scan([0., 0.])] * 8
    b = [scan([.41, 0.])] * 8
    c = [scan([2., 2.])] * 8
    assert changed_cells(a, b, c)[0].status == 'unknown'
    assert changed_cells(c, b[:1]+c[:7], c)[0].status == 'unknown'


def test_reobservation_rotates_about_base_not_laser_and_counts_each_frame_once():
    seq = [scan([1., 1.002], step=.1)] * 8
    # In-place 90° rotation maps sensor point (1,0) to (.064,.936) in the old scan.
    assert reobserved(seq, 90., 86.).frames == 8
    assert reobserved(seq, 90., 90.).frames == 0
    assert reobserved(seq, 90., 86.).median_m == pytest.approx(.93819, abs=.001)


def test_wrap_invalid_only_near_only_and_frame_mismatch():
    assert reobserved([scan([1., 2.], 359.9)] * 6, 0., 0.).frames == 6
    assert reobserved([scan([.18, 0.])] * 8, 0., 0.).median_m is None
    bad = scan([1., 2.])
    bad.header.frame_id = 'wrong'
    with pytest.raises(ValueError):
        reobserved([bad], 10., 0.)
    with pytest.raises(ValueError):
        reobserved([scan([1., 2.])], float('nan'), 0.)


@pytest.mark.parametrize('after', [.2, 0.])
def test_adjacent_far_beam_does_not_establish_recovery(after):
    left = [scan([2., 2.])] * 8
    changed = [scan([.41, 0.])] * 8
    right = [scan([after, 2.])] * 8
    assert changed_cells(left, changed, right)[0].status == 'unknown'


def test_shifted_origin_revisit_requires_direct_beam():
    from .field_compare import revisit_disk
    from .occlusion import Scan, Sector

    def check(origin, yaw, rays, radius=.025):
        return revisit_disk(Scan(yaw, 0., 1., tuple(rays)), laser_xy=origin,
                            target_xy=(1., 0.), radius_m=radius, uncertainty_m=.002,
                            shadows=(Sector(0., 4.),)).state

    rays = [2.]*360
    assert check((0., 0.), 0., rays) == 'unknown'
    assert check((0., 0.), 10., rays) == 'observed'
    assert check((0., 0.), 10.5, rays, .004) == 'unknown'
    # The laser moved as well as rotating. The same world target now lies
    # on beam 350 even though the yaw did not change.
    rays[350] = float('nan')
    assert check((0., .176327), 0., rays) == 'unknown'
    rays[350] = .14
    assert check((0., .176327), 0., rays) == 'obstacle'
    rays[350] = 1.01
    assert check((0., .176327), 0., rays) == 'obstacle'
