"""Synthetic stationary records, no ROS graph or devices."""
from copy import deepcopy
import json
import math
import random

import pytest

from .swept_shadow import Capsule, report


def record(changes=None):
    rows = []
    for i in range(20):
        ranges = [2.] * 360
        for angle, value in (changes or {}).items():
            ranges[180+angle] = value
        rows.append(dict(angle_min=-math.pi, angle_increment=math.radians(1.),
                         stamp_ns=(i+1)*100_000_000, range_min=.16, range_max=8.,
                         ranges=ranges))
    return dict(scans=rows)


def test_offset_changes_front_and_rear_ranges_and_preserves_current_disk():
    model = Capsule()
    front, back = model.at(0), model.at(-180)
    assert front['current_exit_m'] == pytest.approx(.284)
    assert front['forward']['new_m'] == pytest.approx([.284, 1.034])
    assert front['reverse']['possible_new_m'] is None
    assert back['current_exit_m'] == pytest.approx(.156)
    assert back['reverse']['new_m'] == pytest.approx([.156, .906])
    assert back['forward']['possible_new_m'] is None
    assert back['reverse']['new_near_m'] == pytest.approx([.136, .30])
    assert back['reverse']['new_far_m'] == pytest.approx([.30, .926138], abs=.0001)


def test_post_shadow_is_between_current_footprint_and_30cm():
    model = Capsule()
    right = model.at(-56)
    start, end = right['forward']['new_m']
    assert .24 < start < end < .30
    assert end == pytest.approx(.22/math.sin(math.radians(56)))
    assert right['forward']['new_near_m'] is not None
    assert right['forward']['new_far_m'] is None
    assert right['reverse']['possible_new_m'] is None
    assert model.at(128)['forward']['possible_new_m'] is None
    assert model.at(128)['reverse']['new_near_m'] is not None
    # Behind the pivot, even a nominally side-facing ray can meet a reverse sweep.
    assert model.at(90)['reverse']['new_m'] is not None
    assert model.at(90)['forward']['new_m'] is None
    assert model.at(-49)['forward']['new_far_m'] is not None


def test_grazing_bin_does_not_require_its_centre_to_intersect():
    model = Capsule(offset_m=(0., 0.), yaw_error_deg=0., position_error_m=0.)
    for side in ('forward', 'reverse'):
        ray = model.at(90)[side]
        assert ray['new_m'] is None
        assert ray['possible_new_m'][1] > .22


def test_uncertainty_bounds_include_independently_sampled_displaced_lasers():
    rng = random.Random(1705)
    for length, offset in ((.75, (-.064, 0.)), (.04, (.05, -.035))):
        model = Capsule(offset_m=offset, length_m=length)
        for a in range(-180, 180, 3):
            bounds = model.at(a)
            for _ in range(5):
                theta = rng.uniform(-math.pi, math.pi)
                x = offset[0]+.02*math.cos(theta)
                y = offset[1]+.02*math.sin(theta)
                az = math.radians(a+rng.uniform(-1, 1))
                u, v = math.cos(az), math.sin(az)

                def exit_range(dx):
                    # Independent distance-to-segment bisection.
                    lo, hi = 0., 2.
                    for _ in range(50):
                        mid = (lo+hi)/2
                        px = x+mid*u
                        nearest = min(max(px, min(0., dx)), max(0., dx))
                        if math.hypot(px-nearest, y+mid*v) <= .22:
                            lo = mid
                        else:
                            hi = mid
                    return lo

                start = exit_range(0.)
                low, high = bounds['current_exit_bounds_m']
                assert low-1e-12 <= start <= high+1e-12
                for name, dx in (('forward', length), ('reverse', -length)):
                    end = exit_range(dx)
                    if end > start+1e-10:
                        low, high = bounds[name]['possible_new_m']
                        assert low-1e-12 <= start < end <= high+1e-12


def test_nominal_side_or_end_cap_intersection_matches_capsule_boundary():
    for offset in ((-.064, 0.), (.08, .05)):
        for length in (.04, .75):
            model = Capsule(offset_m=offset, length_m=length)
            for a in range(-180, 180):
                ray = model.at(a)
                for side, dx in (('forward', length), ('reverse', -length)):
                    segment = ray[side]['new_m']
                    end = segment[1] if segment else ray['current_exit_m']
                    x = offset[0]+end*math.cos(math.radians(a))
                    y = offset[1]+end*math.sin(math.radians(a))
                    closest = min(max(x, min(0., dx)), max(0., dx))
                    assert math.hypot(x-closest, y) == pytest.approx(.22)


def test_evidence_not_merged_or_cleared_and_weak_directions_retained():
    capture = record({-56: .16, -49: None, 128: None, 5: .5, 0: .29, -180: .19, 90: .27})
    for row in capture['scans'][10:]:
        row['ranges'][180-62] = None
    original = deepcopy(capture)
    result = report(capture, details=True)
    assert capture == original
    assert result['raw_near'] == 80
    assert result['candidate_points'] == 20
    assert result['near_locations'] == dict(current=20, forward=20, reverse=20, outside=20)
    assert result['no_direct_deg'] == [-180, -56, -49, 0, 90, 128]
    assert -62 in result['weak_deg']
    assert -56 in result['forward']['new_near_deg']
    assert 56 in result['post_band_deg']  # keep empirical post band even with distant rays
    assert 128 in result['reverse']['new_near_deg']
    assert 128 not in result['forward']['new_near_deg']
    assert 5 in result['short_direct_deg']
    assert result['bearings']['-49']['state'] == 'missing_only'
    assert result['behind'] == result['clearance'] == 'unknown'
    assert not result['motion_authorized']
    json.dumps(result, allow_nan=False)


def test_missing_timing_replay_and_unreliable_capture_are_labelled():
    sample = record()
    assert report(sample)['timing_ready'] is False
    sample.update(timing={k: dict(time_ready=True) for k in ('/scan', '/odom')},
                  replay=True, source='OFFLINE_REPLAY', real_evidence=False)
    result = report(sample)
    assert result['timing_ready'] and result['replay'] and not result['real_evidence']
    assert result['source'] == 'OFFLINE_REPLAY'
    assert not result['motion_authorized'] and result['clearance'] == 'unknown'
    assert 'bearings' not in result
    sample['timing']['/scan']['time_ready'] = False
    assert not report(sample)['timing_ready']


@pytest.mark.parametrize('fault', ['few', 'gap', 'partial', 'wrong_frame', 'bad_range'])
def test_invalid_scan_series_rejected(fault):
    rows = record()['scans']
    if fault == 'few':
        rows = rows[:9]
    elif fault == 'gap':
        rows[-1]['stamp_ns'] += 80_000_000
    elif fault == 'partial':
        rows[0]['ranges'] = rows[0]['ranges'][:100]
    elif fault == 'wrong_frame':
        rows[0]['frame_id'] = 'odom'
    else:
        rows[0]['ranges'][0] = True
    with pytest.raises(ValueError):
        report(dict(scans=rows))


@pytest.mark.parametrize('kwargs', [
    dict(length_m=0.), dict(length_m=math.inf), dict(radius_m=.05), dict(radius_m=True),
    dict(offset_m=(0.,)), dict(offset_m=(.2, .1)), dict(position_error_m=-.1),
    dict(yaw_error_deg=math.nan), dict(yaw_error_deg=-1.), dict(yaw_error_deg=180),
])
def test_invalid_projection(kwargs):
    with pytest.raises(ValueError):
        Capsule(**kwargs)


def test_nominal_and_inner_close_echo_counts_distinguish_error_sensitive_points():
    sample = record({123: .194, 124: .214, 0: .29})
    result = report(sample)
    assert result['near_locations'] == dict(current=0, forward=20, reverse=40, outside=0)
    assert result['candidate_locations'] == dict(current=0, forward=0, reverse=20, outside=0)
    assert result['new_near_inner_points'] == dict(forward=0, reverse=20)
    assert report(sample, details=True)['new_near_inner_groups'] == [
        dict(direction='reverse', bearing_deg=124, range_mm=214, candidate=None, points=20)]
    wider = report(sample, position_error_m=.05)
    assert wider['new_near_inner_points'] == dict(forward=0, reverse=0)
    assert wider['near_locations'] == result['near_locations']


def test_weak_directions_use_sampled_fraction_and_both_halves():
    sample = record()
    for i, row in enumerate(sample['scans']):
        if i < 4:
            row['ranges'][180] = None
        if i >= 15:
            row['ranges'][181] = None
        if i >= 10:
            row.update(angle_min=math.radians(-180.), angle_increment=math.radians(2.),
                       ranges=row['ranges'][::2])
    result = report(sample)
    assert 0 not in result['weak_deg']  # 80%, with six and ten direct-only sweeps
    assert 1 in result['weak_deg']      # all ten sampled are direct, but all are early
    for row in sample['scans'][:5]:
        row['ranges'][180] = None
    assert 0 in report(sample)['weak_deg']


def test_far_target_angle_cannot_cover_every_near_point():
    # The .30 m cutoff belongs to the re-observation method, not the lidar.
    model = Capsule()
    gap = model.pivot_gap(-56, 'forward', 30)
    assert gap == pytest.approx(model.at(-56)['forward']['new_m'])
    assert model.pivot_gap(-56, 'reverse', 30) is None
    assert model.pivot_gap(0, 'forward', 30) is None
    rear = model.pivot_gap(128, 'reverse', 30)
    assert rear[1] == pytest.approx(.30 - 2*.064*math.sin(math.radians(15)))
    assert rear[1] < model.at(128)['reverse']['new_m'][1]
    data = report(record({-56: math.inf, 128: .18}))
    assert -56 in data['forward']['nominal_pivot_gap_deg']
    assert 128 in data['reverse']['nominal_pivot_gap_deg']
    assert not data['motion_authorized'] and data['behind'] == 'unknown'


def test_no_pivot_offset_means_no_gain_from_yaw():
    model = Capsule(offset_m=(0., 0.))
    assert model.pivot_gap(0, 'forward', 180) == pytest.approx([.22, .30])
    assert model.pivot_gap(0, 'forward', 0) == pytest.approx([.22, .30])


@pytest.mark.parametrize('side,limit', [('both', 30), ('reverse', False), ('reverse', -1),
                                        ('forward', 181), ('forward', math.nan)])
def test_bad_pivot_request(side, limit):
    with pytest.raises(ValueError):
        Capsule().pivot_gap(0, side, limit)
