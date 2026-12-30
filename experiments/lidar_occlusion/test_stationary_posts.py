"""Stationary, synthetic LDS-02 samples. No driver or ROS graph."""
from copy import deepcopy
import json
from math import cos, inf, nan, radians, sin
from types import SimpleNamespace

import pytest

from .stationary_posts import report
from .supports import Support


def scan(seq, values=None, n=360):
    rays = [2.]*n
    for angle, r in (values or {}).items():
        rays[angle+180] = r
    return dict(angle_min=radians(-180), angle_increment=radians(1),
                range_min=.16, range_max=8., ranges=rays, stamp_ns=seq*100_000_000)


def test_recurrent_returns_with_missing_centre_and_clear_flanks():
    # No useful centre distance in spite of distant returns on both flanks.
    rows = [scan(i, {56: 0., 57: .163, 58: None, 59: inf}) for i in range(1, 11)]
    before = deepcopy(rows)
    out = report(rows)
    assert rows == before
    left = out['regions']['front_left']
    assert left['candidate_frames'] == left['distant_flanks_only_frames'] == 10
    assert left['recurring_sector'] and left['survey_matches'] == 0
    assert left['behind'] == 'unknown'
    assert out['raw_near'] == out['in_band'] == 10 and not out['motion_authorized']
    json.dumps(out, allow_nan=False)


def test_conflicting_surface_on_flank_below_sensor_min_and_outer_boundary():
    out = report([scan(1, {-57: .158, -56: .166, -53: .15, 123: .180, 124: .214})])
    assert (out['raw_near'], out['in_band'], out['boundary'], out['residual']) == (5, 1, 1, 3)
    assert [r['range_mm'] for r in out['unmatched']] == [150, 180, 214]
    right = out['regions']['front_right']
    assert right['candidate_frames'] == right['mixed_frames'] == 1
    assert right['distant_flanks_only_frames'] == 0
    assert out['regions']['rear_left']['other_near_frames'] == 1
    assert not out['motion_authorized']


def test_missing_flank_does_not_count_as_distant():
    rows = [scan(1, {57: .162, **{i: nan for i in range(58, 70)}})]
    left = report(rows)['regions']['front_left']
    assert left['missing_flank_frames'] == 1
    assert left['distant_flanks_only_frames'] == 0


def test_survey_evidence_is_separate_from_recurrence():
    a = radians(57)
    support = Support(.166*cos(a), .166*sin(a), .008)
    out = report([scan(1, {57: .163}), scan(2, {57: .163, 58: .200})], supports=[support])
    left = out['regions']['front_left']
    assert left['candidate_points'] == 2 and left['survey_matches'] == 1
    assert not left['recurring_sector']
    assert out['raw_near'] == 3 and not out['motion_authorized']


def test_partial_and_unordered_records_cannot_support_recurrence():
    rows = [scan(i, {-55: .156, -56: .158}, n=300) for i in range(1, 11)]
    data = report(rows)
    assert data['partial'] == 10 and data['raw_near'] == 20
    assert not data['regions']['front_right']['recurring_sector']
    rows = [scan(i, {-55: .156, -56: .158}) for i in range(1, 11)]
    for row in rows:
        del row['stamp_ns']
    data = report(rows)
    assert not data['ordered'] and not data['regions']['front_right']['recurring_sector']


def test_one_vote_per_distinct_sweep():
    rows = [scan(i, {57: .162, 58: .163}) for i in range(1, 10)]
    assert not report(rows)['regions']['front_left']['recurring_sector']
    with pytest.raises(ValueError):
        report(rows + rows)
    with pytest.raises(ValueError):
        report(rows + [scan(9)])
    with pytest.raises(ValueError):
        report([])
    with pytest.raises(ValueError):
        report([dict(scan(1), frame_id='map')])
    del rows[-1]['stamp_ns']
    with pytest.raises(ValueError):
        report(rows)


def test_laserscan_like_input_and_zero_returns():
    msg = SimpleNamespace(**scan(1, {-55: .156}))
    msg.header = SimpleNamespace(frame_id='base_scan', stamp=SimpleNamespace(sec=3, nanosec=4))
    assert report([msg])['raw_near'] == 1
    out = report([scan(1, {i: 0. for i in range(-180, 180)})])
    assert out['raw_near'] == 0 and not out['motion_authorized']
    assert all(region['behind'] == 'unknown' for region in out['regions'].values())


@pytest.mark.parametrize('mm', [184, 193, 194, 213, 214])
def test_rear_pair_is_flagged_but_not_cleared(mm):
    row = scan(1, {120: .164, 123: mm / 1000})
    a = radians(120)
    support = Support(.167*cos(a), .167*sin(a), .006)
    out = report([row], supports=[support])
    assert out['rear_pair_frames'] == 1
    assert out['regions']['rear_left']['survey_matches'] == 0
    assert out['raw_near'] == 2 and not out['motion_authorized']
    row = scan(1, {120: .164, 121: .22, 123: mm / 1000})
    assert report([row])['rear_pair_frames'] == 0
