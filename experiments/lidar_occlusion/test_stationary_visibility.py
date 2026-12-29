"""Stationary capture dictionaries. No DDS, display or motor control."""
from copy import deepcopy
import json
import math

import pytest

from .stationary_visibility import report


def sweep(t, overrides, *, count=360, step=1., start=-180.):
    distances = [2.]*count
    for bearing, value in overrides.items():
        distances[round((bearing - start)/step)] = value
    return dict(angle_min=math.radians(start), angle_increment=math.radians(step),
                range_min=0., range_max=8., ranges=distances, stamp_ns=t*100_000_000)


def test_neighbours_and_frequent_candidate_cannot_fill_a_blind_centre():
    scans = [sweep(i, {-57: 1.7, -56: .158 if i % 2 else None, -55: 1.5, 57: None})
             for i in range(1, 25)]
    saved = deepcopy(scans)
    result = report(scans, details=True)
    assert saved == scans
    assert result['no_direct_deg'] == [-56, 57]
    assert result['states'] == dict(near_without_direct=1, missing_only=1, direct_only=358)
    assert result['regions']['front_right']['no_direct_deg'] == [-56]
    assert result['regions']['front_left']['behind'] == 'unknown'
    assert result['bearings']['-56']['candidate'] == 12
    assert result['bearings']['-56']['missing'] == 12
    assert not result['motion_authorized']
    json.dumps(result, allow_nan=False)


def test_one_frame_narrow_object_is_preserved_alongside_intermittent_returns():
    rows = [sweep(i, {123: None if i % 2 else .47, 124: .213 if i == 9 else 3.})
            for i in range(1, 21)]
    result = report(rows, details=True)
    assert result['raw_near'] == 1 and result['other_near_points'] == 1
    assert result['states']['intermittent'] == 2
    rear = result['regions']['rear_left']
    assert rear['other_near_deg'] == [124]
    assert rear['direct_frames']['123'] == 10 and rear['direct_frames']['124'] == 19
    assert 123 in rear['recurring_direct_deg'] and 124 in rear['recurring_direct_deg']
    assert result['bearings']['124']['other_near'] == 1
    assert result['bearings']['123']['closest_direct_m'] == .47
    assert not result['motion_authorized']


def test_single_observed_distant_return_is_not_recurrence():
    result = report([sweep(i, {56: .55 if i == 1 else None}) for i in range(1, 40)])
    left = result['regions']['front_left']
    assert left['direct_frames']['56'] == 1
    assert 56 not in left['recurring_direct_deg']
    assert left['behind'] == 'unknown'
    assert result['states']['intermittent'] == 1


def test_two_returns_in_same_degree_do_not_overwrite_each_other():
    # Grid shifted off integer bearings. Both beams round to 57 degrees.
    rows = [sweep(i, {56.75: .163, 57.25: .43}, start=-179.75, step=.5, count=720)
            for i in range(1, 10)]
    result = report(rows, details=True)
    cell = result['bearings']['57']
    assert cell['sampled'] == cell['mixed_depth'] == cell['direct'] == cell['candidate'] == 9
    assert cell['state'] == 'intermittent'
    assert result['regions']['front_left']['recurring_direct_deg'] == []


def test_invalid_maximum_and_subminimum_returns_never_count_as_far():
    row = sweep(1, {56: 0., 57: None, 58: math.inf, 59: 8., 60: .3, 61: math.nan})
    result = report([row])
    assert result['no_direct_deg'] == list(range(56, 62))
    row['range_min'] = .16
    row['ranges'][180+57] = .01
    assert report([row])['other_near_points'] == 2


def test_partial_sweep_does_not_support_recurrence_or_fill_absent_beams():
    rows = [sweep(i, {}, count=300) for i in range(1, 20)]
    result = report(rows)
    assert result['partial'] == len(rows)
    assert result['states']['unsampled'] == 60
    assert result['regions']['rear_left']['no_direct_deg'] == [120, 121, 122, 123, 124]
    assert not result['regions']['front_right']['recurring_direct_deg']


@pytest.mark.parametrize('rows', [
    [], [sweep(1, {}), sweep(1, {})], [sweep(2, {}), sweep(1, {})],
    [sweep(0, {})], [sweep(1, {0: True})], [dict(sweep(1, {}), frame_id='map')],
])
def test_reject_bad_evidence(rows):
    with pytest.raises(ValueError):
        report(rows)
