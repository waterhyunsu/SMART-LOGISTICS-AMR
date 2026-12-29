"""Held-out aggregate diagnostics; no ROS, filter, or actuator."""
from copy import deepcopy
import json
from math import radians

import pytest

from .residual_history import BASELINES_1229, classify, review_three
from .stationary_posts import report


def row(a, mm, n=1):
    return dict(bearing_deg=a, range_mm=mm, count=n)


def test_later_sessions_add_recurrence_not_clearance():
    result = review_three()
    assert result['retrospective'] and result['sessions'] == 10
    assert [len(p['supported_by']) for p in result['points']] == [6, 3, 5]
    assert all(result['session'] not in p['supported_by'] for p in result['points'])
    assert result['counts']['recurring_unverified'] == 3
    assert not result['motion_authorized']


def test_held_out_points_count_sessions_not_beams():
    # Reconstruct only these three bins on a synthetic sweep.
    distances = [2.]*360
    distances[122:125] = [.180, .185, .213]
    summary = report([dict(angle_min=0., angle_increment=radians(1),
                           range_min=.16, range_max=8., ranges=distances)])
    original = deepcopy((summary, BASELINES_1229))
    result = classify('after_model_251', summary['unmatched'])
    assert result['sessions'] == 6
    assert [len(p['supported_by']) for p in result['points']] == [4, 1, 4]
    assert result['points'][1]['supported_by'] == ['peer_244']
    assert result['counts'] == dict(recurring_unverified=2, single_prior_unverified=1,
                                     unsupported=0)
    assert not result['motion_authorized'] and summary['raw_near'] == 3
    assert original == (summary, BASELINES_1229)
    json.dumps(result, allow_nan=False)


def test_prior_neighbour_cannot_vote_via_another_neighbour():
    data = {'first': [row(123, 186, 99), row(122, 185)], 'earlier': [row(123, 187)]}
    result = classify('held_out', [row(123, 185, 4), row(124, 180)], prior=data)
    assert result['counts'] == dict(recurring_unverified=0, single_prior_unverified=4,
                                     unsupported=1)
    assert result['points'][0]['supported_by'] == ['first']
    assert not result['points'][1]['supported_by']


def test_missing_reference_keeps_unknowns():
    result = classify('held_out', [row(123, 185)], prior={})
    assert result['counts']['unsupported'] == 1
    assert not result['motion_authorized']
    assert not classify('held_out', [])['points']


def test_rejects_reused_names_rows_and_post_candidates():
    rows = [row(123, 185)]
    with pytest.raises(ValueError):
        classify('peer_244', rows)
    with pytest.raises(ValueError):
        classify('new', rows, prior={'old': rows})
    with pytest.raises(ValueError):
        classify('new', [row(124, 185)], prior={'a': rows, 'b': rows})
    with pytest.raises(ValueError):
        classify('new', rows+rows)
    with pytest.raises(ValueError):
        classify('new', [row(123, 194)], prior={})
