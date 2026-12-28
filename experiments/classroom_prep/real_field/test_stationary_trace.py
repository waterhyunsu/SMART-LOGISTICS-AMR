import math

import pytest

from .stationary_trace import _unique, audit


def sample(yaw=0.):
    return dict(w=[0, 0, 0., 0.], i=0., c=yaw, o=[0., 0., 0., 0.])


def capture():
    return dict(rows={'1': sample(), '33000001': sample()},
                scans=[[], [[-56, 158], [122, 169], [122, 192]]])


def test_matching_echoes_never_grant_clearance():
    result = audit(capture())
    assert result['counts']['pairs'] == result['counts']['no_near_echo'] == 1
    assert result['near_returns'] == {'front_right': 1, 'unclassified': 1, 'rear_left': 1}
    assert not result['authorized'] and result['occluded_view'] == 'unknown'


def test_wrap_and_tick_motion_are_independent():
    data = capture()
    a, b = data['rows'].values()
    a['c'], b['c'] = math.pi - .001, -math.pi + .001
    b['w'][0] = 1
    b['o'][2:] = [math.pi / 4096, .002 / .033]
    counts = audit(data)['counts']
    assert counts['nonzero_linear'] == counts['nonzero_angular'] == 1
    assert counts['wheel_motion'] == counts['linear_mismatch'] == counts['angular_mismatch'] == 0
    b['o'][2:] = [0., 0.]
    counts = audit(data)['counts']
    assert counts['linear_mismatch'] == counts['angular_mismatch'] == 1


def test_partial_rows_break_pairs_and_gaps_are_reported():
    data = capture()
    data['rows'].update({'40000001': {'w': [4, 0, 0., 0.]},
                         '60000001': sample(), '120000001': sample()})
    result = audit(data)
    assert result['encoder_span'] == [4, 0]
    counts = result['counts']
    assert counts['pairs'] == counts['excluded_gaps'] == counts['incomplete'] == 1


@pytest.mark.parametrize('bad', [float('inf'), float('nan'), False, None, '0'])
def test_invalid_value_in_partial_row_is_not_hidden(bad):
    data = capture()
    data['rows']['50000001'] = dict(i=bad)
    with pytest.raises(ValueError):
        audit(data)


@pytest.mark.parametrize('point', [[0, 301], [181, 10], [1, 0], [True, 155], [1.5, 10]])
def test_invalid_near_point(point):
    data = capture()
    data['scans'] = [[point]]
    with pytest.raises(ValueError):
        audit(data)


def test_bad_time_and_missing_evidence():
    with pytest.raises(ValueError):
        _unique([('1', sample()), ('1', sample())])
    data = capture()
    data['rows']['10'] = sample()
    with pytest.raises(ValueError):
        audit(data)
    with pytest.raises(ValueError):
        audit(dict(rows={}, scans=[[]]))
