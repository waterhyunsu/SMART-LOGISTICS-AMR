"""The clock comparison must reject bad evidence and never revise a raw verdict."""
from copy import deepcopy

import pytest

from .clock_validation import evaluate
from .test_peer_clock import probe


def trace(*rows):
    return dict(kind='clock', complete=True, unmatched=0, sent=len(rows), rows=list(rows))


def test_raw_future_is_preserved():
    data = trace(*(probe(i, delta=3) for i in range(1, 86)))
    before = deepcopy(data)
    result = evaluate(data)
    assert data == before and result['raw_faults']['future_at_pc'] == 85
    assert result['compared'] == 5 and result['outside'] == 0
    assert result['minimum_margin_ms'] == 1 and not result['motion_authorized']


def test_probe_after_shift_not_used_in_own_prediction():
    data = trace(probe(1), probe(2), probe(3), probe(4, delta=3), probe(5, delta=3))
    result = evaluate(data, 3)
    assert result['compared'] == result['outside'] == result['unavailable'] == 1
    assert result['minimum_margin_ms'] == -2


def test_pending_reply_unavailable_at_send():
    data = trace(probe(1), probe(2), probe(3, reverse=54), probe(4, reverse=12))
    result = evaluate(data, 3)
    assert result['warmup'] == 4 and result['minimum_margin_ms'] is None


@pytest.mark.parametrize('bad', [dict(unmatched=1), dict(complete=False),
                                 dict(sent=5), dict(kind='sensors')])
def test_missing_or_partial(bad):
    data = trace(*(probe(i) for i in range(1, 5)))
    data.update(bad)
    with pytest.raises(ValueError):
        evaluate(data, 3)


@pytest.mark.parametrize('last', [probe(4, pi_step=5), probe(4, reverse=200), probe(3)])
def test_clock_jump_or_bad_reply(last):
    with pytest.raises(ValueError):
        evaluate(trace(probe(1), probe(2), probe(3), last), 3)


def test_previous_clock_bounds_distinguish_midpoint_and_possible_sensor_failures():
    clock = trace(*(probe(i, delta=3) for i in range(1, 5)))
    # The latest reply is simultaneous and must not count. Three earlier
    # replies bracket the offset at 2..4 ms. Raw ages are -3 ms and 176 ms.
    _, _, _, _, wall, _, mono, _, _ = clock['rows'][-1]
    sensors = dict(kind='sensors', complete=True, synthetic_transport_only=True, rows=[
        ('/scan', wall+3_000_000, wall, mono, None, None),
        ('/odom', wall-176_000_000, wall, mono, None, None)])
    before = deepcopy(sensors)
    result = evaluate(clock, 3, sensors=sensors)
    assert sensors == before and not result['motion_authorized']
    a = result['sensor_estimates']
    assert a['synthetic_transport_only'] and a['raw_faults'] == {'future': 1}
    assert a['compared'] == 2 and a['unavailable'] == 0
    assert a['midpoint_future'] == a['midpoint_expired'] == 0
    assert a['possible_future'] == a['possible_expired'] == 1
    assert a['minimum_lower_ms'] == -1 and a['minimum_midpoint_ms'] == 0
    assert a['maximum_midpoint_ms'] == 179


@pytest.mark.parametrize('delta,wall_step', [(0, 0), (180_000_000, 0), (1, 5_000_000)])
def test_no_sensor_estimate_for_pending_stale_or_unrelated_clock(delta, wall_step):
    clock = trace(*(probe(i) for i in range(1, 4)))
    _, _, _, _, wall, _, mono, _, _ = clock['rows'][-1]
    sensors = dict(kind='sensors', complete=True, rows=[
        ('/scan', wall, wall+delta+wall_step, mono+delta, None, None)])
    result = evaluate(clock, 3, sensors=sensors)['sensor_estimates']
    assert result['unavailable'] == 1 and not result['compared']
    assert result['minimum_lower_ms'] is None
