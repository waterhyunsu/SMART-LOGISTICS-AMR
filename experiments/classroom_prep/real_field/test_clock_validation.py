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


def test_held_probe_expires_from_send_even_when_receipt_is_recent():
    # The third reply arrived 100 ms ago but its request left 181 ms ago.
    replies = [probe(n, reverse=79) for n in range(1, 4)]
    t, mono = replies[-1][4], replies[-1][6]
    sensors = dict(kind='sensors', complete=True, rows=[
        ('/scan', t+100_000_000, t+100_000_000, mono+100_000_000, None, None)])
    result = evaluate(trace(*replies), 3, sensors=sensors)
    assert result['sensor_estimates']['unavailable'] == 1


def test_slew_uses_only_prior_clock_replies_and_never_steps():
    data = trace(*(probe(i, delta=2) for i in range(1, 65)))
    before = deepcopy(data)
    result = evaluate(data, 3)
    model = result['bounded_slew']
    assert data == before and not result['motion_authorized']
    assert model['warmup'] == 3 and model['compared'] == 61
    assert model['to_pc']['raw_future'] == 61
    # At 500 ppm it takes 2 seconds to make up the missing 1 ms.
    # At exactly 2 s the unknown send instant still costs one RTT reserve.
    assert model['to_pc']['possible_future'] == 41
    assert model['to_pi']['possible_future'] == 0
    assert model['to_pc']['minimum_ms'] == pytest.approx(-1.0015)


def test_clock_slew_keeps_both_directions_and_expiry_visible():
    # Begin with positive Pi skew. A faster route then has too little
    # forward slack to tolerate the previous estimate, even at 500 ppm.
    data = trace(*(probe(i, delta=1) for i in range(1, 25)), probe(25, delta=-1))
    model = evaluate(data, 3)['bounded_slew']
    assert model['to_pi']['raw_future'] == 0
    assert model['to_pi']['possible_future'] == 1
    assert model['to_pc']['possible_future'] > 0
    high = trace(*(probe(i, delta=-1) for i in range(1, 25)),
                 probe(25, delta=0, forward=149, reverse=1))
    model = evaluate(high, 3)['bounded_slew']
    assert model['to_pi']['raw_expired'] == 0
    assert model['to_pi']['possible_expired'] == 0
    high['rows'][-1] = probe(25, delta=1, forward=149, reverse=1)
    assert evaluate(high, 3)['bounded_slew']['to_pi']['possible_expired'] == 1


def test_clock_slew_sensor_delays_and_missing_evidence():
    data = trace(*(probe(i, delta=2) for i in range(1, 65)))
    t, mono = data['rows'][-1][4], data['rows'][-1][6]
    sensors = dict(kind='sensors', complete=True, synthetic_transport_only=True, rows=[
        ('/scan', t+1_000_000, t, mono, None, None),
        ('/odom', t, t+1_000_000_000, mono+1_000_000_000, None, None)])
    result = evaluate(data, 3, sensors=sensors)
    est = result['sensor_estimates']['bounded_slew']
    assert est['compared'] == est['unavailable'] == 1
    assert est['raw_future'] == 1 and est['possible_future'] == 0
    assert est['minimum_ms'] == pytest.approx(.4115)


def test_slew_never_steps_after_loss_of_clock_evidence():
    rows = [probe(n) for n in range(1, 6)]
    rows.extend((n, *probe(n+4)[1:]) for n in range(6, 45))
    result = evaluate(trace(*rows), 3)
    assert result['held_expired'] == 1 and 'probe expired' in result['raw_issues']
    assert result['bounded_slew']['compared'] == 2
    assert result['bounded_slew']['unavailable'] == 39


def test_wall_deadline_applies_even_if_monotonic_age_is_just_below_it():
    replies = [probe(n) for n in range(1, 4)]
    t, mono = replies[-1][4], replies[-1][6]
    sensors = dict(kind='sensors', complete=True, rows=[
        ('/scan', t+177_000_000, t+177_000_000, mono+176_000_000, None, None)])
    result = evaluate(trace(*replies), 3, sensors=sensors)
    assert result['sensor_estimates']['unavailable'] == 1
