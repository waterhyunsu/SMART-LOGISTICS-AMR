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
