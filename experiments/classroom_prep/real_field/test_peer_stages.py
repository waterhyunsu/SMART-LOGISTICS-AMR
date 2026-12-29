"""Paired, host-only clock path tests. No live transport."""
import json
import sys
from copy import deepcopy

import pytest

from . import peer_clock, peer_stages
from .clock_restart import review
from .test_clock_restart import trial
from .test_peer_clock import MS, probe


def test_capture_request_after_echo_uses_pc_send_and_pi_callback():
    events = []
    data = (123, 42, 10*MS, 9*MS)
    info = {}

    def publish(payload):
        events.append(payload)
        info.update(source_timestamp=11*MS, received_timestamp=14*MS)

    stage = peer_clock._echo_request(data, 16*MS, 12*MS, info, publish, lambda **kw: kw)
    assert len(events) == 1 and events[0]['data'][:6] == [*data, 16*MS, 12*MS]
    assert len(events[0]['data']) == 8
    assert stage == dict(seq=42, prepare_ms=1., dds_ms=3., callback_ms=2.)


def test_both_directions_join_by_sequence_and_keep_sign_and_full_verdict():
    clock, sensors, echo = trial()
    clock['rows'][0] = probe(1, delta=3, forward=20)
    echo['request_stages'] = [dict(seq=n, prepare_ms=.1, dds_ms=d, callback_ms=.2)
                              for n, d in ((2, .7), (1, 22.7))]
    clock['reply_stages'] = [dict(seq=1, prepare_ms=.1, dds_ms=-2.3, callback_ms=.2)]
    inputs = (clock, sensors, echo)
    prior = deepcopy(inputs)
    result = peer_stages.analyze(*inputs)
    assert inputs == prior
    assert result['review'] == review(*inputs)
    assert 'future_at_pc' in result['review']['issues']
    assert result['peak_request_stages']['dds_ms'] == 22.7
    assert result['peak_reply_stages']['dds_ms'] == -2.3
    assert result['stage_counts'] == {'request': 2, 'reply': 1}
    windows = result['pc_receipt_windows']
    assert [v['count'] for v in windows.values()] == [2, 6, 2]
    assert windows['before']['future_at_pc'] == 1
    assert windows['during']['future_at_pc'] == 0
    assert not result['motion_authorized']


def test_old_echo_missing_dds_stays_unknown_and_peak_includes_timeout():
    clock, sensors, echo = trial()
    clock['rows'][-1] = probe(10, forward=190)
    result = peer_stages.analyze(clock, sensors, echo)
    assert result['peak_exchange']['seq'] == 10
    assert result['peak_request_stages'] is result['peak_reply_stages'] is None
    assert result['pc_receipt_windows']['after']['age_ge_150ms_at_pi'] == 1
    assert result['review']['clock_faults']['excluded_from_bounds'] == 1


@pytest.mark.parametrize('fault', ['wrong_session', 'incomplete', 'wrong_boot', 'duplicate',
                                    'wrong_sum', 'invalid', 'bad_sequence', 'missing', 'mixed'])
def test_never_assign_foreign_or_ambiguous_stage(fault):
    clock, sensors, echo = trial()
    stages = echo['request_stages'] = [dict(seq=1, prepare_ms=.1, dds_ms=.7, callback_ms=.2)]
    if fault == 'wrong_session':
        echo['session'] += 1
    elif fault == 'incomplete':
        echo['complete'] = False
    elif fault == 'wrong_boot':
        sensors['boot_id'] = 'other'
    elif fault == 'duplicate':
        stages.append(stages[0])
    elif fault == 'wrong_sum':
        stages[0]['dds_ms'] = 22.
    elif fault == 'invalid':
        stages[0]['dds_ms'] = float('nan')
    elif fault == 'bad_sequence':
        stages[0]['seq'] = True
    elif fault == 'missing':
        del stages[0]['dds_ms']
    elif fault == 'mixed':
        echo['unmatched'] = 1
    result = peer_stages.analyze(clock, sensors, echo)
    assert result['peak_request_stages'] is None
    assert not result['motion_authorized']
    json.dumps(result, allow_nan=False)


def test_cli_omits_private_metadata_and_reflects_raw_failures(tmp_path, monkeypatch, capsys):
    records = trial()
    records[-1]['selected_after'] = False
    paths = [tmp_path/str(i) for i in range(3)]
    for path, item in zip(paths, records):
        path.write_text(json.dumps(item))
    monkeypatch.setattr(sys, 'argv', ['prog', *map(str, paths)])
    with pytest.raises(SystemExit) as exc:
        peer_stages.main()
    assert exc.value.code == 1
    out = capsys.readouterr().out
    assert 'pc_reference_unconfirmed' in out
    assert 'pc-boot' not in out and '192.168' not in out
