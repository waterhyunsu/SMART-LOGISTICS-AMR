"""Only complete F75/HOME results can contribute to a publishable table."""
import json

import pytest

from . import near_summary


def trial():
    leg = dict(mode='SIM', status=4, stop='result', follow_path_states=[4, 6],
               goal_error_m=.0412, yaw_error_rad=.0123, sim_motion_s=14.5,
               writes=364, timing=dict(max_update_gap_ms=68.1, max_clock_gap_ms=16.45))
    return dict(mode='SIM', F75=dict(leg), HOME=dict(leg, goal_error_m=.0534, stop='zero'),
                shutdown_nonzero_rejected=0)


def test_summary_keeps_independent_world_errors_and_only_public_metrics(tmp_path):
    record = trial()
    record['private_coordinates'] = [123.456, -328.25]
    file = tmp_path/'private-record.out'
    file.write_text(json.dumps(record))
    text = near_summary.table([file])
    assert '| 1 | F75 | 4.12 | 0.0123 | 68.100 | 16.450 | 25.03 |' in text
    assert '| 1 | HOME | 5.34 |' in text
    assert 'private' not in text and '123.456' not in text and str(tmp_path) not in text
    with pytest.raises(ValueError):
        near_summary.table([file, file])


@pytest.mark.parametrize('bad', [
    dict(mode='REAL'), dict(status=6), dict(follow_path_states=[4, 2]), dict(stop='command'),
    dict(writes=True), dict(sim_motion_s=0), dict(timing={}), dict(goal_error_m=-.1),
    dict(yaw_error_rad=float('nan')), dict(yaw_error_rad=.101), dict(goal_error_m=.081)])
def test_bad_second_leg_cannot_be_dropped_or_used_as_zero(tmp_path, bad):
    data = trial()
    file = tmp_path/'result.out'
    data['HOME'].update(bad)
    file.write_text(json.dumps(data))
    with pytest.raises(ValueError):
        near_summary.table([file])


@pytest.mark.parametrize('payload', ['Traceback: private-path', '{}', '{"mode":"SIM","F75":{}}'])
def test_incomplete_result_stops_the_batch_without_printing_input(tmp_path, capsys, payload):
    first, second = tmp_path/'first', tmp_path/'private'
    first.write_text(json.dumps(trial()))
    second.write_text(payload)
    with pytest.raises(SystemExit) as error:
        near_summary.main([str(first), str(second)])
    assert error.value.code != 0
    captured = capsys.readouterr()
    assert not captured.out and 'private' not in captured.err and '2회' in captured.err


@pytest.mark.parametrize('count', [None, -1, False])
def test_shutdown_evidence_must_be_a_count(tmp_path, count):
    data = trial()
    data['shutdown_nonzero_rejected'] = count
    file = tmp_path/'result.out'
    file.write_text(json.dumps(data))
    with pytest.raises(ValueError):
        near_summary.table([file])
