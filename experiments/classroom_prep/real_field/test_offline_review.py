"""No session aggregation can certify a physical stop."""
import json

import pytest

from . import offline_review
from .test_clock_restart import trial

PARKED = ('streams=6 groups=20 scans=30 post_only=0 other=0 boundary_points=0 unknown_points=0 '
          'peak_ms=45 min_cv=1210 lock_reports=760/760 inhibited_reports=0 blocked=0 authorized=false')


def test_missing_is_not_success():
    result = offline_review.summarize()
    assert result['motion_authorized'] is False
    assert set(result['missing']) == {'board', 'timing', 'view', 'trip'}
    assert result['requires_field_test']


@pytest.mark.parametrize('original, replacement, reason', [
    ('760/760', '759/760', 'lock_report'),
    ('inhibited_reports=0', 'inhibited_reports=30', 'inhibited'),
    ('blocked=0', 'blocked=1', 'blocked'),
    ('authorized=false', 'authorized=true', 'invalid_record'),
    ('streams=6', 'streams=6 streams=6', 'invalid_record'),
    ('peak_ms=45', 'peak_ms=100', 'sample_gap'),
    ('min_cv=1210', 'min_cv=1119', 'voltage'),
])
def test_board_veto(original, replacement, reason):
    result = offline_review.summarize(board=PARKED.replace(original, replacement))
    assert reason in result['findings']['board']
    assert not result['motion_authorized']


def test_summary_preserves_negative_evidence_and_hides_values():
    traces = trial()
    traces[2]['selected_after'] = False
    view = dict(real_evidence=False, motion_authorized=False,
                second_parallax={'consistent': False}, raw_near=[1], second_raw_near=0,
                forward={'second_unresolved_deg': [45]}, reverse={'second_unresolved_deg': []})
    trip = dict(motion_authorized=False, issues=['timing'], source='OFFLINE_REPLAY',
                alternatives={'face_home': {k: {'within_nominal_limits': k == 'out'}
                                            for k in ('out', 'back')}})
    result = offline_review.summarize(board='private-location\n'+PARKED, timing=traces,
                                      view=view, trip=trip)
    assert not result['missing'] and not result['motion_authorized']
    assert not result['findings']['board']
    assert 'pc_reference_unconfirmed' in result['findings']['timing']
    assert set(result['findings']['trip']) == {'timing', 'back_budget', 'replay'}
    assert set(result['findings']['view']) == {'near', 'parallax', 'forward_shadow'}
    assert 'private-location' not in json.dumps(result) and '192.168.' not in json.dumps(result)


def test_no_cross_session_release(tmp_path, capsys):
    log = tmp_path / 'inspect.log'
    log.write_text(PARKED + '\n' + PARKED)
    offline_review.main(['--board', str(log)])
    result = json.loads(capsys.readouterr().out)
    assert result['findings']['board'] == ['invalid_record']
    assert not result['motion_authorized']


@pytest.mark.parametrize('bad', [None, True, False, -1, 0., '0'])
def test_invalid_near_counts(bad):
    view = dict(real_evidence=False, motion_authorized=False, raw_near=[bad],
                second_parallax=None, second_raw_near=None, forward={'second_unresolved_deg': []},
                reverse={'second_unresolved_deg': []})
    assert offline_review.summarize(view=view)['findings']['view'] == ['invalid_record']


def test_no_torque_is_not_a_stop():
    result = offline_review.summarize(
        board='torque off; independent stop input unavailable; authorized=false')
    assert result['findings']['board'] == ['torque_off', 'inhibited']
    assert not result['motion_authorized']
