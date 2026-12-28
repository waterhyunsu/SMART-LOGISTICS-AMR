import json
import math

import pytest

from .progress_audit import ROUTE, audit


def failed_first(rows):
    return dict(state=dict(mode='SIM', route=ROUTE, status='FAILED', index=0, interruptions=[]),
                track=rows, plans=[(0, [], 0)], legs={})


def test_approach_then_reverse_heading_has_more_margin_without_changing_timeout():
    # A short approach followed by a parking turn in the opposite direction.
    rows = [(t, 32.1234 + .045*min(t, 9.6), 0., .04*min(t, 9.6) - .5*max(t-9.6, 0.),
             .045 if t < 9.6 else 0.) for t in (i/50 for i in range(601))]
    report = audit([failed_first(rows)])
    assert report['legs'] == report['partial_legs'] == 1
    assert report['irregular_intervals'] == 0
    assert report['radii_m']['0.5']['at_or_over_10s'] == 2
    assert report['radii_m']['0.4']['max_gap_s'] < 9.
    assert report['radii_m']['0.4']['at_or_over_10s'] == 0
    assert '32.1234' not in json.dumps(report)


@pytest.mark.parametrize('amplitude', [0., .01])
def test_stuck_or_oscillating_across_pi_is_not_progress(amplitude):
    rows = []
    for i in range(502):
        offset = amplitude * (-1)**((i+1)//2)
        rows.append((i/50, offset, 0., math.remainder(math.pi + offset, math.tau), 0.))
    for result in audit([failed_first(rows)])['radii_m'].values():
        assert result == dict(max_gap_s=10., at_or_over_10s=2)


def test_moving_after_initial_stall_does_not_erase_it():
    rows = [(i/50, max(i-550, 0)/1000, 0., 0., .05 if i > 550 else 0.) for i in range(600)]
    assert audit([failed_first(rows)])['radii_m']['0.4']['at_or_over_10s'] == 2


def test_both_phases_reset_between_goals_and_count_missing_samples():
    trace = failed_first([(i/50, 0., 0., 0., 0.) for i in range(1501) if i != 55])
    trace['state'].update(status='DONE', index=5)
    trace['plans'] = [(i, [], i*300) for i in range(5)]
    trace['legs'] = {name: dict(status=4, end_sample=(i+1)*300)
                     for i, name in enumerate(ROUTE[1:])}
    report = audit([trace, trace])
    assert (report['legs'], report['partial_legs'], report['irregular_intervals']) == (10, 0, 2)
    assert report['radii_m']['0.4']['max_gap_s'] == 5.98


@pytest.mark.parametrize('change', [dict(mode='REAL'), dict(interruptions=[{}]), dict(status='DONE')])
def test_rejects_mixed_sessions_and_unverified_completion(change):
    trace = failed_first([(i/50, 0., 0., 0., 0.) for i in range(10)])
    trace['state'].update(change)
    with pytest.raises(ValueError):
        audit([trace])


def test_invalid_clock_cannot_shorten_an_interval():
    with pytest.raises(ValueError, match='world trace'):
        audit([failed_first([(0., 0., 0., 0., 0.)]*10)])
