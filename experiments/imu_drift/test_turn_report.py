"""Offline tests for paired, settled yaw measurements in degrees."""
import pytest

from experiments.imu_drift.turn_report import turn_report


def sample(raw=0., corrected=0., odom=0., wall=0.):
    return dict(raw=raw, corrected=corrected, odom=odom, wall=wall)


def test_wrap_both_ways_and_independent_zero_points():
    report = turn_report([
        sample(178, 177, -10, 179),
        sample(-175, -177, -4, -175),
        sample(180, 177, -10, 179),
    ])
    first, second = report['turns']
    assert first['delta_deg'] == sample(7, 6, 6, 6)
    assert second['delta_deg'] == sample(-5, -6, -6, -6)
    assert first['error_deg'] == dict(raw=1, corrected=0, odom=0)
    assert first['cumulative_error_deg']['raw'] == 1
    assert second['cumulative_error_deg']['raw'] == 2
    assert report['mae_deg'] == dict(raw=1, corrected=0, odom=0)
    assert report['final_error_deg'] == dict(raw=2, corrected=0, odom=0)


def test_final_residual_can_hide_cancelled_errors():
    report = turn_report([sample(), sample(4, 5, 5, 5), sample()])
    assert report['turns'][0]['error_deg']['raw'] == -1
    assert report['final_error_deg']['raw'] == 0
    assert report['max_abs_cumulative_error_deg']['raw'] == 1
    assert report['mae_deg']['raw'] == 1


@pytest.mark.parametrize('rows', [
    [], [sample()], [sample(), {}], [sample(), None], [sample(raw=True), sample()],
    [sample(odom='3'), sample()], [sample(wall=float('nan')), sample()],
    [sample(), sample(corrected=float('inf'))], [sample(), sample(wall=-180)],
])
def test_reject_insufficient_invalid_or_ambiguous_samples(rows):
    with pytest.raises(ValueError):
        turn_report(rows)
