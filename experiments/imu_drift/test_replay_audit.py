"""Synthetic, read-only capture tests. No ROS graph or field fixture required."""
from math import radians

import pytest

from experiments.imu_drift import replay_audit
from experiments.imu_drift.test_audit import series


def capture():
    rows = series()
    records = {}
    for key, stream in rows.items():
        records[key] = [[0., t, *([value, 0., 9.81] if key in ('imu', 'corrected') else value)]
                        for t, value in stream.items()]
    # Driver starts at zero, then adopts the second corrected sample as reference.
    for key in ('odom', 'tf'):
        for row in records[key]:
            row[2:] = [0., 0., 0.]
    records['corrected'][0][2] -= radians(.02)
    for key in ('imu', 'wheel'):
        row = records[key][0].copy()
        row[1] -= 500_000_000
        records[key].insert(0, row)
    return {'data': records}


def test_driver_initialization_is_only_separated_by_explicit_request():
    data = capture()
    with pytest.raises(ValueError, match='same interval'):
        replay_audit.replay(data)
    result = replay_audit.replay(data, driver_start=True)
    assert result['status'] == 'correction_observed'
    assert result['recorded_samples']['wheel'] == 82
    assert result['recorded_samples']['odom'] == 81
    assert result['samples'] == 80
    assert result['startup_tracking_error_deg'] == pytest.approx(.02)
    assert result['max_tracking_error_deg'] == pytest.approx(0.)
    assert result['publisher_check'] == 'offline_unverified'


@pytest.mark.parametrize('defect', ['short', 'nonfinite', 'duplicate', 'reordered',
                                    'lost_first', 'lost_middle', 'lost_last', 'bad_origin'])
def test_bad_capture_cannot_disappear_in_common_timestamp_intersection(defect):
    data = capture()
    wheels = data['data']['wheel']
    if defect == 'short':
        del wheels[12][-2:]
    if defect == 'nonfinite':
        wheels[12][-1] = float('nan')
    if defect == 'duplicate':
        wheels.insert(22, wheels[22])
    if defect == 'reordered':
        wheels[22], wheels[23] = wheels[23], wheels[22]
    if defect.startswith('lost_'):
        del data['data']['tf'][{'lost_first': 0, 'lost_middle': 30, 'lost_last': -1}[defect]]
    if defect == 'bad_origin':
        data['data']['tf'][0][3] = 1.
    with pytest.raises(ValueError):
        replay_audit.replay(data, driver_start=True)
