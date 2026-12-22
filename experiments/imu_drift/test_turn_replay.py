"""Synthetic guarded turns, no ROS or recorded poses."""
from math import radians, remainder

import pytest

from experiments.imu_drift.replay_audit import replay
from experiments.imu_drift.test_replay_audit import capture


def guarded():
    run = capture()
    run['segments'] = [[1.95, 2.15, [0., 0.]], [2.95, 3.15, [0., 0.]]]
    run['snapshots'] = [dict(raw=angle, corrected=angle, odom=angle, wall=wall)
                        for angle, wall in [(0., 0.), (3., 2.9), (0., .2)]]
    data = run['data']
    for i, row in enumerate(data['wheel']):
        row[0] = row[1]*1e-9
        w = 1 if 2 <= row[0] < 2.15 else -1 if 3 <= row[0] < 3.15 else 0
        row[4:] = [-w, w]
    for name in ('imu', 'odom', 'tf', 'corrected'):
        for row in data[name]:
            t = row[1]
            angle = sum(w[5] for w in data['wheel'] if w[1] <= t)
            origin = 179. if name in ('imu', 'corrected') else 0.
            row[2] = radians(remainder(origin + angle, 360))
    return run


def report(run):
    return replay(run, driver_start=True, turns=True)['turn_report']


def test_motion_is_separate_from_settled_wall_and_wraps():
    run = guarded()
    result = report(run)
    assert [v['delta_deg']['raw'] for v in result['moving']] == pytest.approx([3., -3.])
    assert result['settled']['final_error_deg']['odom'] == pytest.approx(-.2)
    assert result['moving_total_deg']['odom'] == pytest.approx(0.)
    assert result['stationary_total_deg'] is None
    assert result['moving_error_deg'] is None


@pytest.mark.parametrize('defect', ['no_snapshot', 'missing', 'reordered', 'overlap',
                                    'bad_time', 'incomplete', 'split', 'unassigned'])
def test_invalid_motion_never_produces_partial_result(defect):
    run = guarded()
    wheels = run['data']['wheel']
    if defect == 'no_snapshot':
        run['snapshots'].pop()
    if defect == 'missing':
        run['segments'][0] = [1.1, 1.5, []]
    if defect == 'reordered':
        wheels[23][0] = wheels[22][0]
    if defect == 'overlap':
        run['segments'][1][0] = 2.05
    if defect == 'bad_time':
        run['segments'][0][0] = float('nan')
    if defect == 'incomplete':
        for row in wheels[41:]:
            row[4:] = [1., -1.]
    if defect == 'split':
        wheels[22][4:] = [0., 0.]
    if defect == 'unassigned':
        wheels[-1][-1] = .01
    with pytest.raises(ValueError):
        report(run)
