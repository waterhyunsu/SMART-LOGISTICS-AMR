import math
import pytest

from experiments.imu_drift.parked_bias import ParkedBias


def step(p, i, rate=.01142, delta=0., x=0., v=0., gyro=None):
    angle = math.remainder(3.125+i*.04*rate+delta, math.tau)
    return p.update(1+i*40_000_000, angle, (x, 0.), (v, 0.),
                    (0., 0., rate if gyro is None else gyro), 9.81)


@pytest.mark.parametrize('rate', [.01142, -.01142, 0.])
def test_fit_uses_first_four_seconds_without_heading_jump(rate):
    p = ParkedBias()
    assert [step(p, i, rate) for i in range(101)] == [0.]*101
    offsets = [step(p, i, rate, delta=.0006) for i in range(101, 500)]
    assert p.rate == pytest.approx(rate)
    assert offsets[-1] == pytest.approx(-rate*399*.04)
    assert not p.still


@pytest.mark.parametrize('cause', ['gap', 'roll', 'velocity', 'mismatch', 'jump', 'timeout'])
def test_motion_and_faults_are_latched(cause):
    p = ParkedBias()
    with pytest.raises(ValueError):
        for i in range(801):
            step(p, i+(6 if i > 150 and cause == 'gap' else 0),
                 x=i*.00001 if cause == 'roll' else 0.,
                 v=.001 if cause == 'velocity' else 0.,
                 gyro=0. if cause == 'mismatch' else None,
                 delta=.05 if cause == 'jump' and i > 120 else 0.)
    assert p.fault
    with pytest.raises(ValueError):
        step(p, 1)
