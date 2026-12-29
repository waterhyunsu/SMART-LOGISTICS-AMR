"""Synthetic turn and fault injection, without a motor driver."""
import math
from unittest.mock import Mock

import pytest

from experiments.imu_drift import ros_node
from experiments.imu_drift.test_ros_node import sample
from experiments.imu_drift.travel_bias import TravelBias
from experiments.imu_drift.yaw import correct_imu, heading


def pair(i, rate=.01162, motion=0., speed=0.):
    imu, wheels = sample((i % 25)*40_000_000)
    imu.header.stamp.sec += i // 25
    yaw = 3.08 + rate*i*.04 + motion
    imu.orientation.z, imu.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
    imu.angular_velocity.z = rate + speed
    wheels.position = [-motion, motion]
    wheels.velocity = [-speed, speed]
    return imu, wheels


@pytest.mark.parametrize('rate', [.01162, -.01162, 0.])
@pytest.mark.parametrize('speed', [.22, -.22, -.01162, 0.])
def test_real_turn_is_preserved_across_wrap_and_stops(rate, speed):
    state = TravelBias()
    for i in range(1150):
        t = min(900, max(i-100, 0))*.04
        imu, wheels = pair(i, rate, speed*t, speed if 100 < i <= 1000 else 0.)
        if not speed and t > 0:
            wheels.position, wheels.velocity = [t, t], [1., 1.]
        raw = heading(imu.orientation)
        out = correct_imu(state, imu, wheels)
        assert heading(imu.orientation) == raw
        assert out.angular_velocity == imu.angular_velocity and out.header == imu.header
        if i >= 100:
            expected = 3.08 + 4*rate + speed*t
            assert math.remainder(heading(out.orientation)-expected, math.tau) == pytest.approx(0.)
            assert state.rate == pytest.approx(rate)
            assert not state.still


@pytest.mark.parametrize('case', ['early', 'joint', 'late', 'jump', 'reverse', 'expired'])
def test_fault_latches_until_new_session(case):
    state = TravelBias()
    for i in range(101):
        if case == 'early' and i == 80:
            break
        correct_imu(state, *pair(i))
    imu, wheels = pair({'late': 105, 'reverse': 99, 'early': 80}.get(case, 101),
                       motion=.6 if case == 'jump' else 0., speed=.1 if case == 'early' else 0.)
    if case == 'joint':
        wheels.position[1] = math.nan
    if case == 'expired':
        state.epoch -= state.MAX_TRIAL_NS
    with pytest.raises(ValueError):
        correct_imu(state, imu, wheels)
    assert state.fault
    with pytest.raises(ValueError):
        correct_imu(state, *pair(102))


@pytest.mark.parametrize('name,guard', [('moveit_imu_corrector', True),
                                        ('moveit_travel_bias_trial', False)])
def test_probe_cannot_replace_drive_node(name, guard):
    node = Mock()
    node.get_name.return_value = name
    with pytest.raises(ValueError, match='travel trial'):
        ros_node.connect(node, fail_on_loss=guard, travel_probe=True)
    node.create_publisher.assert_not_called()
