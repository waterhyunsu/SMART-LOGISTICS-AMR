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


# Durations in ms from test_leg_worker.test_virtual_out_and_back_75cm.
# Commands last 50 ms each, independently of the 40 ms sensor clock.
_START = (8*50, 0., 0.)
_FORWARD = (500*50, .03, 0.)
_TURN = (628*50, 0., .10)
_RELEASE = (6*50, 0., 0.)
_OUT = (_START, _FORWARD, _RELEASE)
_BACK = (_START, _TURN, _FORWARD, _TURN, _RELEASE)


def _run_schedule(state, phases):
    """One 4 s fit, then continuous 25 Hz IMU and wheel data through release."""
    bias = .01162
    duration = sum(ms for ms, _, _ in phases)
    # Include the first sample at or after the end of the last command.
    for t in range(-4000, duration + 40, 40):
        distance = rotation = linear = angular = 0.
        remaining = t
        for ms, v, w in phases:
            elapsed = min(ms, max(0, remaining)) / 1000
            distance += v * elapsed
            rotation += w * elapsed
            if 0 <= remaining < ms:
                linear, angular = v, w
            remaining -= ms
        # Synthetic Waffle Pi wheel angles and velocities in radians and rad/s.
        positions = tuple((distance + side*.1435*rotation)/.033 for side in (-1, 1))
        velocities = tuple((linear + side*.1435*angular)/.033 for side in (-1, 1))
        yaw = math.remainder(3.08 + bias*t/1000 + rotation, math.tau)
        correction = state.update((5000+t)*1_000_000, yaw, positions, velocities,
                                  (0., 0., bias + angular), 9.81)
        if t >= 0:
            assert state.epoch == 5_000_000_000
            assert math.remainder(yaw + correction - 3.08 - rotation,
                                  math.tau) == pytest.approx(0.)
    return t, distance, rotation


@pytest.mark.parametrize("leg,final_ms,turn", [(_OUT, 25_720, 0.), (_BACK, 88_520, 6.28)])
def test_75cm_leg_with_independent_fresh_fit(leg, final_ms, turn):
    state = TravelBias()
    assert _run_schedule(state, leg) == pytest.approx((final_ms, .75, turn))
    assert not state.fault


@pytest.mark.parametrize("prefix", [_OUT, ((1600, 0., 0.),), ((90_000, 0., 0.),)],
                         ids=["one-fit-round-trip", "delayed-return", "stale-before-start"])
def test_75cm_return_rejects_expired_fit_even_with_continuous_samples(prefix):
    state = TravelBias()
    with pytest.raises(ValueError, match="travel trial expired"):
        _run_schedule(state, prefix + _BACK)
    assert state.previous[0] - state.epoch == 89_960_000_000
    assert state.fault == "travel trial expired"


@pytest.mark.parametrize('delay_ms', [0, 1600, 30000, 33000])
def test_turn_at_each_stop_uses_separate_fits(delay_ms):
    # Each leg ends with a half-turn. The additional hold is charged after
    # the fit. It does not renew either the IMU fit or the driver's grant.
    for _ in range(2):
        state = TravelBias()
        phases = ((delay_ms, 0., 0.), _START, _FORWARD, _TURN, _RELEASE)
        if delay_ms == 33000:
            with pytest.raises(ValueError, match='travel trial expired'):
                _run_schedule(state, phases)
        else:
            assert _run_schedule(state, phases) == pytest.approx((57120+delay_ms, .75, 3.14))
