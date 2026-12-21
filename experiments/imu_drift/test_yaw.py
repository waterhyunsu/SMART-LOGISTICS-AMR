"""ROS-free stationary yaw tests. All values are synthetic, in SI units."""
from copy import deepcopy
from math import cos, inf, nan, pi, remainder, sin
from types import SimpleNamespace as NS

import pytest

from experiments.imu_drift.yaw import StationaryYaw, correct_imu, heading, stamp_ns

DT = 50_000_000
TICK = 2 * pi / 4096


def pair(i, yaw=0., roll=0.):
    sec, ns = divmod((i + 1) * DT, 1_000_000_000)
    stamp = NS(sec=sec, nanosec=ns)
    c, s = cos(yaw / 2), sin(yaw / 2)
    r, t = cos(roll / 2), sin(roll / 2)
    imu = NS(header=NS(frame_id='imu_link', stamp=stamp),
             orientation=NS(x=c*t, y=s*t, z=s*r, w=c*r),
             angular_velocity=NS(x=.001, y=-.002, z=.004),
             linear_acceleration=NS(x=0., y=0., z=9.81),
             orientation_covariance=[0.] * 9,
             linear_acceleration_covariance=[0.] * 9,
             angular_velocity_covariance=[0.] * 9)
    wheel = NS(header=NS(frame_id='base_link', stamp=deepcopy(stamp)),
               name=['wheel_right_joint', 'wheel_left_joint'],
               position=[0., 0.], velocity=[0., 0.])
    return imu, wheel


def sample(state, i, yaw=0., pos=(0., 0.), vel=(0., 0.), z=0., accel=9.81):
    return state.update((i + 1) * DT, yaw, pos, vel, (0., 0., z), accel)


@pytest.mark.parametrize('sign', [-1, 1])
def test_both_drift_signs_hold_after_two_seconds_across_wrap(sign):
    state = StationaryYaw()
    held = []
    for i in range(101):
        a = remainder(sign * (pi - .0021 + i * .00003), 2*pi)
        offset = sample(state, i, a, z=sign * .004)
        if i < 40:
            assert not state.still and offset == 0.
        else:
            assert state.still
            held.append(remainder(a + offset, 2*pi))
    assert held == pytest.approx([held[0]] * len(held), abs=1e-10)
    assert offset == pytest.approx(-sign * 61 * .00003)


def test_tick_noise_is_tolerated_but_slow_accumulated_roll_exits_hold():
    state = StationaryYaw()
    for i in range(50):
        sample(state, i, pos=((i % 3) * TICK, 0.))
    assert state.still
    sample(state, 50, pos=(3*TICK, 0.))
    assert not state.still


def test_slow_rolling_cannot_hide_inside_a_sliding_window():
    state = StationaryYaw()
    # One tick every 1.25 s. No 2 s window spans more than two ticks.
    for i in range(76):
        p = (i // 25) * TICK
        sample(state, i, pos=(-p, p), yaw=.00001 * i)
    assert not state.still
    value = state.offset
    for i in range(76, 116):
        assert sample(state, i, pos=(-p, p), yaw=.00001 * i) == value
    sample(state, 116, pos=(-p, p), yaw=.00116)
    assert state.still


def test_continuous_slow_turn_does_not_repeatedly_relock():
    state = StationaryYaw()
    for i in range(2401):
        p = round(i * .05 * .00145 / TICK) * TICK
        sample(state, i, pos=(-p, p), yaw=2*.033/.287*p)
        if i >= 100:
            assert not state.still


@pytest.mark.parametrize('field,index,value', [
    ('orientation_covariance', 8, inf), ('angular_velocity_covariance', 0, nan),
    ('linear_acceleration_covariance', 4, -1.0),
])
def test_invalid_covariance_does_not_enter_output(field, index, value):
    imu, joint = pair(0)
    getattr(imu, field)[index] = value
    with pytest.raises(ValueError):
        correct_imu(StationaryYaw(), imu, joint)


@pytest.mark.parametrize('motion', [
    {'vel': (0., -.001)}, {'vel': (.002, 0.)}, {'z': -.009},
    {'accel': 8.5}, {'accel': 12.}])
def test_motion_preserves_offset_then_restarts_full_dwell(motion):
    state = StationaryYaw()
    for i in range(50):
        old = sample(state, i, yaw=.00003*i)
    assert state.still and old != 0.
    assert sample(state, 50, yaw=.00150, **motion) == old
    assert not state.still
    for i in range(51, 91):
        assert sample(state, i, yaw=.00003*i) == old
        assert not state.still
    assert sample(state, 91, yaw=.00273) != old
    assert state.still


def test_slow_continuous_turn_from_start_is_not_drift():
    state = StationaryYaw()
    for i in range(140):
        assert sample(state, i, yaw=i*.00015, z=.003) == 0.
        assert not state.still


def test_tilt_header_and_raw_data_survive_world_yaw_correction():
    state = StationaryYaw()
    for i in range(60):
        correct_imu(state, *pair(i, .8 + i*.00003, roll=.16))
    imu, joint = pair(60, .8018, roll=.16)
    original = deepcopy((imu, joint))
    out = correct_imu(state, imu, joint)
    assert state.still and out.angular_velocity.z == 0.
    assert out.angular_velocity.x == imu.angular_velocity.x
    assert out.angular_velocity.y == imu.angular_velocity.y
    assert out.linear_acceleration == imu.linear_acceleration
    assert out.header == imu.header and out.header is not imu.header
    assert (imu, joint) == original
    assert heading(out.orientation) == pytest.approx(.80117)
    expected, _ = pair(60, .80117, roll=.16)
    assert vars(out.orientation) == pytest.approx(vars(expected.orientation))
    imu, joint = pair(61, .8068, roll=.16)
    joint.velocity = [.45, -.45]
    moving = correct_imu(state, imu, joint)
    assert not state.still
    assert moving.angular_velocity == imu.angular_velocity
    assert heading(moving.orientation) - heading(out.orientation) == pytest.approx(.005)


@pytest.mark.parametrize('xyz_w', [(0., 0., 0., 0.), (nan, 0., 0., 1.),
                                   (0., 0., 0., 1.02), (0., 0., inf, 0.)])
def test_invalid_quaternion_is_rejected(xyz_w):
    imu, joint = pair(0)
    imu.orientation = NS(**dict(zip('xyzw', xyz_w)))
    with pytest.raises(ValueError):
        correct_imu(StationaryYaw(), imu, joint)


@pytest.mark.parametrize('sec,ns', [(-1, 0), (0, -1), (0, 10**9),
                                   (nan, 5), (1.5, 0), (True, 1)])
def test_invalid_stamp(sec, ns):
    imu, _ = pair(0)
    imu.header.stamp = NS(sec=sec, nanosec=ns)
    with pytest.raises(ValueError):
        stamp_ns(imu)


@pytest.mark.parametrize('i', [-1, 0, 1])
def test_zero_duplicate_or_backward_time(i):
    state = StationaryYaw()
    sample(state, 1)
    with pytest.raises(ValueError):
        sample(state, i)


@pytest.mark.parametrize('i,yaw', [(46, .0), (41, .5)])
def test_gap_or_heading_jump_latches_fault_until_new_epoch(i, yaw):
    state = StationaryYaw()
    for j in range(41):
        sample(state, j)
    assert state.still
    with pytest.raises(ValueError):
        sample(state, i, yaw)
    assert state.fault and not state.still
    with pytest.raises(ValueError):
        sample(state, 41)
    assert sample(StationaryYaw(), i, yaw) == 0.


@pytest.mark.parametrize('bad', ['stamp', 'frame', 'names', 'velocity', 'covariance'])
def test_invalid_pair_cannot_advance_history(bad):
    imu, joint = pair(0)
    if bad == 'stamp':
        joint.header.stamp.nanosec += 1
    elif bad == 'frame':
        imu.header.frame_id = 'other_imu'
    elif bad == 'names':
        joint.name[0] = joint.name[1]
    elif bad == 'velocity':
        joint.velocity[1] = nan
    else:
        imu.orientation_covariance[0] = -1.
    state = StationaryYaw()
    with pytest.raises(ValueError):
        correct_imu(state, imu, joint)
    assert sample(state, 0) == 0.
