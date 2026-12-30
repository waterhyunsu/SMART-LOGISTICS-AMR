"""Artificial target controls. No hardware or stored site data."""
from math import radians
from types import SimpleNamespace

import pytest

from .supports import Support
from .target_compare import target_contrast


def window(start, value):
    def frame(n):
        stamp = SimpleNamespace(sec=n // 10, nanosec=(n % 10) * 100000000)
        return SimpleNamespace(header=SimpleNamespace(frame_id='base_scan', stamp=stamp),
                               angle_min=radians(-180), angle_increment=radians(1.5),
                               scan_time=.1, time_increment=0.,
                               ranges=[2.] * 120 + [value] + [2.] * 119,
                               range_min=.16, range_max=8.)
    return [frame(n) for n in range(start, start + 5)]


def compare(*windows, **kwargs):
    return target_contrast(*windows, bearing_deg=360., distance_m=.17,
                           tolerance_m=.002, **kwargs)


def test_target_on_and_off_or_hidden_by_proposed_post():
    data = window(10, 2.), window(20, .17), window(30, 2.)
    result = compare(*data)
    assert result.status == 'observed_change' and result.during.near == 5
    assert not result.motion_authorized
    conflict = compare(*data, supports=[Support(.173, 0., .006)])
    assert conflict.status == 'mask_conflict' and conflict.during.masked == 5
    assert data[1][0].ranges[120] == .17


@pytest.mark.parametrize('value,status', [(.17, 'baseline_overlap'),
                                          (0., 'inconclusive'), (.12, 'inconclusive'),
                                          (.161, 'inconclusive'), (float('nan'), 'inconclusive')])
def test_persistent_missing_and_closer_echoes(value, status):
    r = compare(window(10, value), window(20, .17), window(30, 2.))
    assert r.status == status and not r.motion_authorized
    assert r.before.near == (5 if 0 < value <= .30 else 0)


def test_flank_does_not_prove_centre_observation():
    middle = window(20, 2.)
    for frame in middle:
        frame.ranges[121] = .17
    assert compare(window(10, 2.), middle, window(30, 2.)).status == 'inconclusive'


def test_timing_and_geometry_checks():
    before, during, after = window(10, 2.), window(20, .17), window(30, 2.)
    with pytest.raises(ValueError):
        compare(before, during, before)
    with pytest.raises(ValueError):
        compare(before, during[:4], after)
    for frame in during:
        frame.ranges.pop()
        frame.ranges.pop()
        frame.ranges.pop()
        frame.ranges.pop()
    assert compare(before, during, after).status == 'inconclusive'
    during[1].header.frame_id = 'other'
    with pytest.raises(ValueError):
        compare(before, during, after)


def test_unknown_coverage_at_partial_sweep_edge_is_not_an_observation():
    data = window(10, 2.), window(20, .17), window(30, 2.)
    for frame in data[1]:
        frame.angle_min = 0.
        frame.ranges = [.17] + [2.] * 237  # 357° sweep, only one side sampled
    result = compare(*data)
    assert result.during.matched == 5 and result.status == 'inconclusive'


def test_closer_echo_with_target_ray_retains_both_counts():
    data = window(10, 2.), window(20, .17), window(30, 2.)
    middle = data[1][0]
    middle.angle_min += radians(.75)
    middle.ranges[119] = .164  # valid foreground echo in the same +/-1° band
    result = compare(*data)
    assert result.status == 'inconclusive'
    assert result.during.closer == 1 and result.during.matched == 5


def test_nan_scan_stamp_cannot_hide_time_reversal():
    data = window(10, 2.), window(20, .17), window(30, 2.)
    data[1][1].header.stamp.sec = float('nan')
    with pytest.raises(ValueError):
        compare(*data)


def odometry():
    def sample(n):
        def xyz():
            return SimpleNamespace(x=0., y=0., z=0.)

        pose = SimpleNamespace(position=xyz(), orientation=SimpleNamespace(
            x=0., y=0., z=0., w=1. if n % 2 else -1.))
        stamp = SimpleNamespace(sec=n // 10, nanosec=(n % 10) * 100000000)
        return SimpleNamespace(
            header=SimpleNamespace(frame_id='odom', stamp=stamp), child_frame_id='base_footprint',
            pose=SimpleNamespace(pose=pose),
            twist=SimpleNamespace(twist=SimpleNamespace(linear=xyz(), angular=xyz())))
    return [sample(n) for n in range(10, 36)]


def stationary(evidence, data=None):
    from .target_compare import stationary_target_contrast
    if data is None:
        data = window(10, 2.), window(20, .17), window(30, 2.)
    return stationary_target_contrast(*data, odometry=iter(evidence), bearing_deg=0.,
                                      distance_m=.17, tolerance_m=.002)


def test_full_stationary_trial_accepts_equivalent_quaternion_signs():
    result = stationary(odometry())
    assert result.status == 'observed_change' and not result.motion_authorized


@pytest.mark.parametrize('failure', ['start', 'end', 'gap', 'duplicate', 'changed_frame',
                                     'position', 'rotation', 'speed', 'nan', 'bad_quaternion'])
def test_invalid_odom_or_movement_even_between_windows_is_rejected(failure):
    evidence = odometry()
    sample = evidence[7]  # 1.7 s, after baseline, before target
    if failure == 'start':
        evidence.pop(0)
    elif failure == 'end':
        evidence.pop()
    elif failure == 'gap':
        evidence.pop(7)
    elif failure == 'duplicate':
        evidence.insert(7, sample)
    elif failure == 'changed_frame':
        sample.child_frame_id = 'base_link'
    elif failure == 'position':
        sample.pose.pose.position.x = .003
    elif failure == 'rotation':
        sample.pose.pose.orientation.z = .01
        sample.pose.pose.orientation.w = (1 - .01**2)**.5
    elif failure == 'speed':
        sample.twist.twist.linear.x = .03
    elif failure == 'nan':
        sample.twist.twist.angular.z = float('nan')
    else:
        sample.pose.pose.orientation.w = 0.
    with pytest.raises(ValueError):
        stationary(evidence)


def test_scan_end_must_be_covered_and_windows_must_not_overlap():
    data = window(10, 2.), window(20, .17), window(30, 2.)
    data[2][-1].scan_time = float('nan')
    with pytest.raises(ValueError):
        stationary(odometry(), data)
    data[2][-1].scan_time = .1
    data[2][-1].time_increment = .001
    with pytest.raises(ValueError):
        stationary(odometry(), data)
    data[2][-1].time_increment = 0.
    data[1][-1].scan_time = .7
    with pytest.raises(ValueError):
        stationary(odometry(), data)


@pytest.mark.parametrize('depth', [8., 10.446])
def test_ld08_overrange_controls_cannot_establish_observed_change(depth):
    data = window(10, depth), window(20, .17), window(30, 2.)
    for w in data:
        for frame in w:
            frame.range_min, frame.range_max = 0., 100.
    result = compare(*data)
    assert result.before.unknown == 5 and result.before.farther == 0
    assert result.status == 'inconclusive' and result.during.near == 5
    with pytest.raises(ValueError):
        target_contrast(*data, bearing_deg=0., distance_m=.16, tolerance_m=.001)
