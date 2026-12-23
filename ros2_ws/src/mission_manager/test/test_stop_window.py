"""Offline post-cancel evidence using Jazzy messages, with no ROS context."""

import math

from nav_msgs.msg import Odometry
import pytest

from mission_manager.stop_window import StopWindow


def clocks(ms):
    return 1_000_000_000 + ms * 1_000_000, 10.0 + ms / 1000


def odom(ms, *, x=0., yaw=0.):
    msg = Odometry()
    stamp = msg.header.stamp
    stamp.sec, stamp.nanosec = divmod(clocks(ms)[0], 1_000_000_000)
    msg.header.frame_id = 'odom'
    msg.child_frame_id = 'base_footprint'
    pose = msg.pose.pose
    pose.position.x = x
    pose.orientation.z = math.sin(yaw / 2)
    pose.orientation.w = math.cos(yaw / 2)
    return msg


@pytest.mark.parametrize('gap_ns', [None, True, 0, -1, 180e6, 250_000_001])
def test_freshness_limit_can_only_be_tightened(gap_ns):
    with pytest.raises(ValueError):
        StopWindow(max_gap_ns=gap_ns)


@pytest.fixture
def window():
    evidence = StopWindow()
    evidence.begin('g', *clocks(0))
    return evidence


def feed(window, times):
    for ms in times:
        window.add(odom(ms), *clocks(ms))


def test_requires_new_contiguous_evidence_for_each_begin(window):
    feed(window, [100])
    assert not window.confirmed('g', *clocks(100))
    feed(window, range(200, 2100, 100))
    assert not window.confirmed('g', *clocks(2000))
    feed(window, [2100])
    assert not window.confirmed('other', *clocks(2100))
    assert window.confirmed('g', *clocks(2100))
    window.begin('g', *clocks(2100))
    assert not window.confirmed('g', *clocks(2100))
    window.add(odom(2100), *clocks(2110))  # queued at the exact cutoff
    feed(window, range(2200, 4200, 100))
    assert not window.confirmed('g', *clocks(4100))
    feed(window, [4200])
    assert window.confirmed('g', *clocks(4200))


def test_ignores_unarmed_and_blank_goal(window):
    unarmed = StopWindow()
    feed(unarmed, range(100, 2200, 100))
    assert not unarmed.confirmed('g', *clocks(2100))
    window.begin('', *clocks(0))
    feed(window, range(100, 2200, 100))
    assert not window.confirmed('', *clocks(2100))


def test_two_seconds_alone_cannot_fill_a_sparse_window(window):
    feed(window, range(100, 2200, 250))  # nine samples across two seconds
    assert not window.confirmed('g', *clocks(2100))
    feed(window, [2200])
    assert window.confirmed('g', *clocks(2200))


def test_replayed_burst_cannot_substitute_for_elapsed_time(window):
    for ms in range(100, 2200, 100):
        window.add(odom(ms), clocks(ms)[0], 10. + ms / 10000)
    assert not window.confirmed('g', clocks(2100)[0], 10.21)


@pytest.mark.parametrize('ros_ms,steady_ms', [(2351, 2100), (2100, 2351)])
def test_confirmation_expires_on_either_clock(window, ros_ms, steady_ms):
    feed(window, range(100, 2200, 100))
    assert window.confirmed('g', *clocks(2100))
    assert not window.confirmed('g', clocks(ros_ms)[0], clocks(steady_ms)[1])


def test_delayed_sample_cannot_revive_an_expired_window(window):
    feed(window, range(100, 2200, 100))
    assert not window.confirmed('g', clocks(2351)[0], clocks(2250)[1])
    window.add(odom(2300), clocks(2400)[0], clocks(2300)[1])
    assert not window.confirmed('g', clocks(2400)[0], clocks(2300)[1])


@pytest.mark.parametrize('ros_ms,steady_ms', [(2099, 2100), (2100, 2099)])
def test_clock_regression_requires_another_begin(window, ros_ms, steady_ms):
    feed(window, range(100, 2200, 100))
    assert not window.confirmed('g', clocks(ros_ms)[0], clocks(steady_ms)[1])
    feed(window, range(2200, 4300, 100))
    assert not window.confirmed('g', *clocks(4200))
    window.begin('g', *clocks(4200))
    feed(window, range(4300, 6400, 100))
    assert window.confirmed('g', *clocks(6300))


@pytest.mark.parametrize('stamp_ms,ros_ms,steady_ms', [
    (2100, 2200, 2200),  # duplicate source stamp
    (2090, 2200, 2200),  # out of order
    (2200, 2200, 2100),  # duplicate receipt
    (2201, 2200, 2200),  # future
    (2200, 2451, 2200),  # stale at receipt
    (2351, 2351, 2200),  # source gap
    (2200, 2200, 2351),  # receipt gap
])
def test_bad_sample_timing_discards_evidence(window, stamp_ms, ros_ms, steady_ms):
    feed(window, range(100, 2200, 100))
    now = clocks(ros_ms)[0], clocks(steady_ms)[1]
    window.add(odom(stamp_ms), *now)
    assert not window.confirmed('g', *now)


@pytest.mark.parametrize('path,value', [
    ('header.frame_id', 'map'),
    ('child_frame_id', 'base_link'),
    ('header.stamp.nanosec', 1_000_000_000),
    ('pose.pose.position.x', math.nan),
    ('pose.pose.position.z', math.inf),
    ('pose.pose.orientation.w', 0.),
    ('pose.pose.orientation.z', .5),
    ('pose.pose.orientation.x', math.nan),
    ('twist.twist.linear.x', -.01),
    ('twist.twist.linear.y', math.nan),
    ('twist.twist.linear.z', .02),
    ('twist.twist.angular.x', math.inf),
    ('twist.twist.angular.z', -.01),
])
def test_bad_data_or_motion_requires_full_new_interval(window, path, value):
    feed(window, range(100, 2100, 100))
    msg = odom(2100)
    obj = msg
    *fields, name = path.split('.')
    for field in fields:
        obj = getattr(obj, field)
    setattr(obj, name, value)
    window.add(msg, *clocks(2100))
    feed(window, range(2200, 4200, 100))
    assert not window.confirmed('g', *clocks(4100))
    feed(window, [4200])
    assert window.confirmed('g', *clocks(4200))


@pytest.mark.parametrize('x,yaw', [(.011, 0.), (0., math.radians(.6))])
def test_backtracking_with_zero_twist_still_counts_as_motion(window, x, yaw):
    feed(window, range(100, 1100, 100))
    window.add(odom(1100, x=x, yaw=yaw), *clocks(1100))
    feed(window, range(1200, 2200, 100))
    assert not window.confirmed('g', *clocks(2100))


def test_rejects_one_degree_turn_at_the_rotation_limit(window):
    feed(window, range(100, 2100, 100))
    window.add(odom(2100, yaw=math.radians(1)), *clocks(2100))
    assert not window.confirmed('g', *clocks(2100))


def test_quaternion_sign_does_not_change_orientation(window):
    for ms in range(100, 2200, 100):
        yaw = math.pi if ms % 200 else -math.pi
        window.add(odom(ms, yaw=yaw), *clocks(ms))
    assert window.confirmed('g', *clocks(2100))
