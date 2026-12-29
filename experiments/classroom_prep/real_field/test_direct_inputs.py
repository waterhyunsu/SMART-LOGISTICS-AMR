"""Synthetic owner samples and Jazzy CDR messages only."""
from dataclasses import replace
import math
from types import SimpleNamespace

import pytest

from .test_field_inputs import GID, STEADY, WALL, geometry, stamped, wire
from .test_navigation import initial_observation
from .test_stop_policy import reviewed


def location(tf=False, age=50):
    if tf:
        msg = stamped(geometry.TransformStamped(child_frame_id='base_footprint'), age)
        p, q = msg.transform.translation, msg.transform.rotation
    else:
        msg = stamped(geometry.PoseWithCovarianceStamped(), age)
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        msg.pose.covariance[0] = .001
    p.x, p.y = 1., 2.
    q.z, q.w = math.sin(.3), math.cos(.3)
    return wire(msg)


@pytest.fixture
def frame(monkeypatch, reviewed):
    from . import direct_inputs
    monkeypatch.setattr(direct_inputs, 'time', SimpleNamespace(
        monotonic_ns=lambda: STEADY, time_ns=lambda: WALL))
    observation = replace(initial_observation(9.99, 'v', None),
                          brake_verified=None, comm_loss_verified=None)
    drive, evidence = reviewed

    def build(obs=observation, **changes):
        args = dict(drive=drive, evidence=evidence, pose=location(), pose_gid=GID,
                    expected_pose_gid=GID, velocity=(0., 0.))
        return direct_inputs.direct_observation(obs, **{**args, **changes})

    return observation, build


@pytest.mark.parametrize('tf', [False, True])
def test_use_actual_location_but_keep_oldest_stamp_and_field_verdicts(frame, tf):
    raw, build = frame
    msg = location(tf)
    obs = build(pose=msg)
    assert obs.pose == pytest.approx((1., 2., .6))
    assert obs.stamp == 9.95 and obs.valid(10., 'v') and obs.idle()
    assert obs.brake_verified is None and obs.comm_loss_verified is None
    assert obs.odom_gid == raw.odom_gid and not obs.valid(10.13, 'v')
    assert build(replace(raw, stamp=9.9)).stamp == 9.9
    assert not build(replace(raw, stopped=False)).idle()
    assert not build(velocity=(0., .1)).idle()
    assert not build(velocity=(-.03, 0.)).idle()


def test_no_record_or_changed_drive_retains_stop_blockers(frame, reviewed):
    _, build = frame
    drive, _ = reviewed
    obs = build(evidence=None)
    assert obs.stop_blockers() == ('brake_unverified', 'comm_loss_unverified')
    assert not obs.valid(10., 'v')
    assert build(drive=replace(drive, host_sha256='5'*64)).stop_blockers() == (
        'drive_mismatch',)


@pytest.mark.parametrize('field', [
    'supervised', 'hw_ready', 'navigation_ready', 'continuous_ready', 'localized',
    'clock_ok', 'clearance', 'logistics_idle', 'brake_verified', 'comm_loss_verified',
])
def test_no_new_positive_decision_from_pose_or_zero_speed(frame, field):
    raw, build = frame
    assert not build(replace(raw, **{field: False})).valid(10., 'v')


@pytest.mark.parametrize('change, reason', [
    ({'drive': None}, 'drive'), ({'pose': None}, 'pose'),
    ({'velocity': None}, 'velocity'), ({'velocity': (0., math.nan)}, 'velocity'),
    ({'velocity': (False, 0.)}, 'velocity'), ({'velocity': (0.,)}, 'velocity'),
    ({'pose_gid': b'x'*16}, 'publisher'), ({'expected_pose_gid': None}, 'publisher'),
    ({'pose_gid': b'o'*16, 'expected_pose_gid': b'o'*16}, 'publisher'),
])
def test_missing_or_untrusted_input(frame, change, reason):
    with pytest.raises(ValueError, match=reason):
        frame[1](**change)


@pytest.mark.parametrize('change, reason', [
    ({'stopped': None}, 'stopped'), ({'supervised': 1}, 'supervised'),
    ({'clock_ok': None}, 'clock_ok'), ({'stamp': 10.1}, 'stamp'),
    ({'stamp': 9.82}, 'stamp'), ({'odom_gid': b''}, 'odom_gid'),
    ({'voltage': None}, 'voltage'), ({'raw_near_hits': None}, 'raw_near_hits'),
    ({'revision': ''}, 'revision'),
])
def test_missing_field_input_is_diagnosed_before_merging(frame, change, reason):
    raw, build = frame
    with pytest.raises(ValueError, match=reason):
        build(replace(raw, **change))


@pytest.mark.parametrize('tf', [True, False])
def test_bad_frame_expired_pose_or_invalid_geometry(frame, tf):
    _, build = frame
    for age in (-1, 180):
        with pytest.raises(ValueError, match='future or expired'):
            build(pose=location(tf, age))
    msg = location(tf)
    msg.header.frame_id = 'odom'
    with pytest.raises(ValueError, match='map frame'):
        build(pose=msg)
    msg = location(tf)
    if tf:
        msg.child_frame_id = 'base_scan'
    else:
        msg.pose.covariance[35] = -1.
    with pytest.raises(ValueError):
        build(pose=msg)
    msg = location(tf)
    q = msg.transform.rotation if tf else msg.pose.pose.orientation
    q.w = 0.
    with pytest.raises(ValueError, match='planar'):
        build(pose=msg)


def wheel_pose(age=10, x=1., y=0., yaw=0.):
    from nav_msgs.msg import Odometry
    msg = stamped(Odometry(child_frame_id='base_footprint'), age)
    msg.header.frame_id = 'odom'
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    p.x, p.y = x, y
    q.z, q.w = math.sin(yaw/2), math.cos(yaw/2)
    return wire(msg)


def map_to_odom(age=50):
    tf = location(True, age)
    tf.child_frame_id = 'odom'
    return tf


def test_compose_original_tf_and_matched_odometry_without_renewal(frame):
    from .direct_inputs import LocalizedFrame
    raw, build = frame
    tf, current = map_to_odom(), wheel_pose(yaw=math.pi)
    current.twist.twist.linear.x = .02
    sample = LocalizedFrame(tf, current, raw.odom_gid)
    obs = build(pose=sample, velocity=(.02, 0.))
    assert obs.pose == pytest.approx((1.+math.cos(.6), 2.+math.sin(.6), .6-math.pi))
    assert obs.stamp == 9.95 and not obs.stopped
    assert tf.header == map_to_odom().header and current.header == wheel_pose().header
    with pytest.raises(ValueError, match='velocity'):
        build(pose=sample)


@pytest.mark.parametrize('fault', ['tf_future', 'tf_expired', 'odom_future', 'odom_expired',
                                   'pose_gid', 'odom_gid', 'frame', 'child', 'roll',
                                   'covariance', 'tf_child', 'after_odom'])
def test_invalid_composition_is_rejected(frame, fault):
    from .direct_inputs import LocalizedFrame
    raw, build = frame
    tf = map_to_odom(dict(tf_future=-1, tf_expired=180, after_odom=5).get(fault, 50))
    msg = wheel_pose(dict(odom_future=-1, odom_expired=180).get(fault, 10))
    if fault == 'frame':
        msg.header.frame_id = 'map'
    if fault == 'child':
        msg.child_frame_id = 'base_link'
    if fault == 'tf_child':
        tf.child_frame_id = 'base_footprint'
    if fault == 'roll':
        msg.pose.pose.orientation.x = .001
    if fault == 'covariance':
        msg.twist.covariance[35] = -1.
    sample = LocalizedFrame(tf, msg, b'z'*16 if fault == 'odom_gid' else raw.odom_gid)
    with pytest.raises(ValueError):
        build(pose=sample, pose_gid=b'z'*16 if fault == 'pose_gid' else GID)


def test_amcl_anchor_applies_relative_odometry_at_original_scan_time(frame):
    from .direct_inputs import LocalizedFrame
    raw, build = frame
    gid = raw.odom_gid
    current = wheel_pose(y=2., yaw=math.pi)
    anchor = wheel_pose(50, y=1., yaw=math.pi/2)
    obs = build(pose=LocalizedFrame(location(), current, gid, ((anchor, gid),)))
    assert obs.pose == pytest.approx((1.+math.cos(.6), 2.+math.sin(.6), .6+math.pi/2))
    assert obs.stamp == 9.95
    same = build(pose=LocalizedFrame(location(), anchor, gid))
    assert same.pose == pytest.approx((1., 2., .6))


def test_bracket_preserves_oldest_time_and_turns_across_pi(frame):
    from .direct_inputs import LocalizedFrame
    raw, build = frame
    gid = raw.odom_gid
    earlier = wheel_pose(80, x=2., yaw=math.pi-.1)
    later = wheel_pose(20, x=1., yaw=-math.pi+.1)
    current = wheel_pose(x=.5, yaw=-math.pi+.2)
    sample = LocalizedFrame(location(), current, gid, ((earlier, gid), (later, gid)))
    obs = build(pose=sample)
    assert obs.pose == pytest.approx((1.+math.cos(.6), 2.+math.sin(.6), .8))
    assert obs.stamp == 9.92


def test_no_extrapolation_or_cross_publisher_amcl_anchor(frame):
    from .direct_inputs import LocalizedFrame
    raw, build = frame
    gid = raw.odom_gid
    first, last = (wheel_pose(80), gid), (wheel_pose(20), gid)
    for anchors in ((), (first,), (last, first), (last, last),
                    ((wheel_pose(180), gid), last), (first, (wheel_pose(5), gid)),
                    ((wheel_pose(50), b'q'*16),), (first, (wheel_pose(20), b'q'*16))):
        with pytest.raises(ValueError):
            build(pose=LocalizedFrame(location(), wheel_pose(), gid, anchors))


def test_owner_does_not_replace_a_conflicting_live_drive_or_record(frame, reviewed):
    raw, build = frame
    drive, evidence = reviewed
    assert build(raw.with_stop_evidence(drive, evidence)).valid(10., 'v')
    for other in (
        replace(raw, drive=replace(drive, motor_config_sha256='9'*64)),
        replace(raw, stop_evidence=replace(evidence, board_loss_report=None)),
    ):
        with pytest.raises(ValueError, match='conflicting'):
            build(other)
