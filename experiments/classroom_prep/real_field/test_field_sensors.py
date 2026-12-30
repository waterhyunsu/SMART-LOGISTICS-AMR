"""Synthetic Jazzy samples. No node or device access."""
from dataclasses import FrozenInstanceError, replace
import math

import pytest

from experiments.imu_drift.yaw import WHEELS

from .field_replay import REQUIRED
from .field_sensors import LiveSensors
from .test_navigation import initial_observation


nav = pytest.importorskip('nav_msgs.msg')
sensor = pytest.importorskip('sensor_msgs.msg')

MS = 1_000_000
WALL = 1_800_000_000_000_000_000
MONO = 10_000_000_000
SOURCES = {topic: topic[1].encode() * 16 for topic in REQUIRED}


def messages(stamp_ns):
    """Five valid messages at one reporter stamp. Initial odometry is (0, 0, 0)."""
    result = {
        '/battery_state': sensor.BatteryState(voltage=11.5, present=True),
        '/scan': sensor.LaserScan(angle_min=-math.pi, angle_max=math.pi,
                                  angle_increment=math.tau/360, range_min=.16, range_max=6.,
                                  ranges=[2.] * 360),
        '/joint_states': sensor.JointState(name=list(WHEELS), position=[0., 0.], velocity=[0., 0.]),
        '/moveit/imu_corrected': sensor.Imu(),
        '/odom': nav.Odometry(child_frame_id='base_footprint'),
    }
    for msg, frame in zip(result.values(), ('', 'base_scan', 'base_link', 'imu_link', 'odom')):
        msg.header.frame_id = frame
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp_ns, 1_000_000_000)
    return result


def batch(inputs, seq=1, *, delta=0, skipped=(), data=None):
    for topic, msg in (data or messages(WALL + delta)).items():
        if topic not in skipped:
            assert inputs.observe(topic, msg, SOURCES[topic], seq, WALL + delta, MONO + delta)


def observation(**changes):
    return replace(initial_observation(10., 'v', (0., 0., 0.)), **changes)


def test_snapshot_preserves_original_times_and_does_not_consume_the_pair():
    inputs = LiveSensors(SOURCES)
    batch(inputs, skipped=['/joint_states', '/moveit/imu_corrected', '/odom'])
    batch(inputs, delta=50*MS, skipped=['/scan', '/battery_state'])
    now = WALL + 70*MS, MONO + 70*MS
    frame = inputs.snapshot(*now)
    assert (frame.stamp, frame.feedback_stamp) == (10., 10.05)
    assert frame.voltage == 11.5 and frame.stopped and frame.raw_near_hits == 0
    assert frame.odom_gid == SOURCES['/odom']
    with pytest.raises(FrozenInstanceError):
        frame.stopped = False
    assert inputs.paired_message() is not None
    assert inputs.snapshot(*now) == frame
    assert inputs.restrict(observation(stamp=10.07), *now) == observation(voltage=11.5)
    assert inputs.snapshot(*now) is None


@pytest.mark.parametrize('missing', sorted(REQUIRED))
def test_snapshot_requires_complete_sensor_inputs(missing):
    inputs = LiveSensors(SOURCES)
    batch(inputs, skipped=[missing])
    assert inputs.snapshot(WALL, MONO) is None


def test_snapshot_rejects_expired_or_failed_streams():
    inputs = LiveSensors(SOURCES)
    batch(inputs)
    assert inputs.snapshot(WALL + 179*MS, MONO + 179*MS) is not None
    assert inputs.snapshot(WALL + 180*MS, MONO + 180*MS) is None
    inputs = LiveSensors(SOURCES)
    batch(inputs)
    assert not inputs.observe('/scan', messages(WALL)['/scan'], b'', 2, WALL, MONO)
    assert inputs.snapshot(WALL, MONO) is None


def test_cdr_round_trip_and_partial_feedback_cannot_reuse_sequence():
    cdr = pytest.importorskip('rclpy.serialization')
    inputs = LiveSensors(SOURCES)
    assert inputs.odometry() is None
    batch(inputs)
    assert inputs.odometry() == (1, 10., (0., 0., 0.))
    inputs.restrict(observation(), WALL, MONO)
    data = messages(WALL + 50*MS)
    pose = data['/odom'].pose.pose
    pose.position.x, pose.position.y = .3, .1
    pose.orientation.z, pose.orientation.w = math.sin(.25), math.cos(.25)
    for topic in ('/odom', '/scan', '/joint_states', '/battery_state', '/moveit/imu_corrected'):
        msg = cdr.deserialize_message(cdr.serialize_message(data[topic]), type(data[topic]))
        assert inputs.observe(topic, msg, SOURCES[topic], 2, WALL + 80*MS, MONO + 80*MS)
        if topic != '/moveit/imu_corrected':
            assert inputs.odometry() is None
    seq, stamp, xy = inputs.odometry()
    assert (seq, stamp) == (2, 10.05) and xy == pytest.approx((.3, .1, .5))
    inputs.restrict(observation(), WALL + 80*MS, MONO + 80*MS)
    batch(inputs, 3, delta=100*MS, skipped=['/odom'])
    assert inputs.odometry() is None


def test_held_report_cannot_gain_authority_or_hide_invalid_upstream_evidence():
    sources = SOURCES.copy()
    inputs = LiveSensors(sources)
    sources.clear()
    assert not inputs.restrict(observation(), WALL, MONO).hw_ready
    batch(inputs)
    now = WALL + 20*MS, MONO + 20*MS
    confirmed = inputs.restrict(observation(stamp=10.02), *now)
    assert confirmed == observation(voltage=11.5)
    assert confirmed.valid(10.02, 'v')
    for kwargs in (dict(odom_gid=b''), dict(odom_gid=b'q'*16), dict(hw_ready=False),
                   dict(raw_near_hits=1), dict(raw_near_hits=-1), dict(voltage=13.1),
                   dict(voltage=11.1), dict(clearance=False)):
        assert not inputs.restrict(observation(**kwargs), *now).valid(10.02, 'v')
    assert not inputs.restrict(observation(stamp=10.18), WALL + 180*MS, MONO + 180*MS).hw_ready
    assert inputs.odometry() is None


def test_positive_near_returns_latch_even_if_a_clear_scan_arrives_first_at_owner():
    inputs = LiveSensors(SOURCES)
    data = messages(WALL)
    ranges = data['/scan'].ranges
    ranges[0], ranges[1], ranges[2], ranges[3] = .04, .30, .30001, math.inf
    batch(inputs, data=data)
    batch(inputs, 2, delta=50*MS, skipped=REQUIRED - {'/scan'})
    assert inputs.snapshot(WALL + 50*MS, MONO + 50*MS).raw_near_hits == 2
    evidence = inputs.restrict(observation(), WALL + 50*MS, MONO + 50*MS)
    assert evidence.raw_near_hits == 2 and not evidence.valid(10.05, 'v')


@pytest.mark.parametrize('topic,damage', [
    ('/scan', lambda m: setattr(m, 'angle_increment', .12)),
    ('/scan', lambda m: setattr(m, 'range_min', .35)),
    ('/scan', lambda m: setattr(m, 'ranges', [0.] * 360)),
    ('/scan', lambda m: setattr(m, 'intensities', [1.])),
    ('/scan', lambda m: setattr(m.header, 'frame_id', 'odom')),
    ('/battery_state', lambda m: setattr(m, 'present', False)),
    ('/battery_state', lambda m: setattr(m, 'voltage', 11.19)),
    ('/battery_state', lambda m: setattr(m, 'voltage', 13.1)),
    ('/battery_state', lambda m: setattr(m, 'voltage', math.nan)),
    ('/joint_states', lambda m: setattr(m, 'name', [WHEELS[0]]*2)),
    ('/joint_states', lambda m: setattr(m, 'velocity', [math.inf, 0.])),
    ('/moveit/imu_corrected', lambda m: setattr(m.orientation, 'w', .9)),
    ('/moveit/imu_corrected', lambda m: m.orientation_covariance.__setitem__(0, -1.)),
    ('/odom', lambda m: setattr(m.twist.twist.angular, 'z', math.nan)),
    ('/odom', lambda m: setattr(m, 'child_frame_id', 'base_link')),
    ('/odom', lambda m: setattr(m.header.stamp, 'nanosec', 10)),
])
def test_inconsistent_samples_are_sticky_faults(topic, damage):
    inputs = LiveSensors(SOURCES)
    data = messages(WALL)
    damage(data[topic])
    assert not inputs.observe(topic, data[topic], SOURCES[topic], 1, WALL, MONO)
    assert not inputs.observe(topic, messages(WALL)[topic], SOURCES[topic], 1, WALL, MONO)
    assert not inputs.restrict(observation(), WALL, MONO).hw_ready


@pytest.mark.parametrize('seq', [None, -1, 0, True, 1, 3, 2**63])
def test_publisher_counter_required_and_contiguous(seq):
    inputs = LiveSensors(SOURCES)
    batch(inputs)
    msg = messages(WALL+MS)['/odom']
    assert not inputs.observe('/odom', msg, SOURCES['/odom'], seq, WALL+MS, MONO+MS)
    assert inputs.odometry() is None


def test_provisioned_sources_and_types_required():
    for sources in ({}, dict(SOURCES, extra=b'p'*16),
                    dict(SOURCES, **{'/odom': bytes(16)})):
        with pytest.raises(ValueError):
            LiveSensors(sources)
    for topic, gid in [('/odom', b'q'*16), ('/scan', SOURCES['/scan']), ('/bad', None)]:
        assert not LiveSensors(SOURCES).observe(topic, messages(WALL)['/odom'], gid, 1, WALL, MONO)


@pytest.mark.parametrize('early,late', [
    ('/odom', '/joint_states'), ('/joint_states', '/odom'),
    ('/odom', '/moveit/imu_corrected'),
])
def test_ordered_pairing_one_in_flight_preserves_acquisition_and_stop_proof(early, late):
    inputs = LiveSensors(SOURCES)
    first, second = messages(WALL), messages(WALL + 50*MS)
    second['/odom'].pose.pose.position.x = .001
    batch(inputs, data=first, skipped=[late])
    assert not inputs.paired_ready() and inputs.paired_message() is None
    assert inputs.observe(early, second[early], SOURCES[early], 2, WALL + 51*MS, MONO + 51*MS)
    assert not inputs.paired_ready() and inputs.odometry() is None
    assert inputs.observe(late, first[late], SOURCES[late], 1, WALL + 70*MS, MONO + 70*MS)
    first['/odom'].pose.pose.position.x = 99.
    msg, gid = inputs.paired_message()
    assert gid == SOURCES['/odom'] and msg.pose.pose.position.x == 0.
    assert inputs.paired_ready() and inputs.paired_message() is None
    held = inputs.restrict(observation(stamp=10.07), WALL + 70*MS, MONO + 70*MS)
    assert held.stamp == 10. and held.stopped
    assert not inputs.paired_ready() and inputs.odometry() == (1, 10., (0., 0., 0.))
    batch(inputs, 2, delta=80*MS, skipped=[early], data=second)
    assert inputs.paired_ready() and inputs.paired_message()[0].pose.pose.position.x == .001
    assert inputs.odometry() == (2, 10.05, (.001, 0., 0.))


def test_skipping_a_complete_tuple_fails_even_if_the_next_stamp_is_fresh():
    inputs = LiveSensors(SOURCES)
    batch(inputs)
    batch(inputs, 2, delta=50*MS, skipped=['/odom'])
    assert not inputs.observe('/odom', messages(WALL + 50*MS)['/odom'], SOURCES['/odom'],
                              2, WALL + 50*MS, MONO + 50*MS)
    assert not inputs.paired_ready() and inputs.odometry() is None


def test_a_late_stationary_odometry_cannot_hide_motion_in_next_wheel_report():
    inputs = LiveSensors(SOURCES)
    batch(inputs, skipped=['/odom'])
    wheel = messages(WALL + 50*MS)['/joint_states']
    wheel.velocity[0] = .01
    assert inputs.observe('/joint_states', wheel, SOURCES['/joint_states'], 2,
                          WALL + 50*MS, MONO + 50*MS)
    assert inputs.observe('/odom', messages(WALL)['/odom'], SOURCES['/odom'], 1,
                          WALL + 60*MS, MONO + 60*MS)
    assert inputs.paired_ready()
    assert not inputs.snapshot(WALL + 60*MS, MONO + 60*MS).stopped
    assert not inputs.restrict(observation(), WALL + 60*MS, MONO + 60*MS).stopped


@pytest.mark.parametrize('source', ['wheel', 'odom', 'partial'])
def test_stop_evidence_veto_for_measured_motion_or_partial_group(source):
    inputs = LiveSensors(SOURCES)
    data = messages(WALL)
    if source == 'wheel':
        data['/joint_states'].velocity[1] = .0001
    elif source == 'odom':
        data['/odom'].twist.twist.linear.x = .001
    batch(inputs, data=data)
    if source == 'partial':
        inputs.restrict(observation(), WALL, MONO)
        batch(inputs, 2, delta=50*MS, skipped=['/odom'])
    frame = inputs.snapshot(WALL + 50*MS, MONO + 50*MS)
    if source == 'partial':
        assert frame is None
    else:
        assert not frame.stopped
    obs = inputs.restrict(observation(), WALL + 50*MS, MONO + 50*MS)
    assert obs.hw_ready and not obs.stopped and not obs.idle()


def test_unsupported_rmw_publication_sequence_cannot_seed_the_counter():
    inputs = LiveSensors(SOURCES)
    assert not inputs.observe('/odom', messages(WALL)['/odom'], SOURCES['/odom'],
                              2**64-1, WALL, MONO)


def test_shared_sensor_gid_cannot_identify_two_distinct_streams():
    with pytest.raises(ValueError):
        LiveSensors({**SOURCES, '/odom': SOURCES['/joint_states']})


def test_consume_only_incomplete_startup_without_inventing_telemetry():
    inputs = LiveSensors(SOURCES)
    batch(inputs, skipped=('/scan',))
    assert inputs.snapshot(WALL, MONO) is None
    inputs.consume_startup(WALL, MONO)
    assert not inputs.paired_ready()
    batch(inputs, seq=2, delta=40*MS)
    assert inputs.snapshot(WALL+40*MS, MONO+40*MS)
    with pytest.raises(ValueError):
        inputs.consume_startup(WALL+40*MS, MONO+40*MS)
    assert inputs.paired_ready()
    with pytest.raises(ValueError):
        inputs.consume_startup(WALL+250*MS, MONO+250*MS)
