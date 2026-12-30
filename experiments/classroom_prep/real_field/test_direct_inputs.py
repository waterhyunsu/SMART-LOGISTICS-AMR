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


@pytest.fixture
def supervision(frame):
    from .field_sensors import SensorSnapshot
    from .nav2_transport import TransportSnapshot

    raw, _ = frame
    fields = dict(stamp=9.97, revision='v', hw_ready=True, clearance=True, localized=True,
                  navigation_ready=True, continuous_ready=True, supervised=True,
                  logistics_idle=True, clock_ok=True, no_active_goal=True, no_pending_dispatch=True)
    sensors = SensorSnapshot(9.84, 9.99, 11.5, 0, True, raw.odom_gid)
    dispatch = TransportSnapshot(None, b's'*16, 'idle', False, False)
    return ('a'*32, wheel_pose(), raw.odom_gid), fields, sensors, dispatch


def test_direct_reader_preserves_ages_and_distinguishes_reservation_from_send(supervision):
    from .direct_inputs import direct_frame_reader
    from .direct_owner import _supervision

    context, fields, sensors, dispatch = supervision
    read = direct_frame_reader(lambda ctx: (fields, None))
    obs, plan = _supervision(read, context, sensors, dispatch)
    assert plan is None and obs.goal_id is None and obs.pose is None and obs.idle()
    assert obs.stamp == fields['stamp'] and obs.odom_gid == sensors.odom_gid
    assert obs.voltage == sensors.voltage and obs.raw_near_hits == sensors.raw_near_hits
    assert obs.stop_blockers() == ('brake_unverified', 'comm_loss_unverified')
    pending = replace(dispatch, goal_id=context[0], state='pending',
                      pending_dispatch=True, outstanding=True)
    obs, _ = _supervision(read, context, sensors, pending)
    assert obs.goal_id == context[0] and not obs.no_active_goal and not obs.no_pending_dispatch


def test_direct_reader_preserves_vetoes_and_original_replan(supervision):
    from .direct_inputs import direct_frame_reader
    from .test_field_inputs import path

    context, fields, sensors, dispatch = supervision
    fields.update(stopped=False, brake_verified=False, comm_loss_verified=False,
                  clearance=False, supervised=False, no_pending_dispatch=False)
    update = (context[0], path(), GID)
    read = direct_frame_reader(lambda ctx: (fields, update))
    active = replace(dispatch, goal_id=context[0], state='active', outstanding=True)
    obs, replan = read(context, sensors=replace(sensors, raw_near_hits=2), dispatch=active)
    assert replan is update and obs.raw_near_hits == 2
    assert not obs.stopped and not obs.clearance and not obs.supervised
    assert not obs.no_pending_dispatch
    assert obs.brake_verified is False and obs.comm_loss_verified is False


@pytest.mark.parametrize('change', [
    {'stamp': 9.9}, {'stamp': 10.001}, {'supervised': 1}, {'clock_ok': None},
    {'revision': ''}, {'no_active_goal': None}, {'stopped': 1}, {'goal_id': 'a'*32},
    {'brake_verified': True}, {'comm_loss_verified': True},
])
def test_direct_reader_rejects_invalid_supervision(supervision, change):
    from .direct_inputs import direct_frame_reader

    context, fields, sensors, dispatch = supervision
    read = direct_frame_reader(lambda ctx: ({**fields, **change}, None))
    with pytest.raises(ValueError):
        read(context, sensors=sensors, dispatch=dispatch)


def test_direct_reader_requires_all_three_sources(supervision):
    from .direct_inputs import direct_frame_reader

    context, fields, sensors, dispatch = supervision
    for result in (None, (None, None), ({}, None), (fields, (context[0], None, GID))):
        with pytest.raises(ValueError):
            direct_frame_reader(lambda ctx: result)(context, sensors=sensors, dispatch=dispatch)
    read = direct_frame_reader(lambda ctx: (fields, None))
    for data in (None, replace(sensors, stamp=9.82), replace(sensors, feedback_stamp=9.9),
                 replace(sensors, feedback_stamp=9.95), replace(sensors, odom_gid=b'x'*16)):
        with pytest.raises(ValueError):
            read(context, sensors=data, dispatch=dispatch)
    for local in (None, replace(dispatch, state='lost'), replace(dispatch, outstanding=None),
                  replace(dispatch, state='active', goal_id=context[0]),
                  replace(dispatch, state='active', goal_id='b'*32, outstanding=True)):
        with pytest.raises(ValueError):
            read(context, sensors=sensors, dispatch=local)
    del fields['logistics_idle']
    with pytest.raises(ValueError):
        read(context, sensors=sensors, dispatch=dispatch)


def test_direct_reader_does_not_override_motion_or_supervisor_vetoes(supervision):
    from .direct_inputs import direct_frame_reader

    context, fields, sensors, dispatch = supervision
    read = direct_frame_reader(lambda ctx: (fields, None))
    for field in tuple(fields):
        if type(fields[field]) is bool:
            fields[field] = False
    fields['stopped'] = True
    obs, _ = read(context, sensors=replace(sensors, stopped=False), dispatch=dispatch)
    assert not obs.stopped
    assert all(getattr(obs, key) is False for key in fields if fields[key] is False)


def test_stop_observer_binds_before_dispatch_and_vetoes_early_release(supervision):
    from types import SimpleNamespace
    from unittest.mock import Mock
    from .direct_inputs import direct_frame_reader
    from .direct_owner import _supervision

    ctx, fields, sensors, dispatch = supervision
    observer = Mock()
    observer.odom_gid.return_value = sensors.odom_gid
    observer.evidence = SimpleNamespace(publishers={})
    reader = direct_frame_reader(lambda context: (fields, None), stop_observer=observer)
    _supervision(reader, (None, *ctx[1:]), sensors, dispatch)
    observer.bind.assert_not_called()
    for _ in range(2):
        before, _ = _supervision(reader, ctx, sensors, dispatch)
        assert before.idle() and before.goal_id is None
    observer.bind.assert_called_once_with(ctx[0])
    observer.report.assert_not_called()

    terminal = replace(dispatch, state='succeeded', goal_id=ctx[0])
    report = dict(goal_id=ctx[0], no_active_goal=False, no_pending_dispatch=False)
    observer.report.return_value = report
    waiting, _ = _supervision(reader, ctx, sensors, terminal)
    assert not waiting.idle() and waiting.goal_id == ctx[0]
    report.update(no_active_goal=True, no_pending_dispatch=True)
    with pytest.raises(ValueError, match='parent'):
        _supervision(reader, ctx, sensors, terminal)
    observer.evidence.publishers['parent'] = dispatch.status_gid
    done, _ = _supervision(reader, ctx, sensors, terminal)
    assert done.idle()
    fields['no_pending_dispatch'] = False
    veto, _ = _supervision(reader, ctx, sensors, terminal)
    assert not veto.idle()
    observer.report.assert_called_with(local_queue_empty=False)
    observer.bind.assert_called_once_with(ctx[0])
    report.update(goal_id='f'*32)
    with pytest.raises(ValueError, match='report'):
        _supervision(reader, ctx, sensors, terminal)


def test_stop_observer_cannot_bind_after_send_or_reuse_owner(supervision):
    from unittest.mock import Mock
    from .direct_inputs import direct_frame_reader

    ctx, fields, sensors, dispatch = supervision
    observer = Mock()
    observer.odom_gid.return_value = sensors.odom_gid
    reader = direct_frame_reader(lambda context: (fields, None), stop_observer=observer)
    with pytest.raises(ValueError, match='before'):
        reader(ctx, sensors=sensors, dispatch=replace(dispatch, state='active',
                                                      goal_id=ctx[0], outstanding=True))
    observer.bind.assert_not_called()
    reader(ctx, sensors=sensors, dispatch=dispatch)
    with pytest.raises(ValueError, match='reservation'):
        reader(('e'*32, *ctx[1:]), sensors=sensors, dispatch=dispatch)
    observer.odom_gid.return_value = b'x'*16
    with pytest.raises(ValueError, match='odometry'):
        reader(ctx, sensors=sensors, dispatch=dispatch)


@pytest.fixture
def stop_graph(supervision):
    from amr_navigation.velocity_graph import STAMPED

    _, _, sensors, dispatch = supervision
    status = 'action_msgs/msg/GoalStatusArray'

    def endpoint(name, gid, kind=STAMPED):
        return SimpleNamespace(node_name=name, node_namespace='/', topic_type=kind,
                               endpoint_gid=gid)

    pubs = {
        '/navigate_to_pose/_action/status': [endpoint('bt_navigator', dispatch.status_gid, status)],
        '/follow_path/_action/status': [endpoint('controller_server', b'h'*16, status)],
        '/spin/_action/status': [endpoint('behavior_server', b'i'*16, status)],
        '/cmd_vel': [endpoint('collision_monitor', b'f'*16)],
        '/cmd_vel_smoothed': [endpoint('velocity_smoother', b'm'*16)],
        '/cmd_vel_nav': [endpoint('behavior_server', b'j'*16),
                         endpoint('controller_server', b'n'*16),
                         endpoint('behavior_server', b'k'*16)],
        '/odom': [endpoint('moveit_field_odom', sensors.odom_gid, 'nav_msgs/msg/Odometry')],
    }
    subs = {'/cmd_vel_nav': [endpoint('velocity_smoother', b'y'*16)],
            '/cmd_vel_smoothed': [endpoint('collision_monitor', b'z'*16)]}
    node = SimpleNamespace(resolve_topic_name=lambda topic: '/' + topic.lstrip('/'),
                           get_node_names=lambda: [p.node_name for ps in pubs.values() for p in ps],
                           get_publishers_info_by_topic=lambda topic: pubs.get(topic, []),
                           get_subscriptions_info_by_topic=lambda topic: subs.get(topic, []))
    return node, pubs, subs


@pytest.mark.parametrize('replace_writer', [False, True])
def test_native_stop_tracks_same_take_and_waits_for_follow_path(supervision, stop_graph,
                                                               replace_writer):
    from unittest.mock import Mock
    from action_msgs.msg import GoalStatus, GoalStatusArray
    from geometry_msgs.msg import TwistStamped
    from .direct_stop import NativeStopReader
    from .field_runtime import FieldRuntime

    context, fields, sensors, dispatch = supervision
    parent, child = context[0], 'b'*32
    final = b'f'*16
    status_topic = '/navigate_to_pose/_action/status'
    follow = '/follow_path/_action/status'
    senders = {status_topic: dispatch.status_gid, follow: b'h'*16, '/cmd_vel': final,
               '/cmd_vel_smoothed': b'm'*16, '/cmd_vel_nav': b'n'*16, '/odom': sensors.odom_gid}
    node, pubs, subs = stop_graph
    node.get_node_names = Mock(wraps=node.get_node_names)
    reader = NativeStopReader(node, (final, dispatch.status_gid), lambda ctx: (fields, None),
                              decel_lin=.5, decel_ang=1., frequency=20.)
    now = [10.]
    reader.observer._clock = lambda: now[0]
    runtime = SimpleNamespace(_direct_feed=SimpleNamespace(stop=reader, sources={}))
    subs['/cmd_vel_nav'].append(SimpleNamespace(
        node_name='moveit_field_owner', node_namespace='/', endpoint_gid=b't'*16,
        topic_type='geometry_msgs/msg/TwistStamped'))

    def send(topic, msg, seq=1, gid=None):
        FieldRuntime.sensor(runtime, topic, msg, gid or senders[topic], seq)

    def status(goal, code):
        item = GoalStatus(status=code)
        item.goal_info.goal_id.uuid = list(bytes.fromhex(goal))
        return GoalStatusArray(status_list=[item])

    reader(context, sensors=sensors, dispatch=dispatch)
    send(status_topic, status(parent, 2))
    send(follow, status(child, 2))
    for i in (1, 2):
        if i == 2:
            now[0] += .02
            send(status_topic, status(parent, 4), i)
        twist = TwistStamped()
        twist.header.stamp.sec = i
        for topic in ('/cmd_vel_nav', '/cmd_vel_smoothed', '/cmd_vel'):
            send(topic, twist, i)
    done = replace(dispatch, goal_id=parent, state='succeeded')
    now[0] += .2
    waiting, _ = reader(context, sensors=sensors, dispatch=done)
    assert not waiting.no_active_goal and not waiting.no_pending_dispatch
    send(follow, status(child, 4), 2)
    assert node.get_node_names.call_count == 2  # Construction and bind, not each sample.
    if replace_writer:
        pubs['/cmd_vel_smoothed'][0].endpoint_gid = b'w'*16
        with pytest.raises(ValueError, match='publisher changed'):
            reader(context, sensors=sensors, dispatch=done)
        return
    stopped, _ = reader(context, sensors=sensors, dispatch=done)
    assert node.get_node_names.call_count == 3
    assert stopped.no_active_goal and stopped.no_pending_dispatch
    assert stopped.stop_blockers() == ('brake_unverified', 'comm_loss_unverified')
    assert reader.observer.evidence.publishers['parent'] == dispatch.status_gid
    assert reader.observer.evidence.publishers['final'] == final
    with pytest.raises(ValueError):
        send('/cmd_vel', twist, 3, gid=b'!'*16)
    with pytest.raises(ValueError):
        send(follow, status(child, 4), 2)
    with pytest.raises(ValueError):
        send(status_topic, status(parent, 4), 4)


@pytest.mark.parametrize('bad', [
    'parent', 'child', 'type', 'namespace', 'extra', 'missing', 'docking',
    'smoothed', 'duplicate_gid', 'zero_gid', 'subscriber', 'final_gid', 'parent_gid',
])
def test_native_stop_rejects_incorrect_source_graph(supervision, stop_graph, bad):
    from .direct_stop import NativeStopReader

    _, fields, _, dispatch = supervision
    node, pubs, subs = stop_graph
    writers = pubs['/cmd_vel_nav']
    child = pubs['/follow_path/_action/status'][0]
    if bad == 'parent':
        pubs['/navigate_to_pose/_action/status'][0].node_name = 'other'
    elif bad == 'child':
        child.node_name = 'behavior_server'
    elif bad == 'type':
        child.topic_type = 'std_msgs/msg/String'
    elif bad == 'namespace':
        writers[1].node_namespace = '/test'
    elif bad == 'extra':
        writers[0].node_name = 'extra'
    elif bad == 'missing':
        writers.pop(1)
    elif bad == 'docking':
        pubs['/dock_robot/_action/status'] = [child]
    elif bad == 'smoothed':
        pubs['/cmd_vel_smoothed'][0].node_name = 'other'
    elif bad == 'duplicate_gid':
        child.endpoint_gid = writers[0].endpoint_gid
    elif bad == 'zero_gid':
        writers[1].endpoint_gid = bytes(16)
    elif bad == 'subscriber':
        subs['/cmd_vel_nav'][0].node_name = 'other'
    elif bad == 'final_gid':
        pubs['/cmd_vel'][0].endpoint_gid = b'w'*16
    elif bad == 'parent_gid':
        pubs['/navigate_to_pose/_action/status'][0].endpoint_gid = b'w'*16
    with pytest.raises(ValueError):
        NativeStopReader(node, (b'f'*16, dispatch.status_gid), lambda ctx: (fields, None),
                         decel_lin=.5, decel_ang=1., frequency=20.)


def test_native_stop_excludes_other_upstream_writers_and_rechecks_bind(supervision, stop_graph):
    from geometry_msgs.msg import TwistStamped
    from .direct_stop import NativeStopReader

    context, fields, sensors, dispatch = supervision
    node, pubs, _ = stop_graph
    reader = NativeStopReader(node, (b'f'*16, dispatch.status_gid), lambda ctx: (fields, None),
                              decel_lin=.5, decel_ang=1., frequency=20.)
    with pytest.raises(ValueError):
        reader.receive('/cmd_vel_nav', TwistStamped(), b'j'*16, 1)
    pubs['/follow_path/_action/status'][0].endpoint_gid = b'w'*16
    with pytest.raises(ValueError):
        reader(context, sensors=sensors, dispatch=dispatch)
