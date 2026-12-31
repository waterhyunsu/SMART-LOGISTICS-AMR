"""Motion-free DDS receive path using original typed samples."""
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from .direct_feed import AMCL, GRID, DirectFeed
from .test_field_sensors import messages, SOURCES, WALL, MS
from .test_direct_trip import raw_grid

POSE_GID, GRID_GID = b'p'*16, b'g'*16


@pytest.fixture
def live(monkeypatch):
    from . import direct_feed
    from geometry_msgs.msg import PoseWithCovarianceStamped

    node = Mock()
    endpoints = {
        AMCL: SimpleNamespace(node_name='amcl', node_namespace='/', endpoint_gid=POSE_GID,
                              topic_type='geometry_msgs/msg/PoseWithCovarianceStamped'),
        GRID: SimpleNamespace(node_name='global_costmap', node_namespace='/global_costmap',
                              endpoint_gid=GRID_GID, topic_type='nav_msgs/msg/OccupancyGrid')}
    node.get_publishers_info_by_topic.side_effect = lambda name: [endpoints[name]]
    monkeypatch.setattr(direct_feed, 'time', SimpleNamespace(time_ns=lambda: WALL+35*MS))
    grid, pose = raw_grid(), PoseWithCovarianceStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp.sec = grid.header.stamp.sec = WALL // 10**9
    pose.header.stamp.nanosec = grid.header.stamp.nanosec = 15*MS
    observer = Mock()
    feed = DirectFeed(node, POSE_GID, GRID_GID, observer)
    return feed, endpoints, pose, grid, observer


def test_same_observed_scan_and_bracketing_odometry(live):
    feed, _, pose, grid, observer = live
    observer.assert_not_called()
    first, second = (messages(WALL+i*MS)['/odom'] for i in (0, 30))
    assert feed.paired(first, SOURCES['/odom'], 10.) is None
    feed.scanned(messages(WALL+15*MS)['/scan'])
    feed.receive(AMCL, pose, POSE_GID, 1)
    feed.receive(GRID, grid, GRID_GID, 101)
    observer.assert_called_once_with(grid, GRID_GID)
    located = feed.paired(second, SOURCES['/odom'], 10.03)
    assert located.source is pose and located.odometry is second
    assert located.anchors == ((first, SOURCES['/odom']), (second, SOURCES['/odom']))


@pytest.mark.parametrize('bad', ['old', 'future', 'wrong_scan', 'wrong_gid',
                                  'rediscovered', 'sequence', 'stamp', 'counter', 'type'])
def test_no_grid_from_cached_source_or_wrong_scan(live, bad):
    feed, eps, pose, grid, observer = live
    gid = GRID_GID
    seq = 4
    if bad == 'old':
        grid.header.stamp.sec -= 1
    if bad == 'future':
        grid.header.stamp.nanosec = 40*MS
    feed.scanned(messages(grid.header.stamp.sec*10**9+grid.header.stamp.nanosec-
                          (bad == 'wrong_scan'))['/scan'])
    if bad == 'wrong_gid':
        gid = POSE_GID
    if bad == 'rediscovered':
        eps[GRID].endpoint_gid = b'X'*16
    if bad in ('sequence', 'stamp'):
        feed.receive(GRID, grid, GRID_GID, seq)
        observer.reset_mock()
        seq += 1 if bad == 'stamp' else 2
    if bad == 'counter':
        seq = 0
    with pytest.raises(ValueError):
        feed.receive(GRID, pose if bad == 'type' else grid, gid, seq)
    observer.assert_not_called()


def test_same_anchor_does_not_move_when_later_clock_reads_jitter(live):
    from .direct_inputs import map_pose_at_odom
    from .test_field_sensors import MONO
    feed, _, pose, _, _ = live
    feed.scanned(messages(WALL+15*MS)['/scan'])
    feed.receive(AMCL, pose, POSE_GID, 1)
    odom_gid = SOURCES['/odom']
    first = messages(WALL)['/odom']
    assert feed.paired(first, odom_gid, MONO/1e9) is None
    for offset in (30, 55):
        odom = messages(WALL+offset*MS)['/odom']
        frame = feed.paired(odom, odom_gid, (MONO+offset*MS)/1e9)
        value, source = map_pose_at_odom(frame, POSE_GID, POSE_GID, odom_gid,
                                        (0., 0.), WALL+offset*MS+offset, MONO+offset*MS)
        assert source == MONO/1e9
        assert value == (0., 0., 0.)


def test_read_frame_cannot_change_the_owners_paired_odometry():
    from .direct_owner import _supervision
    original = messages(WALL)['/odom']
    gid = SOURCES['/odom']
    from .test_navigation import initial_observation
    from .field_sensors import SensorSnapshot
    from .nav2_transport import TransportSnapshot
    from dataclasses import replace
    def observe(context, *, sensors, dispatch):
        assert context[0] is None
        context[1].pose.pose.position.x = 9.
        return replace(initial_observation(4., 'map', (0., 0., 0.)), odom_gid=gid), None
    _supervision(observe, (None, original, gid),
                 SensorSnapshot(3.9, 3.98, 11.7, 0, True, gid),
                 TransportSnapshot(None, None, 'idle', False, False))
    assert original.pose.pose.position.x == 0.


def test_only_before_first_original_skip_unpaired_earlier_grid(live):
    from copy import deepcopy

    feed, _, _, grid, observer = live
    old = deepcopy(grid)
    old.header.stamp.nanosec = 1*MS
    feed.receive(GRID, old, GRID_GID, 91)
    feed.scanned(messages(WALL+15*MS)['/scan'])
    old.header.stamp.nanosec = 4*MS
    feed.receive(GRID, old, GRID_GID, 92)
    observer.assert_not_called()
    feed.receive(GRID, grid, GRID_GID, 93)
    observer.assert_called_once_with(grid, GRID_GID)
    for ms in range(16, 32):
        feed.scanned(messages(WALL+ms*MS)['/scan'])
    old.header.stamp.nanosec = 15*MS+100
    with pytest.raises(ValueError, match='original scan'):
        feed.receive(GRID, old, GRID_GID, 94)
    observer.assert_called_once()


def test_amcl_must_match_an_original_scan_after_attach(live):
    feed, _, pose, _, _ = live
    feed.scanned(messages(WALL+12*MS)['/scan'])
    with pytest.raises(ValueError, match='original scan'):
        feed.receive(AMCL, pose, POSE_GID, 1)
    assert not feed.poses


def test_matching_shadow_source_and_stamp_required(live):
    from .direct_feed import VIEW
    from .test_navigation import initial_observation
    from dataclasses import replace
    from copy import deepcopy
    from math import nan, tau
    feed, endpoints, *_ = live
    gid = b'v'*16
    endpoints[VIEW] = SimpleNamespace(node_name='moveit_post_scan', node_namespace='/',
                                     endpoint_gid=gid, topic_type='sensor_msgs/msg/LaserScan')
    raw = b'r'*16
    endpoints['/moveit/scan_raw'] = SimpleNamespace(
        node_name='ld08_driver', node_namespace='/', endpoint_gid=raw,
        topic_type='sensor_msgs/msg/LaserScan')
    feed.track_posts(gid, raw_gid=raw, offset_m=(-.064, 0.), radius_m=.22)
    obs = initial_observation(4., 'map', (0., 0., 0.))
    body = messages(WALL+10*MS)['/scan']
    body.angle_min = 0.
    body.angle_increment = tau/360
    body.angle_max = 359*tau/360
    body.time_increment = 0.
    body.ranges = [2.]*360
    body.intensities = []
    def wheel(dt):
        sample = messages(WALL+dt*MS)['/odom']
        feed.paired(sample, SOURCES['/odom'], 4.)
    wheel(1)
    feed.scanned(body)
    wheel(25)
    assert not feed.restrict_posts(obs).clearance
    with pytest.raises(ValueError):
        feed.receive(VIEW, body, b'x'*16, 1)
    feed.receive(VIEW, deepcopy(body), gid, 1)
    # LD08 reports angle bins. Even a zero increment cannot prove simultaneity.
    assert not feed.restrict_posts(obs).clearance
    assert feed.used_scan == WALL+10*MS
    assert not feed.restrict_posts(replace(obs, clearance=False)).clearance
    masked = deepcopy(body)
    masked.header.stamp.nanosec += 10*MS
    masked.ranges[20] = .25
    feed.scanned(masked)
    assert not feed.restrict_posts(obs).clearance
    view = deepcopy(masked)
    view.ranges[20] = nan
    feed.receive(VIEW, view, gid, 2)
    verdict = feed.restrict_posts(obs)
    assert not verdict.clearance and verdict.raw_near_hits == 1

    endpoints['/moveit/scan_raw'].endpoint_gid = b'q'*16
    masked.header.stamp.nanosec += 5*MS
    with pytest.raises(ValueError, match='raw LiDAR'):
        feed.receive(VIEW, masked, gid, 3)


def test_direct_owner_context_charges_dispatch_and_real_sensor_veto():
    from .direct_owner import _supervision
    from .field_sensors import SensorSnapshot
    from .nav2_transport import TransportSnapshot
    from .test_navigation import initial_observation
    from dataclasses import replace

    gid = SOURCES['/odom']
    target = 'a'*32
    data = SensorSnapshot(3.88, 3.99, 11.42, 1, False, gid)
    waiting = TransportSnapshot(None, b's'*16, 'idle', False, False)
    sending = TransportSnapshot(target, b's'*16, 'pending', True, True)
    context = target, messages(WALL)['/odom'], gid
    obs = replace(initial_observation(4., 'map', (0., 0., 0.)), odom_gid=gid)
    def read(ctx, *, sensors, dispatch):
        assert ctx[0] == target and sensors == data
        return replace(obs, goal_id=dispatch.goal_id), None

    # Reserving a plan is not a goal submission. Incoming vetoes survive.
    out, _ = _supervision(read, context, data, waiting)
    # Only the verified LiveSensors.restrict path combines hardware values.
    assert out == obs
    bad = replace(obs, raw_near_hits=-1, voltage=13.5)
    raw, _ = _supervision(lambda *_, **kw: (bad, None), context, data, waiting)
    assert raw.voltage == 13.5 and raw.raw_near_hits == -1
    out, _ = _supervision(read, context, data, sending)
    assert out.goal_id == target and not out.no_pending_dispatch and not out.no_active_goal
    with pytest.raises(ValueError, match='dispatch'):
        _supervision(read, context, data, replace(sending, goal_id='b'*32))
    with pytest.raises(ValueError, match='dispatch'):
        _supervision(read, context, data, replace(sending, state='lost'))
    with pytest.raises(ValueError, match='odometry'):
        _supervision(read, context, replace(data, odom_gid=b'x'*16), sending)
    with pytest.raises(ValueError, match='dispatch'):
        _supervision(lambda *_, **kw: (obs, None), context, data, sending)


@pytest.mark.parametrize('delay_ms', [1, 101])
def test_waiting_for_odometry_cannot_turn_ld08_bins_into_timed_rays(live, monkeypatch, delay_ms):
    from copy import deepcopy
    import math
    from . import direct_feed
    from .test_navigation import initial_observation

    feed, *_ = live
    feed.track_posts(b'v'*16, raw_gid=b'r'*16, offset_m=(-.064, 0.), radius_m=.22)
    t = 1_798_600_000_000_000_000
    body = messages(t)['/scan']
    body.time_increment = .000438
    body.angle_min, body.angle_increment = 0., math.tau/228
    body.angle_max = body.angle_increment*227
    body.ranges, body.intensities = [2.]*228, []
    end = t + 100*MS  # Beyond the nominal 99.426 ms scan.
    monkeypatch.setattr(direct_feed, 'time', SimpleNamespace(time_ns=lambda: t+delay_ms*MS))
    feed.scanned(body)
    feed.views.append(deepcopy(body))
    obs = initial_observation(4., 'map', (0., 0., 0.))
    for when in (t-MS, t+MS):
        feed.paired(messages(when)['/odom'], SOURCES['/odom'], 4.)
    assert not feed.restrict_posts(obs).clearance
    monkeypatch.setattr(direct_feed, 'time', SimpleNamespace(time_ns=lambda: end+MS))
    feed.paired(messages(end)['/odom'], SOURCES['/odom'], 4.)
    assert not feed.restrict_posts(obs).clearance
    assert feed.used_scan == t
    assert not feed.posts.fusion.frames


def test_raw_feed_without_relay_keeps_independent_verdict(live):
    from .test_navigation import initial_observation

    feed, *_ = live
    obs = initial_observation(4., 'map', (0., 0., 0.))
    assert feed.restrict_posts(obs) is obs


@pytest.mark.parametrize('state', ['stationary', 'gap', 'moving', 'wrong_source', 'cruise', 'shadow', 'jump'])
def test_untimed_sweep_requires_matching_odom_history(live, state):
    from copy import deepcopy
    from .test_navigation import initial_observation

    feed, *_ = live
    feed.track_posts(b'v'*16, raw_gid=b'r'*16, offset_m=(-.064, 0.), radius_m=.22)
    t = WALL+10*MS
    body = messages(t)['/scan']
    body.scan_time = .04
    body.time_increment = .0001
    from dataclasses import replace
    obs = initial_observation(4., 'map', (0., 0., 0.))
    if state in ('cruise', 'shadow', 'jump'):
        obs = replace(obs, stopped=False)
    feed.scanned(body)
    view = deepcopy(body)
    if state == 'shadow':
        view.ranges[180] = float('nan')  # angle_min is -pi
    feed.views.append(view)
    for dt in (-45, -20, 0, 10):
        if state == 'gap' and dt == -45:
            continue
        odom = messages(t+dt*MS)['/odom']
        if not obs.stopped:
            odom.twist.twist.linear.x = .02
            odom.pose.pose.position.x = (dt+45)*.00002
        if state == 'jump' and dt == -20:
            odom.pose.pose.position.x += .1
        if state == 'moving' and dt == -20:
            odom.twist.twist.linear.x = .01
        gid = b'x'*16 if state == 'wrong_source' and dt == -20 else obs.odom_gid
        feed.paired(odom, gid, 4.)
    assert feed.restrict_posts(obs).clearance is (state in ('stationary', 'cruise'))
    assert not feed.posts.fusion.frames
