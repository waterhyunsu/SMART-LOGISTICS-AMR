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
    def observe(context):
        assert context[0] is None
        context[1].pose.pose.position.x = 9.
        return SimpleNamespace(odom_gid=gid), None
    _supervision(observe, (None, original, gid))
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
