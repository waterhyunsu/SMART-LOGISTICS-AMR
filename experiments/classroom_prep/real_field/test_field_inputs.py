"""In-process Jazzy message round trips. No node, ROS graph or device."""
import math

import pytest

from .field_clearance import SweptClearance
from .field_inputs import read_grid, read_path
from .test_destinations import packet


nav = pytest.importorskip('nav_msgs.msg')
geometry = pytest.importorskip('geometry_msgs.msg')
cdr = pytest.importorskip('rclpy.serialization')

MS = 1_000_000
WALL = 1_800_000_000_000_000_000 + 200*MS
STEADY = 10_000_000_000
GID = b'p' * 16
SOURCE = GID, GID, WALL, STEADY


def stamped(msg, age=10):
    msg.header.frame_id = 'map'
    stamp = msg.header.stamp
    stamp.sec, stamp.nanosec = divmod(WALL - age*MS, 1_000_000_000)
    return msg


def path():
    start, end = stamped(geometry.PoseStamped(), 30), stamped(geometry.PoseStamped(), 20)
    end.pose.position.x = .85
    end.pose.orientation.z = math.sin(.3)
    end.pose.orientation.w = math.cos(.3)
    return stamped(nav.Path(poses=[start, end]))


def grid():
    msg = stamped(nav.OccupancyGrid(data=[0]*528))
    msg.info.width, msg.info.height, msg.info.resolution = 24, 22, .05
    msg.info.origin.position.x = msg.info.origin.position.y = -.1
    msg.info.origin.orientation.w = -1.
    return msg


def wire(msg):
    return cdr.deserialize_message(cdr.serialize_message(msg), type(msg))


@pytest.mark.parametrize('size', [16, 24])
def test_raw_acquisitions_do_not_gain_time_or_mutate(tmp_path, size):
    files, revision = packet(tmp_path/'inputs')
    sweep = SweptClearance(files, revision, radius_m=.05, clock=lambda: 10.)
    msg = wire(path())
    source = b'p'*size, b'p'*size, WALL, STEADY
    points, stamp = read_path(msg, *source)
    msg.poses[0].pose.position.x = 99.
    assert points == ((0., 0.), (.85, 0.)) and stamp == 9.97
    msg = wire(grid())
    snapshot = read_grid(msg, *source, revision=revision, layer='raw_occupancy')
    msg.data[2*24+8] = 100
    assert snapshot.stamp == 9.99 and sweep.update(snapshot) and sweep(*points)
    newer = read_grid(stamped(msg, 5), *source, revision=revision, layer='raw_occupancy')
    assert sweep.update(newer) and not sweep(*points)
    assert not sweep.update(newer)


@pytest.mark.parametrize('actual,expected', [
    (b'', b''), (bytes(16), bytes(16)), (b'f'*15, b'f'*15), (None, GID),
    (GID, b'q'*16), (bytearray(GID), GID), (GID, bytearray(GID)),
])
def test_publisher_missing_unknown_or_wrong_type(actual, expected):
    with pytest.raises(ValueError):
        read_path(path(), actual, expected, WALL, STEADY)
    with pytest.raises(ValueError):
        read_grid(grid(), actual, expected, WALL, STEADY, revision='r', layer='raw_occupancy')


@pytest.mark.parametrize('corrupt', [
    lambda m: setattr(m.header, 'frame_id', 'odom'),
    lambda m: setattr(m.poses[0].header, 'frame_id', ''),
    lambda m: stamped(m, 180),
    lambda m: stamped(m.poses[0], 181),
    lambda m: stamped(m.poses[1], -1),
    lambda m: setattr(m.poses[1].header.stamp, '_nanosec', 1_000_000_000),
    lambda m: setattr(m.poses[1].pose.position, 'x', math.inf),
    lambda m: setattr(m.poses[1].pose.position, 'y', math.nan),
    lambda m: setattr(m.poses[1].pose.position, 'z', .1),
    lambda m: setattr(m.poses[1].pose.orientation, 'x', .1),
    lambda m: setattr(m.poses[1].pose.orientation, 'w', .5),
    lambda m: setattr(m.poses[1].pose.position, 'x', 0.),
    lambda m: m.poses.pop(),
])
def test_no_fallback_for_invalid_path_components(corrupt):
    msg = path()
    corrupt(msg)
    with pytest.raises(ValueError):
        read_path(msg, *SOURCE)


def test_only_original_timestamps_and_expected_message_types():
    assert read_path(stamped(path(), 120), *SOURCE)[1] == 9.88
    for message, wall, steady in [(grid(), WALL, STEADY), (path(), WALL, MS),
                                  (path(), True, STEADY), (path(), WALL, 0)]:
        with pytest.raises(ValueError):
            read_path(message, GID, GID, wall, steady)


def test_reject_unsupported_grids_before_owner_update():
    rotated = grid()
    rotated.info.origin.orientation.z = 1e-9
    wrong_size = grid()
    wrong_size.info.width += 1
    for message in (path(), stamped(grid(), -1), stamped(grid(), 180), rotated, wrong_size):
        with pytest.raises(ValueError):
            read_grid(message, *SOURCE, revision='r', layer='raw_occupancy')
    for revision, layer in [('', 'raw_occupancy'), ('r', 'inflated')]:
        with pytest.raises(ValueError):
            read_grid(grid(), *SOURCE, revision=revision, layer=layer)
