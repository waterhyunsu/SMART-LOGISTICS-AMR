"""Parse Jazzy map inputs on a trusted owner loop. No subscriptions or I/O.

The caller knows the publisher identity, clock domain, revision and layer
independently. Matching a GID cannot authenticate the publisher or associate
a plan with a goal. Both associations are required before using these inputs.
"""
from array import array
import math
import re

from .budget_bench import _fresh, _ns, _number
from .field_clearance import GridSnapshot
from .field_replay import _timestamp


def _source(msg, kind, publisher_gid, expected_gid, wall_ns, steady_ns):
    if (type(msg) is not kind or type(publisher_gid) is not bytes or type(expected_gid) is not bytes
            or len(publisher_gid) not in (16, 24) or not any(publisher_gid)
            or publisher_gid != expected_gid):
        raise ValueError('unexpected message or publisher')
    if not _timestamp(wall_ns) or not _timestamp(steady_ns):
        raise ValueError('invalid observation clock')


def _stamp(header, wall_ns, steady_ns):
    from builtin_interfaces.msg import Time
    from std_msgs.msg import Header

    if type(header) is not Header or header.frame_id != 'map' or type(header.stamp) is not Time:
        raise ValueError('expected a stamped map frame')
    sec, ns = header.stamp.sec, header.stamp.nanosec
    if (type(sec) is not int or not 0 <= sec < 2**31
            or type(ns) is not int or not 0 <= ns < 1_000_000_000):
        raise ValueError('invalid source time')
    source = sec * 1_000_000_000 + ns
    projected = steady_ns - (wall_ns - source)
    if not _fresh(wall_ns, source) or projected <= 0:
        raise ValueError('future or expired source')
    return projected


def _seconds(projected, steady_ns):
    seconds = projected / 1_000_000_000
    if _ns(seconds) > projected:
        seconds = math.nextafter(seconds, 0.)
    if not _fresh(steady_ns, _ns(seconds)):
        raise ValueError('unrepresentable observation time')
    return seconds


def _xy(pose, *, origin=False):
    from geometry_msgs.msg import Point, Pose, Quaternion

    if (type(pose) is not Pose or type(pose.position) is not Point
            or type(pose.orientation) is not Quaternion):
        raise ValueError('invalid pose')
    p, q = pose.position, pose.orientation
    if (not all(map(_number, (p.x, p.y, p.z, q.x, q.y, q.z, q.w))) or
            max(abs(p.z), abs(q.x), abs(q.y)) > 1e-6 or
            abs(math.hypot(q.x, q.y, q.z, q.w) - 1.) > 1e-6):
        raise ValueError('expected normalized planar pose')
    if origin and any((p.z, q.x, q.y, q.z)):
        raise ValueError('grid must be axis aligned')
    return p.x, p.y


def read_path(msg, publisher_gid, expected_gid, wall_ns, steady_ns):
    """Return immutable XY points and the oldest original time in owner seconds."""
    from nav_msgs.msg import Path

    _source(msg, Path, publisher_gid, expected_gid, wall_ns, steady_ns)
    return read_action_path(msg, wall_ns, steady_ns)


def read_action_path(msg, wall_ns, steady_ns):
    """Decode a Path after its action identity has been checked separately.

    Action results have no topic publisher GID. Use read_path for topic data.
    """
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Path

    if type(msg) is not Path or not _timestamp(wall_ns) or not _timestamp(steady_ns):
        raise ValueError('invalid path or observation clock')
    oldest = _stamp(msg.header, wall_ns, steady_ns)
    if type(msg.poses) not in (list, tuple) or len(msg.poses) < 2:
        raise ValueError('missing path')
    points = []
    for item in msg.poses:
        if type(item) is not PoseStamped:
            raise ValueError('invalid path point')
        oldest = min(oldest, _stamp(item.header, wall_ns, steady_ns))
        point = _xy(item.pose)
        if points and not 0 < math.dist(points[-1], point) < math.inf:
            raise ValueError('invalid segment')
        points.append(point)
    return tuple(points), _seconds(oldest, steady_ns)


def read_grid(msg, publisher_gid, expected_gid, wall_ns, steady_ns, *, revision, layer):
    """Freeze raw acquisition data. SweptClearance checks cells and registration."""
    from nav_msgs.msg import MapMetaData, OccupancyGrid

    _source(msg, OccupancyGrid, publisher_gid, expected_gid, wall_ns, steady_ns)
    projected = _stamp(msg.header, wall_ns, steady_ns)
    info = msg.info
    if (type(info) is not MapMetaData or type(revision) is not str or
            not re.fullmatch('[A-Za-z0-9_-]{1,128}', revision)
            or type(layer) is not str or layer != 'raw_occupancy'
            or not _number(info.resolution) or info.resolution <= 0
            or any(type(n) is not int or n <= 0 for n in (info.width, info.height))
            or type(msg.data) is not array or msg.data.typecode != 'b'
            or info.width * info.height != len(msg.data)):
        raise ValueError('invalid grid source or dimensions')
    x, y = _xy(info.origin, origin=True)
    return GridSnapshot(revision, 'map', _seconds(projected, steady_ns), info.width, info.height,
                        info.resolution, (x, y, 0.), tuple(msg.data), layer)
