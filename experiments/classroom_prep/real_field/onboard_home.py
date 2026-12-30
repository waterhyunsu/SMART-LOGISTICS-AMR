"""Read a stationary HOME from original map_server and AMCL DDS samples."""
import os
from pathlib import Path
import select
import struct
import subprocess
import time

from .direct_trip import F75Pair
from .onboard_nav import check_env


# gid_capture/home_capture.cpp uses a dedicated pipe, not the #69 sensor feed.
_HEADER = struct.Struct('<c16sQI')
_SOURCES = {
    b'M': ('/map', 'map_server', 'nav_msgs/msg/OccupancyGrid'),
    b'P': ('/amcl_pose', 'amcl', 'geometry_msgs/msg/PoseWithCovarianceStamped'),
}


def _pins(node):
    if (node.get_parameter('use_sim_time').value is not False
            or node.get_clock().ros_time_is_active or node.count_publishers('/clock')):
        raise ValueError('expected live system time')
    result = {}
    for key, (topic, name, kind) in _SOURCES.items():
        pubs = node.get_publishers_info_by_topic(topic)
        if (node.resolve_topic_name(topic) != topic or len(pubs) != 1
                or (pubs[0].node_namespace, pubs[0].node_name, pubs[0].topic_type)
                != ('/', name, kind)):
            raise ValueError('expected one original HOME source: ' + topic)
        gid = bytes(pubs[0].endpoint_gid)
        if len(gid) != 16 or not any(gid) or gid in result.values():
            raise ValueError('invalid HOME publisher identity')
        result[key] = gid
    return result


def _receive(node, stream, pins):
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import OccupancyGrid
    from rclpy.serialization import deserialize_message

    deadline = time.monotonic() + 10.

    def read(size):
        data = bytearray()
        while len(data) < size:
            # Service the caller's existing AMCL refresh timer on this thread.
            rclpy.spin_once(node, timeout_sec=0.)
            left = deadline - time.monotonic()
            if left <= 0:
                raise TimeoutError('missing stationary map or AMCL observations')
            if not select.select([stream], [], [], min(.01, left))[0]:
                continue
            chunk = os.read(stream.fileno(), size - len(data))
            if not chunk:
                raise ValueError('incomplete HOME observation')
            data.extend(chunk)
        return bytes(data)

    samples = []
    previous = None
    for expected in (b'M',) + (b'P',) * 5:
        tag, gid, seq, size = _HEADER.unpack(read(_HEADER.size))
        if (tag != expected or gid != pins[tag] or not 0 < seq < 2**64-1
                or not 0 < size <= (8*1024*1024 if tag == b'M' else 16*1024)):
            raise ValueError('invalid HOME observation')
        data = read(size)
        if _pins(node) != pins:
            raise ValueError('HOME publisher changed')
        if tag == b'M':
            grid = deserialize_message(data, OccupancyGrid)
        else:
            if previous is not None and seq != previous + 1:
                raise ValueError('nonconsecutive AMCL observations')
            samples.append((deserialize_message(data, PoseWithCovarianceStamped), gid))
            previous = seq
    return grid, samples


def capture_pair(node, map_yaml, seed, *, started_ns, radius_m, reader):
    """Return (frozen pair, AMCL GID) after the operator's stationary seed.

    The caller supplies the actual wall time just after seeding and keeps the
    stationary sensors and AMCL active. This reader cannot seed or authorize.
    """
    check_env(os.environ)
    path = Path(reader).resolve(strict=True)
    if (path.name != 'home_capture' or not path.is_file() or path.stat().st_mode & 0o022
            or path.stat().st_uid != os.geteuid()):
        raise ValueError('expected a private home_capture build')
    if type(started_ns) is not int or not 0 < started_ns <= time.time_ns():
        raise ValueError('missing stationary seed time')
    pins = _pins(node)
    with subprocess.Popen([path], stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                          env=dict(os.environ, RCUTILS_LOGGING_USE_STDOUT='0')) as process:
        try:
            grid, samples = _receive(node, process.stdout, pins)
            pair = F75Pair.capture(map_yaml, grid, seed, samples, amcl_gid=pins[b'P'],
                                   started_ns=started_ns, now_ns=time.time_ns(), radius_m=radius_m)
            if process.wait(timeout=2.) != 0 or _pins(node) != pins:
                raise ValueError('lost stationary HOME source')
            return pair, pins[b'P']
        finally:
            if process.poll() is None:
                process.kill()
