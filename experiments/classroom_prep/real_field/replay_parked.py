"""OFFLINE_REPLAY only. Isolated PC playback, never field evidence or a drive source.

Launch the private replay-only peer first. Its writer must mark every output as
source=OFFLINE_REPLAY, real_evidence=false, motion_authorized=false. Standard
LaserScan and Odometry have no provenance fields. Never overwrite the capture.
"""
import argparse
from collections import Counter
import json
import math
import os
from pathlib import Path
import platform
import time


def check_env(env):
    domain = env.get('ROS_DOMAIN_ID', '')
    if (platform.machine() != 'x86_64' or env.get('MOVEIT_OFFLINE_REPLAY') != '1'
            or env.get('ROS_DISTRO') != 'jazzy'
            or env.get('RMW_IMPLEMENTATION') != 'rmw_fastrtps_cpp'
            or env.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST'
            or env.get('SKIP_DEFAULT_XML') != '1'
            or not (domain.isascii() and domain.isdecimal() and len(domain) <= 3
                    and 0 < int(domain) <= 232)
            or any(k in env for k in ('ROS_STATIC_PEERS', 'ROS_NAMESPACE', 'ROS_LOCALHOST_ONLY',
                                      'ROS_DISCOVERY_SERVER', 'FASTRTPS_DEFAULT_PROFILES_FILE',
                                      'FASTDDS_DEFAULT_PROFILES_FILE', 'FASTDDS_ENVIRONMENT_FILE'))
            or any(Path('/dev').glob('ttyACM*')) or any(Path('/dev').glob('ttyUSB*'))):
        raise ValueError('requires an isolated Jazzy replay PC without hardware or network peers')


def events(data, early_scan_ms):
    """Retain the common measurement window only. No wrapping or resampling."""
    if data.get('motion_authorized') is not False or early_scan_ms not in (0, 2):
        raise ValueError('expected a parked capture and 0 or 2 ms scan lead')
    odom, scans = data['odometry'], data['scans']
    ot = [r[0] for r in odom]
    st = [r['stamp_ns'] for r in scans]
    for stamps in (ot, st):
        if (len(stamps) < 2 or any(type(t) is not int or t <= 0 for t in stamps)
                or any(b <= a for a, b in zip(stamps, stamps[1:]))):
            raise ValueError('missing or unordered measurements')
    if any(len(row) != 4 or not all(map(math.isfinite, row[1:])) for row in odom):
        raise ValueError('invalid odometry')
    start, end = max(ot[0], st[0]), min(ot[-1], st[-1])
    # The first measured TF at/after the final scan is needed to interpolate
    # that scan. Cropping it out creates a spurious expiry at playback end.
    tf_end = next(t for t in ot if t >= end)
    queue = [(t-start, t-start, 'odom', row) for t, row in zip(ot, odom) if start <= t <= tf_end]
    queue.extend((t-start-early_scan_ms*1_000_000, t-start, 'scan', row)
                 for t, row in zip(st, scans) if start <= t <= end)
    if any(sum(r[2] == key for r in queue) < 2 for key in ('scan', 'odom')):
        raise ValueError('not enough overlapping observations')
    return sorted(queue)


def scan_fallbacks(timeline):
    return dict(Counter(key for _, _, kind, row in timeline if kind == 'scan'
                        for key in ('frame_id', 'angle_max', 'scan_time', 'time_increment')
                        if key not in row))


def make_messages(kind, row):
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan

    if kind == 'scan':
        msg = LaserScan()
        # Legacy rows used base_scan, a derived last angle and zero ROS
        # timing defaults. Do not infer ray timing from the interval between scans.
        msg.header.frame_id = row.get('frame_id', 'base_scan')
        for key in ('angle_min', 'angle_increment', 'range_min', 'range_max'):
            setattr(msg, key, float(row[key]))
        msg.ranges = [float(r) if r is not None else math.nan for r in row['ranges']]
        msg.angle_max = float(row['angle_max']) if 'angle_max' in row else (
            msg.angle_min + (len(msg.ranges)-1)*msg.angle_increment)
        for key in ('scan_time', 'time_increment'):
            if key in row:
                setattr(msg, key, float(row[key]))
        return msg, None
    _, x, y, yaw = row
    msg, tf = Odometry(), TransformStamped()
    tf.header = msg.header
    msg.header.frame_id = 'odom'
    msg.child_frame_id = tf.child_frame_id = 'base_footprint'
    p = msg.pose.pose
    p.position.x = tf.transform.translation.x = float(x)
    p.position.y = tf.transform.translation.y = float(y)
    p.orientation.z, p.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
    tf.transform.rotation = p.orientation
    return msg, tf


def check_graph(node, expected):
    if (any(node.count_publishers(k) != expected for k in ('/scan', '/odom'))
            or node.count_publishers('/clock') or 'docking_server' in node.get_node_names()
            or node.get_node_names_and_namespaces().count(('moveit_stationary_peer', '/')) != 1):
        raise RuntimeError(f'missing isolated stationary peer or competing input: '
                           f'peer={node.get_node_names().count("moveit_stationary_peer")} '
                           f'scan={node.count_publishers("/scan")} '
                           f'odom={node.count_publishers("/odom")} '
                           f'clock={node.count_publishers("/clock")}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', type=Path)
    parser.add_argument('--early-scan-ms', type=int, choices=(0, 2), default=0)
    parser.add_argument('--hold-seconds', type=int, choices=range(181), default=30, metavar='0..180')
    args = parser.parse_args()
    check_env(os.environ)
    timeline = events(json.loads(args.capture.read_text()), args.early_scan_ms)
    print('OFFLINE_REPLAY real_evidence=false motion_authorized=false',
          'events=', len(timeline), 'span_s=', timeline[-1][1]/1e9,
          'early_scan_ms=', args.early_scan_ms,
          'legacy_scan_fallbacks=', scan_fallbacks(timeline), flush=True)

    import rclpy
    from nav_msgs.msg import Odometry
    from rcl_interfaces.msg import ParameterDescriptor
    from sensor_msgs.msg import LaserScan
    from tf2_ros import TransformBroadcaster

    rclpy.init(args=[])
    node = rclpy.create_node('moveit_replay_odom')
    try:
        node.declare_parameter('offline_replay', True, ParameterDescriptor(read_only=True))
        # Reliable discovery can lag the first subscriber by several seconds.
        deadline = time.monotonic() + 6.
        while ('moveit_stationary_peer' not in node.get_node_names()
               and time.monotonic() < deadline):
            rclpy.spin_once(node, timeout_sec=.05)
        check_graph(node, 0)
        pubs = {'scan': node.create_publisher(LaserScan, '/scan', 5),
                'odom': node.create_publisher(Odometry, '/odom', 5)}
        tf = TransformBroadcaster(node)
        deadline = time.monotonic() + 3.
        while not all(p.get_subscription_count() for p in pubs.values()) and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
        time.sleep(.4)
        check_graph(node, 1)
        if not all(p.get_subscription_count() for p in pubs.values()):
            raise RuntimeError('replay peer not subscribed')
        base = time.monotonic_ns() + 100_000_000
        wall = time.time_ns() + 100_000_000
        for due, offset, kind, row in timeline:
            msg, transform = make_messages(kind, row)
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(wall + offset, 10**9)
            delay = base + due - time.monotonic_ns()
            if delay > 0:
                time.sleep(delay/1e9)
            check_graph(node, 1)
            if transform is not None:
                tf.sendTransform(transform)
            pubs[kind].publish(msg)
        print('OFFLINE_REPLAY complete, holding endpoints only', flush=True)
        until = time.monotonic() + args.hold_seconds
        while time.monotonic() < until and 'moveit_stationary_peer' in node.get_node_names():
            rclpy.spin_once(node, timeout_sec=.1)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
