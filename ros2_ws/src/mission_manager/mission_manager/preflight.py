"""Stationary observation only. Never starts a mission or publishes commands."""
import argparse
from array import array
from collections import Counter, deque
import json
import math
import os
from pathlib import Path
from time import monotonic, time_ns

from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Int8MultiArray

from mission_manager.local_discovery import dedicated_local_domain
from mission_manager.slot_topic import decode, single_source

NEAR_M = array('f', [.30])[0]  # inclusive LaserScan float32 boundary
TURN_EPS_DEG = 1e-4


def scan_bins(msg, *, sampled=None):
    """Nearest valid range per 2 degree bin in the laser frame."""
    bins = {}
    n, step = len(msg.ranges), msg.angle_increment
    start, limit = msg.angle_min, getattr(msg, 'angle_max', math.nan)
    # Match the LDS-02 geometry checks in lidar_occlusion.field. A partial
    # interval after the last actual beam does not add a sampled direction.
    if not (n >= 2 and all(map(math.isfinite, (start, limit, step, msg.range_min, msg.range_max)))
            and 0 < step < math.pi and 0 <= msg.range_min < msg.range_max
            and math.degrees((n - 1) * step) < 360 - TURN_EPS_DEG
            and math.degrees(limit - start) <= 360 + TURN_EPS_DEG
            and -1e-6 <= limit - (start + (n - 1) * step) <= step + 1e-6):
        return bins
    seen = set()
    for i, r in enumerate(msg.ranges):
        angle = math.degrees(start + i * step)
        key = int(2 * round(angle / 2)) % 360
        seen.add(key)
        if math.isfinite(r) and r > 0 and msg.range_min <= r <= msg.range_max:
            bins[key] = min(r, bins.get(key, r))
    if sampled is not None:
        sampled.update(seen)  # One vote per frame, including invalid-only bins.
    return bins


def visible_angles(frames):
    far = Counter(k for frame in frames for k, r in frame.items() if r > NEAR_M)
    return {k for k, count in far.items() if count >= .8 * len(frames)}


def lost_sectors(before, after, *, sampled=None):
    """Flag persistent visibility loss or new near returns, never fill in a scan."""
    if not before or not after:
        return []
    clear = Counter(k for frame in after for k, r in frame.items() if r > NEAR_M)
    # Old records have only valid bins. Keep missing evidence under review.
    visible = visible_angles(before)
    seen = sampled if sampled is not None else dict.fromkeys(visible, len(after))
    return sorted(k for k in visible
                  if seen.get(k, 0) >= .8 * len(after) and clear[k] <= .2 * seen[k])


def fresh(stamp, now_ns):
    return -100_000_000 <= now_ns - stamp < 1_000_000_000


def live_stream(stamps, now_ns):
    return (len(stamps) >= 5 and all(type(s) is int and s > 0 for s in stamps)
            and all(0 < b - a < 1_000_000_000 for a, b in zip(stamps, stamps[1:]))
            and fresh(stamps[-1], now_ns))


def capture(node, seconds):
    frames, odom = [], []
    sampled = Counter()
    sources = {}
    conflicts = set()
    samples = deque(maxlen=5)
    stamps = {'scan': [], 'odom': [], 'slots': []}
    laser_frames = set()
    fresh_sensors = True

    def track_source(topic):
        source = single_source(node, topic)
        if source is None or sources.setdefault(topic, source) != source:
            conflicts.add(topic)

    def record_stamp(kind, msg):
        nonlocal fresh_sensors
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        stamps[kind].append(stamp)
        fresh_sensors = fresh_sensors and fresh(stamp, time_ns())

    def receive_scan(msg):
        frames.append(scan_bins(msg, sampled=sampled))
        laser_frames.add(msg.header.frame_id)
        record_stamp('scan', msg)

    def receive_odom(msg):
        p = msg.pose.pose.position
        v = msg.twist.twist
        odom.append((p.x, p.y, v.linear.x, v.linear.y, v.angular.z))
        record_stamp('odom', msg)

    def receive_slots(msg, info):
        track_source('bag_slots')
        stamp = info.get('source_timestamp')
        samples.append(decode(msg.data, stamp))
        stamps['slots'].append(stamp)

    for kind, topic, callback in [(LaserScan, 'scan', receive_scan),
                                  (Odometry, 'odom', receive_odom),
                                  (Int8MultiArray, 'bag_slots', receive_slots)]:
        node.create_subscription(kind, topic, callback, qos_profile_sensor_data)
    with SingleThreadedExecutor(context=node.context) as executor:
        executor.add_node(node)
        end = monotonic() + seconds
        next_graph_check = 0.
        while True:
            tick = monotonic()
            if tick >= next_graph_check or tick >= end:
                if node.count_publishers('/clock'):
                    conflicts.add('/clock')
                for topic in ('scan', 'odom', 'cmd_vel', 'bag_slots'):
                    count = node.count_publishers(topic)
                    if count > 1 or (topic in sources and not count):
                        conflicts.add(topic)
                    if count == 1 and topic != 'cmd_vel':
                        track_source(topic)
                next_graph_check = tick + .05
            if tick >= end:
                break
            executor.spin_once(timeout_sec=min(.05, next_graph_check - tick, end - tick))

    now = time_ns()
    sample = [None, None]
    if (live_stream(stamps['slots'], now) and node.count_publishers('bag_slots') == 1
            and 'bag_slots' not in conflicts and len(set(samples)) == 1
            and all(fresh(stamp, now) for stamp in stamps['slots'][-5:])
            and None not in samples[-1]):
        sample = list(samples[-1])
    stationary = bool(odom) and all(
        all(map(math.isfinite, row)) and math.dist(row[:2], odom[0][:2]) <= .02
        and math.hypot(*row[2:4]) <= .02 and abs(row[4]) <= .05 for row in odom)
    present = (fresh_sensors and live_stream(stamps['scan'], now) and live_stream(stamps['odom'], now)
               and not conflicts.intersection(('scan', 'odom'))
               and all(frames) and len(laser_frames) == 1 and '' not in laser_frames
               and node.count_publishers('scan') == node.count_publishers('odom') == 1)
    readers = node.get_subscriptions_info_by_topic('cmd_vel')
    writers = node.get_publishers_info_by_topic('cmd_vel')
    return {'signals_present': present, 'stationary': stationary, 'slots': sample,
            'scan_frames': len(frames), 'odom_frames': len(odom),
            'sampled_frames_by_angle': dict(sampled),
            'laser_frames': sorted(laser_frames), 'scans': frames,
            'publisher_conflicts': sorted(conflicts),
            'cmd_vel_publisher_count': len(writers),
            'cmd_vel_subscribers': sorted({s.topic_type for s in readers}),
            'cmd_vel_publishers': sorted({s.topic_type for s in writers})}


def unique_keys(items):
    record = dict(items)
    if len(record) != len(items):
        raise ValueError('duplicate JSON key')
    return record


def observation_ok(result):
    """Apply the same checks to a new observation and to its saved baseline."""
    count = result.get('cmd_vel_publisher_count')
    writers, readers = result.get('cmd_vel_publishers'), result.get('cmd_vel_subscribers')
    if (result.get('motion_authorized') is not False or result.get('signals_present') is not True
            or result.get('stationary') is not True or result.get('review_angles_deg', []) != []
            or result.get('insufficient_angles_deg', []) != []
            or result.get('publisher_conflicts') not in ([], ['bag_slots'])
            or result.get('cmd_vel_type_mismatch', False) is not False
            or type(count) is not int or count not in (0, 1)
            or not isinstance(writers, list) or len(writers) != count or not isinstance(readers, list)
            or (writers and readers and writers != readers)):
        return False
    if 'expected' in result:
        expected, slots = result['expected'], result.get('slots')
        return ('bag_slots' not in result['publisher_conflicts']
                and isinstance(expected, list) and len(expected) == 2 and expected == slots
                and all(type(value) is bool for value in expected + slots))
    return True


def read_baseline(path, mode, domain):
    """Only reuse a complete, previously successful stationary capture."""
    ref = json.loads(path.read_text(), object_pairs_hook=unique_keys)
    if not isinstance(ref, dict) or ref.get('mode') != mode or ref.get('domain') != domain:
        raise ValueError('different mode or domain')
    if not observation_ok(ref):
        raise ValueError('failed stationary observation')
    frames = ref.get('scans')
    if (not isinstance(frames, list) or len(frames) < 5 or len(frames) != ref.get('scan_frames')
            or type(ref.get('odom_frames')) is not int or ref['odom_frames'] < 5):
        raise ValueError('incomplete stationary observation')
    angles = {str(angle): angle for angle in range(0, 360, 2)}
    scans = []
    for frame in frames:
        if (not isinstance(frame, dict) or not frame
                or any(key not in angles or type(r) not in (int, float) or not math.isfinite(r) or r <= 0
                       for key, r in frame.items())):
            raise ValueError('invalid scan bins')
        scans.append({angles[key]: r for key, r in frame.items()})
    if not visible_angles(scans):
        raise ValueError('no baseline angle has a return beyond 300 mm in 80% of frames')
    return ref.get('laser_frames'), scans


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', required=True, choices=['MOCK', 'REAL'])
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--baseline', type=Path)
    parser.add_argument('--seconds', default=5., type=float)
    parser.add_argument('--expect', choices=['00', '01', '10', '11'])
    args = parser.parse_args()
    domain = os.environ.get('ROS_DOMAIN_ID', '')
    if not domain.isascii() or not domain.isdecimal() or not 1 <= int(domain) <= 232:
        parser.error('select an explicit ROS domain')
    if args.mode == 'MOCK' and not dedicated_local_domain():
        parser.error('MOCK requires LOCALHOST, a dedicated domain (not 0 or 3) and no external ROS_STATIC_PEERS')
    if not .1 <= args.seconds <= 60:
        parser.error('choose a duration from 0.1 to 60 seconds')
    if args.baseline:
        try:
            laser_frames, before = read_baseline(args.baseline, args.mode, int(domain))
        except (OSError, ValueError, OverflowError) as exc:
            parser.error(f'invalid baseline: {exc}')
    rclpy.init(args=[])
    node = rclpy.create_node('moveit_stationary_check')
    try:
        if node.count_publishers('/clock'):
            parser.error('simulation clock detected')
        result = capture(node, args.seconds)
        if '/clock' in result['publisher_conflicts'] or node.count_publishers('/clock'):
            parser.error('simulation clock detected')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    result.update(mode=args.mode, domain=int(domain), motion_authorized=False)
    if (result['cmd_vel_publishers'] and result['cmd_vel_subscribers']
            and result['cmd_vel_publishers'] != result['cmd_vel_subscribers']):
        result['cmd_vel_type_mismatch'] = True
    if args.expect:
        result['expected'] = [bool(int(x)) for x in args.expect]
    if args.baseline:
        if not (result['signals_present'] and result['stationary'] and result['laser_frames'] == laser_frames):
            parser.error('need comparable stationary measurements in the same frame and domain')
        sampled = result.get('sampled_frames_by_angle')
        if sampled is None:
            sampled = Counter(k for row in result['scans'] for k in row)
        result['insufficient_angles_deg'] = sorted(
            k for k in visible_angles(before) if sampled.get(k, 0) < .8 * result['scan_frames'])
        result['review_angles_deg'] = lost_sectors(before, result['scans'], sampled=sampled)
    with args.output.open('x') as stream:
        json.dump(result, stream, indent=2)
    print(json.dumps({k: v for k, v in result.items() if k not in ('scans', 'sampled_frames_by_angle')}))
    if not observation_ok(result):
        raise SystemExit(1)


if __name__ == '__main__':
    main()
