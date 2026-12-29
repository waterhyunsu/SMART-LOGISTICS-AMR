"""Offline stationary_amcl capture replay. One session per file, no DDS."""
import argparse
from bisect import bisect_left
from collections import Counter
from dataclasses import replace
import json
from math import degrees, nan
from pathlib import Path
import struct
import subprocess

from .field import NEAR_M
from .motion_fusion import MotionFusion, Pose
from .stationary_posts import _read


def _split(rows, audit, profile):
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import LaserScan

    data = bytearray()
    for row in rows:
        msg = LaserScan()
        msg.header.frame_id = row.get('frame_id', 'base_scan')
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(row['stamp_ns'], 10**9)
        for key in ('range_min', 'range_max', 'angle_min', 'angle_increment'):
            setattr(msg, key, float(row[key]))
        msg.ranges = [nan if r is None else float(r) for r in row['ranges']]
        msg.angle_max = row.get('angle_max', msg.angle_min+(len(msg.ranges)-1)*msg.angle_increment)
        msg.time_increment = float(row.get('time_increment', 0.))
        msg.scan_time = float(row.get('scan_time', 0.))
        packet = serialize_message(msg)
        data.extend(struct.pack('<I', len(packet)))
        data.extend(packet)
    out = subprocess.run([audit, '--split', profile], input=data, stdout=subprocess.PIPE,
                         check=True, timeout=30)
    return [json.loads(line) for line in out.stdout.splitlines()]


def _hide(scan, indices):
    depths = list(scan.ranges)
    for i in indices:
        depths[i] = nan
    return replace(scan, ranges=tuple(depths))


def replay(data, *, audit=None, profile=None):
    rows, odom = data['scans'], data['odometry']
    times = [a for a, *_ in odom]
    stamps = [row['stamp_ns'] for row in rows]
    for series in (times, stamps):
        if (not series or any(type(t) is not int or t <= 0 for t in series)
                or any(a >= b for a, b in zip(series, series[1:]))):
            raise ValueError('empty or unordered capture')
    if (audit is None) != (profile is None):
        raise ValueError('supply both audit executable and profile')
    masks = _split(rows, audit, profile) if profile is not None else [None]*len(rows)
    fusion = MotionFusion()
    counts = Counter()
    for row, mask in zip(rows, masks, strict=True):
        body, stamp = _read(row)
        view = body
        if mask is not None:
            if mask['stamp_ns'] != stamp or mask['motion_authorized'] is not False:
                raise ValueError('unexpected audit response')
            view = _hide(body, mask['masked'])
            body = _hide(body, mask['self'])
            counts['self_points'] += len(mask['self'])
        counts['near_frames'] += any(0 < d <= NEAR_M for d in body.ranges)
        dt = row.get('time_increment', 0.)
        end = stamp + round(dt*(len(body.ranges)-1)*1e9)
        i, j = bisect_left(times, stamp), bisect_left(times, end)
        if stamp < times[0] or j == len(times):
            counts['no_odom'] += 1
            continue
        poses = [Pose((a-times[0])/1e9, x, y, degrees(yaw))
                 for a, x, y, yaw in odom[max(0, i-1):j+1]]
        t = (stamp-times[0])/1e9
        now = t+dt*(len(body.ranges)-1)
        fusion.add(body, t, poses, time_increment_s=dt, now_s=now, visibility_scan=view)
        report = fusion.report(now_s=now)
        counts[report['state']] += 1
        counts['turn_candidates'] += report['turn_deg'] is not None
    return dict(frames=len(rows), counts=dict(counts), motion_authorized=False)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', nargs='+', type=Path)
    parser.add_argument('--audit', type=Path)
    parser.add_argument('--profile', type=Path)
    args = parser.parse_args()
    for path in args.capture:
        print(json.dumps(replay(json.loads(path.read_text()), audit=args.audit,
                                profile=args.profile)))
