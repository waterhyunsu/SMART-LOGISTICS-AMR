"""Audit the compact Dec 28 stationary capture offline. Never grants motion.

rows maps header nanoseconds to w=[ticks L,R,velocity L,R], i=IMU yaw,
c=corrected yaw and o=[x,y,v,w]. scans contains only rounded [degree,mm]
pairs up to 300 mm. Missing rays and duplicate ROS messages cannot be
reconstructed from this format. Do not publish the source capture.
"""
from collections import Counter
import json
import math
from pathlib import Path

from experiments.lidar_occlusion.recurring import post_label_mm_1228


def _unique(items):
    result = dict(items)
    if len(result) != len(items):
        raise ValueError('duplicate field or stamp')
    return result


def _numbers(values, count):
    if (not isinstance(values, list) or len(values) != count or
            any(type(x) not in (int, float) or not math.isfinite(x) for x in values)):
        raise ValueError('invalid stationary observation')


def audit(data):
    rows, scans = data['rows'], data['scans']
    if not isinstance(rows, dict) or not isinstance(scans, list):
        raise ValueError('invalid capture')
    counts, labels = Counter(), Counter()
    last_stamp = 0
    previous = None
    ticks = []
    max_gap = 0
    for stamp, row in rows.items():
        t = int(stamp)
        if str(t) != stamp or t <= last_stamp or not isinstance(row, dict):
            raise ValueError('invalid or unordered stamp')
        last_stamp = t
        if not row or row.keys() - set('wico'):
            raise ValueError('unexpected observation')
        for key, value in row.items():
            _numbers(value if key in 'wo' else [value], 4 if key in 'wo' else 1)
        if 'w' in row:
            if any(type(x) is not int for x in row['w'][:2]):
                raise ValueError('invalid ticks')
            ticks.append(row['w'][:2])
            counts['wheel_motion'] += any(row['w'][2:])
        if len(row) != 4:
            counts['incomplete'] += 1
            previous = None
            continue
        counts['matched'] += 1
        if previous is not None:
            time0, old = previous
            elapsed = t - time0
            max_gap = max(max_gap, elapsed)
            if elapsed >= 60_000_000:
                counts['excluded_gaps'] += 1
            else:
                dt = elapsed * 1e-9
                v, w = row['o'][2:]
                predicted = (sum(row['w'][:2]) - sum(old['w'][:2])) * math.pi * .033 / 4096 / dt
                yaw_rate = math.remainder(row['c'] - old['c'], math.tau) / dt
                counts['pairs'] += 1
                counts['nonzero_linear'] += abs(v) > 1e-6
                counts['nonzero_angular'] += abs(w) > 1e-6
                counts['linear_mismatch'] += abs(v - predicted) > 1e-5
                counts['angular_mismatch'] += abs(w - yaw_rate) > 1e-5
        previous = t, row
    if not counts['pairs'] or not scans:
        raise ValueError('no usable pairs or scans')
    for scan in scans:
        if not isinstance(scan, list):
            raise ValueError('invalid scan')
        counts['no_near_echo'] += not scan
        for point in scan:
            _numbers(point, 2)
            angle, mm = point
            if (type(angle) is not int or type(mm) is not int or
                    not -180 <= angle <= 180 or not 0 < mm <= 300):
                raise ValueError('invalid near return')
            labels[post_label_mm_1228(angle, mm) or 'unclassified'] += 1
    return dict(counts=counts, max_pair_gap_ms=max_gap / 1e6,
                encoder_span=[max(axis) - min(axis) for axis in zip(*ticks)],
                scans=len(scans), near_returns=labels, occluded_view='unknown', authorized=False)


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', type=Path)
    with parser.parse_args().capture.open() as source:
        print(json.dumps(audit(json.load(source, object_pairs_hook=_unique)), sort_keys=True))
