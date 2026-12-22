"""Separate wheel-motion windows from settled wall observations in a saved run."""
from itertools import pairwise
from math import degrees, fsum, isfinite, pi, remainder

from .turn_report import SOURCES, turn_report


def _increments(rows, stamps):
    """Unwrap each step before summing, including turns across north."""
    angles = zip((rows['imu'][t] for t in stamps),
                 (rows['corrected'][t] for t in stamps),
                 (rows['odom'][t][0] for t in stamps))
    changes = []
    for before, after in pairwise(angles):
        delta = [remainder(b-a, 2*pi) for a, b in zip(before, after)]
        if any(abs(v) == pi for v in delta):
            raise ValueError('ambiguous half-turn in capture')
        changes.append(dict(zip(SOURCES, map(degrees, delta))))
    return changes


def _sum(changes):
    return {key: fsum(row[key] for row in changes) for key in SOURCES}


def _windows(records, segments):
    """One uninterrupted nonzero wheel run per recorded command, bracketed by rest."""
    times = [r[0] for r in records]
    if any(a >= b for a, b in pairwise(times)):
        raise ValueError('wheel receipt times must increase')
    moving = [i for i, r in enumerate(records) if any(r[4:])]
    cursor = 0
    previous_stop = times[0]
    for segment in segments:
        if (not isinstance(segment, list) or len(segment) != 3 or
                not all(type(t) in (int, float) and isfinite(t) for t in segment[:2])):
            raise ValueError('invalid command segment')
        start, stop, _ = segment
        if (not previous_stop <= start < stop <= times[-1] or cursor >= len(moving)
                or not start <= times[moving[cursor]] < stop):
            raise ValueError('missing motion or inconsistent command window')
        lo = moving[cursor]-1
        while cursor+1 < len(moving) and moving[cursor+1] == moving[cursor]+1:
            cursor += 1
        hi = moving[cursor]+1
        if lo < 0 or hi >= len(records):
            raise ValueError('motion must have zero wheel samples on both sides')
        yield lo, hi
        previous_stop = max(times[hi], stop)
        cursor += 1
    if cursor != len(moving):
        raise ValueError('unassigned wheel motion')


def analyze(capture, rows, intervals):
    """Called only after replay_audit validates matched sensor rows and phases."""
    snapshots, segments = capture.get('snapshots'), capture.get('segments')
    if (not isinstance(snapshots, list) or not isinstance(segments, list)
            or len(snapshots) != len(segments)+1):
        raise ValueError('need one initial stop and one snapshot per command')
    settled = turn_report(snapshots)
    records = [r for r in capture['data']['wheel'] if all(r[1] in m for m in rows.values())]
    stamps = [r[1] for r in records]
    changes = _increments(rows, stamps)
    stationary = []
    offset = 0
    for part in intervals:
        end = offset + part['samples']
        if part['phase'] == 'stationary':
            stationary.extend(changes[offset:end])
        offset = end
    if offset != len(changes):
        raise ValueError('inconsistent phase boundaries')
    motion = []
    for lo, hi in _windows(records, segments):
        delta = _sum(changes[lo:hi])
        motion.append(dict(seconds=(stamps[hi]-stamps[lo])*1e-9, delta_deg=delta))
    return dict(settled=settled, moving=motion,
                moving_total_deg=_sum([item['delta_deg'] for item in motion]),
                stationary_total_deg=_sum(stationary) if stationary else None,
                moving_error_deg=None, moving_reference='unavailable')
