"""Approximate SIM progress intervals from private Gazebo result.json files.

This compares world poses, not Nav2's internal pose samples or action results.
Two offsets of the 50 Hz trace approximate the 25 Hz progress checker. Each
leg starts at first motion and ends after settling (or at the failed trace's
last sample). A post-plan standstill of 10 s or longer is always counted.
"""
import argparse
import json
import math
from pathlib import Path

from .circuit import ROUTE


def _yaw(a, b):
    return abs(math.remainder(a[3] - b[3], math.tau))


def _longest(rows, radius, phase):
    anchor = rows[phase]
    longest = 0
    for row in rows[phase + 2::2]:
        elapsed = round(row[0] * 1e9) - round(anchor[0] * 1e9)
        longest = max(longest, elapsed)
        # Net displacement and shortest-angle change from the same anchor.
        # Summing jitter or alternating turns would hide a genuine stall.
        if math.dist(row[1:3], anchor[1:3]) > radius or _yaw(row, anchor) > .5:
            anchor = row
    return longest


def _segments(data):
    state, track, legs = data['state'], data['track'], data['legs']
    n = state['index']
    if (state['mode'] != 'SIM' or tuple(state['route']) != ROUTE or state['interruptions']
            or state['status'] not in ('FAILED', 'DONE') or type(n) is not int
            or not 0 <= n < len(ROUTE) or set(legs) != set(ROUTE[1:n+1])
            or (state['status'] == 'DONE' and n != len(ROUTE)-1)):
        raise ValueError('requires a single-attempt SIM circuit')
    if (any(len(r) != 5 or not all(type(v) in (float, int) and math.isfinite(v) for v in r)
            for r in track) or any(a[0] >= b[0] for a, b in zip(track, track[1:]))):
        raise ValueError('invalid world trace')
    first = 0
    for i, name in enumerate(ROUTE[1:n+2]):
        partial = i == n
        leg = legs.get(name)
        end = len(track) if partial else leg['end_sample']
        if not partial and (leg['status'] != 4 or not first < end <= len(track)):
            raise ValueError('invalid leg boundary')
        start = next((k for j, _, k in data['plans'] if i == j and first <= k < end), None)
        if start is None:
            raise ValueError('no plan for leg')
        rows = track[start:end]
        motion = next((k for k, (a, b) in enumerate(zip(rows, rows[1:]))
                       if abs(a[4]) > .001 or _yaw(a, b) > .0001), 0)
        if rows[motion][0] - rows[0][0] >= 10.:
            motion = 0
        if len(rows) - motion < 4:
            raise ValueError('insufficient samples for both phases')
        yield rows[motion:], partial
        first = end


def audit(traces):
    gaps = {.5: [], .4: []}
    count = partial = irregular = 0
    for trace in traces:
        count += 1
        for rows, incomplete in _segments(trace):
            partial += incomplete
            irregular += sum(round((b[0]-a[0])*1e9) != 20_000_000
                             for a, b in zip(rows, rows[1:]))
            for radius, samples in gaps.items():
                samples.extend(_longest(rows, radius, phase) for phase in (0, 1))
    if not count:
        raise ValueError('no SIM traces')
    return dict(source='SIM world approximation', traces=count, legs=len(gaps[.5])//2,
                partial_legs=partial, irregular_intervals=irregular,
                phases_per_leg=2, yaw_rad=.5, radii_m={
                    str(r): dict(max_gap_s=max(g)/1e9, at_or_over_10s=sum(v >= 10**10 for v in g))
                    for r, g in gaps.items()})


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('result', nargs='+', type=Path)
    try:
        report = audit(json.loads(p.read_bytes()) for p in parser.parse_args().result)
    except (OSError, ValueError, KeyError, TypeError, IndexError, OverflowError):
        parser.error('invalid or unreadable private SIM trace')
    print(json.dumps(report, allow_nan=False, indent=2))
