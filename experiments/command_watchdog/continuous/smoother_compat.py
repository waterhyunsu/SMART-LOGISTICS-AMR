"""Offline audit of D's sim_trace.csv against Session's speed and stamp checks.

Only an upstream *stop* can explain a final substep. Never output a velocity,
renew a stamp, or infer stop evidence from a trace of downstream commands.
"""

import argparse
import csv
from dataclasses import dataclass
from enum import Enum
import json
import math
from pathlib import Path
import re


def _in_bounds(v, w):
    return (all(type(x) in (int, float) for x in (v, w))
            and 0 <= v <= .03 and abs(w) <= .10)


def _substep(v, w):
    return 0 < v < .01 or 0 < abs(w) < .01


def _slowing(v0, w0, v, w):
    # Both magnitudes must be non-increasing, with no reversal or restart.
    return (0 <= v <= v0 and min(0, w0) <= w <= max(0, w0)
            and (v < v0 or abs(w) < abs(w0)))


@dataclass(frozen=True)
class Observation:
    """A planar command after independent goal, publisher and axis validation."""

    goal: bytes
    gid: bytes
    stamp_ns: int
    wall_ns: int
    mono_ns: int
    v: float
    w: float


class StopAction(Enum):
    INVALIDATE = 'invalidate'
    REVOKE = 'revoke'


def assess_tail(previous, upstream_zero, current, *, goal, upstream_gid, checked_gid):
    """Compare a suspect downstream sample with the original stop request.

    A diagnostic for incompatible samples only. In both cases immediately
    stop. A verified upstream zero should already trigger revocation without
    waiting for a downstream callback. This cannot confirm a physical stop.
    """
    fail = StopAction.INVALIDATE
    if (type(goal) is not bytes or len(goal) != 16 or not any(goal)
            or any(type(g) is not bytes or len(g) not in (16, 24) or not any(g)
                   for g in (upstream_gid, checked_gid))
            or upstream_gid == checked_gid):
        return fail
    for cmd, gid in ((previous, checked_gid), (upstream_zero, upstream_gid),
                     (current, checked_gid)):
        if (not isinstance(cmd, Observation)
                or type(cmd.goal) is not bytes or type(cmd.gid) is not bytes
                or cmd.goal != goal or cmd.gid != gid
                or not _in_bounds(cmd.v, cmd.w)
                or any(type(t) is not int or t <= 0
                       for t in (cmd.stamp_ns, cmd.wall_ns, cmd.mono_ns))
                or not 0 <= cmd.wall_ns - cmd.stamp_ns < 150_000_000):
            return fail
    if ((upstream_zero.v, upstream_zero.w) != (0, 0)
            or current.stamp_ns != upstream_zero.stamp_ns
            or previous.stamp_ns > current.stamp_ns
            or not _slowing(previous.v, previous.w, current.v, current.w)):
        return fail
    # A first substep may have a fresh stamp. Subsequent same-stamp samples
    # may arrive after that first substep, never before the source zero.
    first, second = (previous, upstream_zero) if previous.stamp_ns < current.stamp_ns else (
        upstream_zero, previous)
    for before, after in ((first, second), (second, current), (first, current)):
        elapsed = after.mono_ns - before.mono_ns
        wall_elapsed = after.wall_ns - before.wall_ns
        if (elapsed <= 0 or wall_elapsed <= 0 or abs(wall_elapsed - elapsed) > 30_000_000
                or elapsed + before.wall_ns - before.stamp_ns >= 200_000_000):
            return fail
    return StopAction.REVOKE


def audit(rows):
    """Aggregate comparison only. Input has neither UUID nor upstream timing."""
    counts = dict(checked=0, terminal=0, missing_gid=0, outside_field_limits=0,
                  substep_within_limits=0, regressing_stamp=0, repeated_stamp=0,
                  repeated_decelerating=0)
    source = csv.reader(rows, strict=True)
    if next(source, None) != ['topic', 'received', 'stamp_ns', 'v', 'w', 'status', 'publisher']:
        raise ValueError('expected sim_trace header')
    previous = None
    last_received = 0
    for topic, received, stamp, v, w, status, gid in source:
        received, stamp, v, w = float(received), int(stamp), float(v), float(w)
        if (not all(math.isfinite(x) for x in (received, v, w))
                or received <= 0 or received < last_received):
            raise ValueError('invalid timing or velocity')
        last_received = received
        if topic == 'terminal':
            if (stamp, v, w, gid) != (0, 0, 0, '') or status not in ('4', '5', '6'):
                raise ValueError('invalid terminal observation')
            counts['terminal'] += 1
            continue  # trailing commands still belong in the comparison
        if (topic != 'checked' or status or stamp <= 0
                or (gid and (not re.fullmatch('[a-f0-9]{32}(?:[a-f0-9]{16})?', gid)
                             or not int(gid, 16)))):
            raise ValueError('invalid command observation')
        counts['checked'] += 1
        counts['missing_gid'] += not gid
        if not _in_bounds(v, w):
            counts['outside_field_limits'] += 1
        elif _substep(v, w):
            counts['substep_within_limits'] += 1
        if previous:
            old_stamp, old_v, old_w = previous
            counts['regressing_stamp'] += stamp < old_stamp
            if stamp == old_stamp:
                counts['repeated_stamp'] += 1
                counts['repeated_decelerating'] += _slowing(old_v, old_w, v, w)
        previous = stamp, v, w
    if not counts['checked']:
        raise ValueError('no command observations')
    return counts


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('traces', type=Path, nargs='+')
    args = parser.parse_args()
    results = []
    for path in args.traces:
        try:
            with path.open(encoding='utf-8', newline='') as rows:
                results.append(audit(rows))
        except (OSError, ValueError, csv.Error):
            parser.error('invalid or unreadable sim_trace input')
    print(json.dumps(dict(motion_authorized=False, traces=results)))


if __name__ == '__main__':
    main()
