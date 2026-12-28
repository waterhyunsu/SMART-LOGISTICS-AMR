"""Offline evidence from independently verified stationary LDS-02 windows.

The caller checks sensor identity, timestamps and posture. Do not feed this
analysis into control: an observed endpoint is not a clearance measurement.
"""
from collections import Counter, defaultdict
from dataclasses import dataclass
from math import atan2, cos, degrees, floor, hypot, isfinite, radians, remainder, sin
from statistics import median

from .field import NEAR_M, profile


def _rays(msg):
    if msg.header.frame_id != 'base_scan':
        raise ValueError('expected base_scan')
    profile(msg)  # Same geometry checks; keep every original echo, not bin minima.
    for i, r in enumerate(msg.ranges):
        if isfinite(r) and r > 0 and msg.range_min <= r <= msg.range_max:
            yield msg.angle_min + i * msg.angle_increment, r


@dataclass(frozen=True)
class Change:
    cell: tuple[int, int]
    frames: int
    status: str


def _cells(seq):
    hits = Counter()
    beyond = Counter()
    angles = defaultdict(set)
    for msg in seq:
        close, closest = set(), {}
        for a, r in _rays(msg):
            degree = round(degrees(a)) % 360
            closest[degree] = min(closest.get(degree, r), r)
            if r < .8:
                cell = floor(r*cos(a)/.05), floor(r*sin(a)/.05)
                close.add(cell)
                angles[cell].add(degree)
        hits.update(close)
        beyond.update(a for a, r in closest.items() if .9 <= r <= 6.)
    return hits, beyond, angles


def changed_cells(before, during, after):
    """Describe changes in 5 cm cells at one pose. No object ID or ray removal."""
    if min(map(len, (before, during, after))) < 5:
        raise ValueError('need at least five scans per window')
    left, pre, _ = _cells(before)
    hits, _, angles = _cells(during)
    right, post, _ = _cells(after)

    def sampled(far, size, x, y):
        # The cell centre may be several degrees away from a close beam.
        return all(far[a] >= .5 * size
                   for a in angles[x, y])

    result = []
    for (x, y), count in sorted(hits.items()):
        # Adjacent cells can contain the same edge when the beam grid shifts.
        nearby = [(x+i, y+j) for i in (-1, 0, 1) for j in (-1, 0, 1)]
        if any(left[k] for k in nearby):
            continue
        status = 'unknown'
        if count >= 2 and sampled(pre, len(before), x, y):
            if right[x, y] >= .8 * len(after):
                status = 'persistent'
            elif not any(right[k] for k in nearby) and sampled(post, len(after), x, y):
                status = 'temporary'
        result.append(Change((x, y), count, status))
    return result


@dataclass(frozen=True)
class EndpointEvidence:
    frames: int
    median_m: float | None


def reobserved(scans, yaw_deg, bearing_deg, *, laser_x_m=-.064):
    """Count frames with actual distant endpoints in a prior 2° sector.

    Pure rotation about base_footprint, level laser on its x axis, independent
    heading estimate. This does not reconstruct the original line of sight.
    """
    if not all(map(isfinite, (yaw_deg, bearing_deg, laser_x_m))):
        raise ValueError('nonfinite transform')
    t = radians(yaw_deg)
    dx, dy = laser_x_m*(cos(t)-1), laser_x_m*sin(t)
    distances = []
    for msg in scans:
        hits = []
        for a, r in _rays(msg):
            if NEAR_M < r <= 6.:
                x, y = r*cos(a+t)+dx, r*sin(a+t)+dy
                if abs(remainder(degrees(atan2(y, x))-bearing_deg, 360.)) < 1.:
                    hits.append(hypot(x, y))
        if hits:
            distances.append(min(hits))
    return EndpointEvidence(len(distances), median(distances) if distances else None)


def revisit_disk(scan, *, laser_xy, target_xy, radius_m, uncertainty_m, shadows):
    """Offline only. Target and measured laser origin are in one fixed frame.

    Require a direct ray through the uncertainty-eroded disk and check
    foreground returns over its expanded angular span. A witnessed sample
    is not a clearance decision for the whole disk or for a moving robot.
    """
    from math import asin
    from .occlusion import Sector, wrap, Reading

    x, y = target_xy
    lx, ly = laser_xy
    if not all(map(isfinite, (x, y, lx, ly, radius_m, uncertainty_m))) or not (
            0 <= uncertainty_m < radius_m):
        raise ValueError('invalid target or registration error')
    dx, dy = x-lx, y-ly
    distance = hypot(dx, dy)
    outer = radius_m + uncertainty_m
    if distance-outer < scan.minimum or distance+outer >= scan.maximum or distance <= outer:
        return Reading('unknown', None)
    bearing = wrap(degrees(atan2(dy, dx))-scan.yaw)
    span = Sector(bearing, degrees(asin(outer/distance)))
    inner = degrees(asin((radius_m-uncertainty_m)/distance))
    samples = [(abs(wrap(scan.angle(i)-bearing)), r)
               for i, r in enumerate(scan.ranges)
               if abs(wrap(scan.angle(i)-bearing)) <= span.half+scan.step/2]
    nearest = min((r for _, r in samples if 0 < r <= distance+outer), default=None)
    if nearest is not None:
        return Reading('obstacle', nearest)
    if (not scan.covers(span) or any(span.overlaps(s) for s in shadows)
            or not any(a <= inner for a, _ in samples)
            or not all(scan.valid(r) for _, r in samples)):
        return Reading('unknown', None)
    return Reading('observed', min(r for _, r in samples))
