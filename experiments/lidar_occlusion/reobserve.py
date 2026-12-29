"""Offline hypotheses for stationary LDS-02 captures. No movement or clearing."""
import argparse
from collections import Counter
from dataclasses import asdict, dataclass
import json
from math import asin, atan2, ceil, cos, degrees, floor, hypot, isfinite, radians, sin
from pathlib import Path

from .field import NEAR_M
from .occlusion import EPS, Sector, wrap
from .recurring import MIN_FRAMES, _POST_BANDS_1228
from .stationary_posts import _read
from .stationary_visibility import report as visibility


@dataclass(frozen=True)
class _View:
    bearing_deg: float
    distance_m: float
    half_deg: float
    inner_m: float
    outer_m: float


def _project(angle, distance, pose, error_m, error_deg):
    """Reference laser is the origin. Pose is the other laser in that frame."""
    x, y, yaw = pose
    a = radians(angle)
    dx, dy = distance*cos(a)-x, distance*sin(a)-y
    depth = hypot(dx, dy)
    # Enclose the entire original one-degree arc in a disk about its midpoint.
    radius = 2*distance*sin(radians(.25)) + error_m
    if depth <= radius:
        return None
    return _View(wrap(degrees(atan2(dy, dx))-yaw), depth,
                 min(180., degrees(asin(radius/depth))+error_deg),
                 depth-radius, depth+radius)


def _supported(view, bins):
    """Reject any overlapping weak bin or foreground, including across ±180°."""
    if view is None or view.inner_m <= NEAR_M:
        return False
    low = ceil(view.bearing_deg-view.half_deg-.5-EPS)
    high = floor(view.bearing_deg+view.half_deg+.5+EPS)
    return all(bins.get(wrap(a), 0.) > view.outer_m for a in range(low, high+1))


def _hypotheses(offset, max_yaw, yaw_error):
    ox, oy = offset
    # Additional displacement of the off-axis laser under uncertain yaw.
    drift = 2*hypot(ox, oy)*sin(radians(yaw_error/2))
    for magnitude in range(1, max_yaw+1):
        for yaw in (magnitude, -magnitude):
            c, s = cos(radians(yaw)), sin(radians(yaw))
            yield (c*ox-s*oy-ox, s*ox+c*oy-oy, yaw), drift


def _frame(scan, view, eligible, centre):
    # Any intersecting beam cell can veto. A positive observation requires an
    # actual beam through the nominal arc, not just its uncertainty envelope.
    rays = [(scan.angle(i), r) for i, r in enumerate(scan.ranges)
            if abs(wrap(scan.angle(i)-view.bearing_deg)) <= view.half_deg+scan.step/2+EPS]
    if any(0 < r < view.inner_m or 0 < r <= NEAR_M for _, r in rays):
        return 'foreground'
    if (not eligible or not scan.minimum <= view.inner_m < view.outer_m < scan.maximum
            or not scan.covers(Sector(view.bearing_deg, view.half_deg))):
        return 'unknown'
    if not any(abs(wrap(a-view.bearing_deg)) <= centre+EPS for a, _ in rays):
        return 'unknown'
    if any(not scan.valid(r) or r >= scan.maximum for _, r in rays):
        return 'unknown'
    if any(r <= view.outer_m for _, r in rays):
        return 'target_band'
    return 'beyond'


def _measure(angle, distance, pose, error_m, error_deg, bins, scans):
    view = _project(angle, distance, pose, error_m, error_deg)
    if view is None:
        return dict(frames={'unknown': len(scans)}, reference_supported=False)
    eligible = _supported(view, bins)
    # Use only the smaller of the two projected arc halves for positive votes.
    edges = [_project(angle+side, distance, pose, 0., 0.) for side in (-.5, .5)]
    offsets = [wrap(e.bearing_deg-view.bearing_deg) if e else 0. for e in edges]
    centre = min(map(abs, offsets)) if offsets[0]*offsets[1] < 0 else 0.
    votes = Counter(_frame(scan, view, eligible, centre) for scan in scans)
    return dict(**asdict(view), reference_supported=eligible, frames=dict(votes))


def _record(capture):
    rows = capture['scans']
    summary = visibility(rows, details=True)
    if len(rows) < 2*MIN_FRAMES or summary['partial']:
        raise ValueError('need at least ten complete sweeps')
    if any(b['stamp_ns']-a['stamp_ns'] >= 180_000_000 for a, b in zip(rows, rows[1:])):
        raise ValueError('source timestamp gap')
    timing = capture.get('timing', {})
    ready = all(timing.get(k, {}).get('time_ready') is True for k in ('/scan', '/odom'))
    return summary, ready


def _support_bins(base):
    # A ~1.5° beam pitch skips many 1° bins. Compare direct-only sweeps
    # with sampled sweeps. Require repeated direct hits in both halves
    # independently, and veto even a single near echo or shorter range.
    bins = {int(a): cell['closest_direct_m'] for a, cell in base['bearings'].items()
            if cell['recurring_direct'] and not cell.get('near')
            and 5*cell['direct_only'] >= 4*cell['sampled']}
    for _, low, high, _, _ in _POST_BANDS_1228:
        for a in range(low, high+1):
            bins.pop(a, None)
    return bins


def report(capture, *, distance_m, offset_m, position_error_m, yaw_error_deg,
           bearings_deg=None, max_yaw_deg=8, second=None, relative_pose=None):
    """Compare a later, independently surveyed laser pose if supplied.

    Caller verifies stationary windows, sensor identity, common timebase and
    unchanged scene. Position error includes range and registration errors.
    All candidates are hypothetical. No inferred occupancy or path clearance.
    """
    if ((second is None) != (relative_pose is None) or len(offset_m) != 2
            or (relative_pose is not None and len(relative_pose) != 3)):
        raise ValueError('expected a pivot offset and optionally a second record with laser pose')
    numbers = (distance_m, *offset_m, position_error_m, yaw_error_deg, *(relative_pose or ()))
    if (not all(type(v) in (int, float) and isfinite(v) for v in numbers)
            or distance_m <= NEAR_M or not 0 <= position_error_m < distance_m
            or not 0 <= yaw_error_deg < 180 or type(max_yaw_deg) is not int
            or not 1 <= max_yaw_deg <= 180):
        raise ValueError('invalid target, pose or error bounds')
    base, ready = _record(capture)
    angles = base['no_direct_deg'] if bearings_deg is None else list(bearings_deg)
    if any(type(a) is not int or not -180 <= a < 180 for a in angles):
        raise ValueError('expected integer bearing bins [-180, 179]')
    bins = _support_bins(base)

    second_near = None
    if second is not None:
        summary, second_ready = _record(second)
        second_near = summary['raw_near']
        if (not ready or not second_ready or
                second['scans'][0]['stamp_ns'] <= capture['scans'][-1]['stamp_ns']):
            raise ValueError('need ordered, disjoint captures with passing scan and odom timing')
        x, y, yaw = relative_pose
        if hypot(x, y) <= position_error_m and abs(wrap(yaw)) <= yaw_error_deg:
            raise ValueError('pose change within stated errors')
        scans = [_read(r)[0] for r in second['scans']]

    targets = []
    common = None
    for angle in angles:
        candidate = measured = None
        eligible = []
        for pose, drift in _hypotheses(offset_m, max_yaw_deg, yaw_error_deg):
            view = _project(angle, distance_m, pose, position_error_m+drift, yaw_error_deg)
            if _supported(view, bins):
                eligible.append(pose[2])
                if candidate is None:
                    candidate = dict(yaw_deg=pose[2], **asdict(view))
        common = eligible if common is None else [yaw for yaw in common if yaw in eligible]
        if second is not None:
            measured = _measure(angle, distance_m, relative_pose, position_error_m,
                                yaw_error_deg, bins, scans)
        targets.append(dict(bearing_deg=angle, candidate=candidate, second=measured,
                            behind='unknown'))
    return dict(motion_authorized=False, timing_ready=ready, frames=base['frames'],
                no_direct_deg=base['no_direct_deg'], raw_near=base['raw_near'],
                second_raw_near=second_near, distance_m=distance_m,
                common_yaw_deg=common[0] if common else None,
                common_candidates_deg=common or [], targets=targets)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', type=Path)
    parser.add_argument('--distance-m', required=True, type=float)
    parser.add_argument('--offset-m', required=True, type=float, nargs=2, metavar=('X', 'Y'))
    parser.add_argument('--position-error-m', required=True, type=float)
    parser.add_argument('--yaw-error-deg', required=True, type=float)
    parser.add_argument('--max-yaw-deg', type=int, default=8)
    parser.add_argument('--bearings-deg', type=int, nargs='+')
    parser.add_argument('--second', type=Path)
    parser.add_argument('--relative-pose', type=float, nargs=3, metavar=('X', 'Y', 'YAW'))
    options = vars(parser.parse_args())
    for key in ('capture', 'second'):
        if options[key] is not None:
            options[key] = json.loads(options[key].read_text())
    print(json.dumps(report(**options), allow_nan=False))
