"""Offline second laser viewpoints for near swept intervals. No motion API."""
import argparse
import json
from math import asin, atan2, ceil, cos, degrees, hypot, isfinite, radians, sin
from pathlib import Path

from .field import NEAR_M
from .occlusion import wrap
from .recurring import _POST_BANDS_1228
from .stationary_posts import _read
from .reobserve import _View, _record, _support_bins, _supported
from .swept_shadow import report as sweep


def _tiles(angle, interval, position_error_m, yaw_error_deg):
    """Cover the sector with disks, with <= 1 cm of radial span per disk."""
    first, last = interval
    n = max(1, ceil((last-first)/.01))
    step = (last-first)/n
    chord = 2*sin(radians(min(180., .5+yaw_error_deg)/2))
    c, s = cos(radians(angle)), sin(radians(angle))
    for i in range(n):
        centre = first+(i+.5)*step
        # Travel first around an arc of radius centre and then along a ray.
        yield centre*c, centre*s, position_error_m+centre*chord+step/2


def _project_disk(tile, pose, yaw_error_deg):
    """pose is the later laser frame expressed in the original laser frame."""
    x, y, radius = tile
    dx, dy = x-pose[0], y-pose[1]
    distance = hypot(dx, dy)
    if distance <= radius:
        return None
    return _View(wrap(degrees(atan2(dy, dx))-pose[2]), distance,
                 min(180., degrees(asin(radius/distance))+yaw_error_deg),
                 distance-radius, distance+radius)


def _grid():
    # No orientation change. These are sensor origins, not chassis goals.
    for mm in range(25, 601, 25):
        for a in range(-180, 180, 5):
            yield (mm/1000*cos(radians(a)), mm/1000*sin(radians(a)), 0.)


def _unsupported(regions, pose, error, bins):
    return [a for a, tiles in regions.items()
            if not all(_supported(_project_disk(tile, pose, error), bins) for tile in tiles)]


def _inside_disk(bearing, depth, center, distance, radius, yaw_error_deg):
    # Shortest distance to the disk center over the allowed yaw range.
    gap = max(0., abs(wrap(bearing-center))-yaw_error_deg)
    squared = (depth-distance)**2 + 4*depth*distance*sin(radians(gap)/2)**2
    return squared <= radius**2


def _return_frames(regions, pose, yaw_error_deg, scans):
    """Count frames with a direct endpoint inside the projected uncertainty envelope.

    A missing beam, a shorter foreground or a post can all veto support. None of
    these proves a return at the target. Count actual ray endpoints separately,
    at most once per source bearing per frame, never as an obstacle identity.
    """
    disks = {a: [(hypot(x-pose[0], y-pose[1]),
                  degrees(atan2(y-pose[1], x-pose[0]))-pose[2], radius)
                 for x, y, radius in tiles] for a, tiles in regions.items()}
    limit = max((d+r for group in disks.values() for d, _, r in group), default=0.)
    posts = {a for _, lo, hi, _, _ in _POST_BANDS_1228 for a in range(lo, hi+1)}
    counts = {str(a): 0 for a in disks}
    if limit <= NEAR_M:
        return counts
    for row in scans:
        scan, _ = _read(row)
        rays = [(wrap(scan.angle(i)), r) for i, r in enumerate(scan.ranges)
                if NEAR_M < r <= limit and scan.minimum <= r < scan.maximum
                and round(wrap(scan.angle(i))) not in posts]
        if not rays:
            continue
        for a, group in disks.items():
            if any(_inside_disk(b, r, center, d, radius, yaw_error_deg)
                   for d, center, radius in group for b, r in rays if abs(r-d) <= radius):
                counts[str(a)] += 1
    return counts


def _search(regions, profiles, position_error_m, yaw_error_deg):
    # A pose must work in *each* record. A strong ray in one record cannot
    # replace absent or obstructed support in another.
    if not regions:
        return None
    for pose in _grid():
        if hypot(*pose[:2]) <= position_error_m:
            continue
        if all(_supported(_project_disk(tile, pose, yaw_error_deg), bins)
               for _, bins in profiles for tiles in regions.values() for tile in tiles):
            return dict(laser_xy_m=pose[:2], baseline_m=hypot(*pose[:2]))
    return None


def _check_later(earlier, later):
    if later['scans'][0]['stamp_ns'] <= earlier['scans'][-1]['stamp_ns']:
        raise ValueError('expected ordered, disjoint stationary windows')


def report(capture, *, repeat=(), second=None, relative_pose=None,
           position_error_m=.02, yaw_error_deg=.5, radius_m=.22, offset_m=(-.064, 0.)):
    """Assume surveyed stationary inputs and unchanged scene and mounting.

    repeat contains additional original-view windows at the same pose. Both
    the position and yaw error budgets are applied to the original geometry
    and again to the relative transform. The grid uses the first viewpoint's
    angular profile as a hypothesis only. A second observation uses its own
    returns. Neither estimates free space between rays or enables a drive.
    """
    if (second is None) != (relative_pose is None):
        raise ValueError('expected second recording and measured laser pose together')
    originals = [capture, *repeat]
    for item in originals + ([] if second is None else [second]):
        if (item.get('replay') or item.get('source') == 'OFFLINE_REPLAY'
                or item.get('motion_authorized', False) is not False):
            raise ValueError('expected stationary non-replay records')
    profiles = []
    for index, item in enumerate(originals):
        ref = sweep(item, position_error_m=position_error_m, yaw_error_deg=yaw_error_deg,
                    radius_m=radius_m, offset_m=offset_m, details=True)
        if not ref['timing_ready']:
            raise ValueError('expected passing scan and odom timing')
        if index:
            _check_later(originals[index-1], item)
        # Sweep details omit strong bins. Use the full visibility profile.
        profiles.append((ref, _support_bins(_record(item)[0])))
    result = dict(motion_authorized=False, real_evidence=False,
                  clearance='unknown', behind='unknown',
                  raw_near=[r['raw_near'] for r, _ in profiles],
                  model=profiles[0][0]['model'], second_raw_near=None)
    other = None
    if second is not None:
        if (not isinstance(relative_pose, (list, tuple)) or len(relative_pose) != 3
                or not all(type(v) in (int, float) and isfinite(v) for v in relative_pose)
                or hypot(*relative_pose[:2]) <= position_error_m):
            raise ValueError('need a measured translation beyond the stated uncertainty')
        summary, ready = _record(second)
        if not ready:
            raise ValueError('expected passing scan and odom timing')
        _check_later(originals[-1], second)
        other = _support_bins(summary)
        result['second_raw_near'] = summary['raw_near']

    for side in ('forward', 'reverse'):
        # Geometry is identical across windows. Use every angle flagged in
        # any record and test its entire near interval against every profile.
        regions = {}
        for ref, _ in profiles:
            for a in ref[side]['new_near_deg']:
                interval = ref['bearings'][str(a)][side]['new_near_m']
                regions[a] = tuple(_tiles(a, interval, position_error_m, yaw_error_deg))
        result[side] = dict(
            target_deg=sorted(regions),
            hypothetical=_search(regions, profiles, position_error_m, yaw_error_deg),
            second_return_frames=(None if other is None else
                                  _return_frames(regions, relative_pose, yaw_error_deg,
                                                 second['scans'])),
            second_unsupported_deg=(None if other is None else
                                    sorted(_unsupported(regions, relative_pose, yaw_error_deg, other))))
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', type=Path)
    parser.add_argument('--repeat', type=Path, action='append', default=[])
    parser.add_argument('--second', type=Path)
    parser.add_argument('--relative-pose', nargs=3, type=float, metavar=('X', 'Y', 'YAW'))
    parser.add_argument('--radius-m', type=float, default=.22)
    parser.add_argument('--offset-m', type=float, nargs=2, default=(-.064, 0.), metavar=('X', 'Y'))
    parser.add_argument('--position-error-m', type=float, default=.02)
    parser.add_argument('--yaw-error-deg', type=float, default=.5)
    options = vars(parser.parse_args())
    options['repeat'] = [json.loads(p.read_text()) for p in options['repeat']]
    for name in ('capture', 'second'):
        if options[name] is not None:
            options[name] = json.loads(options[name].read_text())
    print(json.dumps(report(**options), allow_nan=False))
