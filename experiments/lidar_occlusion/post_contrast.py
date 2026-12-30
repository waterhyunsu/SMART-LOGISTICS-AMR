"""Offline comparison of LD08 returns at two independent stationary poses."""
import argparse
import json
from math import atan2, cos, degrees, hypot, isfinite, radians, sin, sqrt

from .field import MAX_M, MIN_M, NEAR_M
from .occlusion import wrap
from .ray_timing import journal
from .recurring import ANGLE_DEG, MIN_FRAMES, RANGE_M
from .stationary_posts import _read


def raw_near_runs(frame):
    """Never bridge missing source indices or cross a turn boundary."""
    ranges = frame['ranges']
    by_raw = {k: i for i, k in enumerate(frame['raw_index']) if k is not None}
    near = {k for k, i in by_raw.items() if 0 < ranges[i] <= NEAR_M}
    for first in sorted(near):
        if first-1 in near:
            continue
        last = first
        while last+1 in near:
            last += 1
        flanks = all(k in by_raw and NEAR_M < ranges[by_raw[k]] < MAX_M
                     for k in (first-1, last+1))
        yield (tuple(by_raw[k] for k in range(first, last+1)),
               dict(first=first, last=last, flanks_known=flanks))


def _bare_overlap(a, d, step, bearing, radius, flat_mm):
    """Compare the reported cell to a bare hex post, without inferring identity.

    The nearest bearing lies on the cell edge facing the centre (or inside).
    Project the centre onto that ray and clamp depth to the LDS-02 ±10 mm band.
    SW / sqrt(3) encloses a regular hexagon in any orientation.
    """
    delta = radians(max(0., abs(wrap(a-bearing))-step/2))
    along = radius*cos(delta)
    nearest = min(d+10., max(d-10., along))
    return hypot(along-nearest, radius*sin(delta)) <= flat_mm/sqrt(3.)


def _survey(runs, center, flat_mm):
    angle, radius = center
    x, y = radius*cos(radians(angle)), radius*sin(radians(angle))
    points = below = overlap = 0
    farthest = None
    for _, rays, step, _ in runs:
        for a, d in rays:
            points += 1
            if d < round(1000*MIN_M):
                below += 1
            elif _bare_overlap(a, d, step, angle, radius, flat_mm):
                overlap += 1
            else:
                dx, dy = d*cos(radians(a))-x, d*sin(radians(a))-y
                offset = hypot(dx, dy)
                if farthest is None or offset > farthest['offset_mm']:
                    farthest = dict(range_mm=d, dx_mm=dx, dy_mm=dy, offset_mm=offset)
    return dict(frames=len({t for t, *_ in runs}), points=points, below_min=below,
                bare_overlap=overlap, off_bare=points-below-overlap,
                farthest_off_bare=farthest)


def _recording(frames, centers):
    groups = {name: [] for name in centers}
    retained = 0
    for frame in frames:
        scan, stamp = _read(dict(frame, range_min=0., range_max=100.))
        if not scan.full_turn or scan.step > ANGLE_DEG or not frame['tick_consistent']:
            raise ValueError('expected complete turns with consistent packet ticks')
        for bins, run in raw_near_runs(frame):
            retained += len(bins)
            rays = tuple((scan.angle(i), round(1000*scan.ranges[i])) for i in bins)
            # One return can be deeper. Use the centre only to group runs.
            names = [name for name, (angle, mm) in centers.items()
                     if all(abs(wrap(a-angle)) <= 2*ANGLE_DEG+scan.step/2 for a, _ in rays)
                     and any(abs(d-mm) <= RANGE_M*1000 for _, d in rays)]
            if len(names) == 1:
                groups[names[0]].append((stamp, rays, scan.step, run['flanks_known']))
    return retained, groups


def _votes(pair, samples):
    """Both binned bearings must overlap in source order. One vote per turn."""
    _, rays, step, _ = pair
    return len({stamp for stamp, other, width, _ in samples
                if all(abs(wrap(a-b)) <= (step+width)/2 and abs(d-e) <= 1
                       for (a, d), (b, e) in zip(rays, other))})


def compare(first, second, centers_mm, *, flat_mm=None):
    """Compare ordered journal() outputs. Even a repeated pair can be an object."""
    if not first or not second or not centers_mm:
        raise ValueError('supply two stationary journals and base_scan centres in mm')
    if flat_mm is not None and not (isfinite(flat_mm) and flat_mm > 0):
        raise ValueError('expected a positive width across flats in mm')
    previous = 0
    for frames in (first, second):
        for frame in frames:
            if frame['stamp_ns'] <= previous:
                raise ValueError('unordered or overlapping journals')
            previous = frame['stamp_ns']
    centers = {name: (degrees(atan2(y, x)), hypot(x, y))
               for name, (x, y) in centers_mm.items()}
    if not all(0 < mm <= 300 for _, mm in centers.values()):
        raise ValueError('invalid centre in mm')
    scenes = [_recording(frames, centers) for frames in (first, second)]
    pairs = [{name: [run for run in runs if len(run[1]) == 2]
              for name, runs in groups.items()} for _, groups in scenes]
    results = []
    for (retained, groups), scene in zip(scenes, pairs):
        posts = {}
        for name, samples in scene.items():
            repeated = sum(all(_votes(pair, other[name]) >= MIN_FRAMES
                               for other in pairs) for pair in samples)
            posts[name] = dict(total=len(samples), repeated=repeated,
                               unknown_flank=sum(not pair[3] for pair in samples))
        result = dict(retained_near=retained, post_pairs=posts,
                      outside_pairs=retained-2*sum(map(len, scene.values())))
        if flat_mm is not None:
            survey = {name: _survey(runs, centers[name], flat_mm)
                      for name, runs in groups.items()}
            result.update(post_runs=survey,
                          outside_runs=retained-sum(s['points'] for s in survey.values()))
        results.append(result)
    return dict(recordings=results, motion_authorized=False)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('journals', nargs=2, type=argparse.FileType('r'))
    parser.add_argument('--flat-mm', type=float, help='width across flats of the bare hex posts')
    parser.add_argument('--centers-mm', type=float, nargs=8, required=True,
                        metavar=('FR_X', 'FR_Y', 'RL_X', 'RL_Y', 'RR_X', 'RR_Y', 'FL_X', 'FL_Y'))
    args = parser.parse_args()
    names = ('front_right', 'rear_left', 'rear_right', 'front_left')
    centers = dict(zip(names, zip(args.centers_mm[::2], args.centers_mm[1::2])))
    print(json.dumps(compare(*(journal(f)[1] for f in args.journals), centers,
                             flat_mm=args.flat_mm), allow_nan=False))
