"""Offline comparison of LD08 returns at two independent stationary poses."""
import argparse
import json
from math import atan2, degrees, hypot

from .field import NEAR_M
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
        flanks = all(k in by_raw and NEAR_M < ranges[by_raw[k]] < 8.
                     for k in (first-1, last+1))
        yield (tuple(by_raw[k] for k in range(first, last+1)),
               dict(first=first, last=last, flanks_known=flanks))


def _recording(frames, centers):
    groups = {name: [] for name in centers}
    retained = 0
    for frame in frames:
        scan, stamp = _read(dict(frame, range_min=0., range_max=100.))
        if not scan.full_turn or scan.step > ANGLE_DEG or not frame['tick_consistent']:
            raise ValueError('expected complete turns with consistent packet ticks')
        for bins, run in raw_near_runs(frame):
            retained += len(bins)
            if len(bins) != 2:
                continue
            rays = tuple((scan.angle(i), round(1000*scan.ranges[i])) for i in bins)
            # One return can be deeper. Use the centre only to group pairs.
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


def compare(first, second, centers_mm):
    """Compare ordered journal() outputs. Even a repeated pair can be an object."""
    if not first or not second or not centers_mm:
        raise ValueError('supply two stationary journals and base_scan centres in mm')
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
    results = []
    for retained, groups in scenes:
        posts = {}
        for name, pairs in groups.items():
            repeated = sum(all(_votes(pair, scene[name]) >= MIN_FRAMES
                               for _, scene in scenes) for pair in pairs)
            posts[name] = dict(total=len(pairs), repeated=repeated,
                               unknown_flank=sum(not pair[3] for pair in pairs))
        results.append(dict(retained_near=retained, post_pairs=posts,
                            outside_pairs=retained-2*sum(map(len, groups.values()))))
    return dict(recordings=results, motion_authorized=False)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('journals', nargs=2, type=argparse.FileType('r'))
    parser.add_argument('--centers-mm', type=float, nargs=8, required=True,
                        metavar=('FR_X', 'FR_Y', 'RL_X', 'RL_Y', 'RR_X', 'RR_Y', 'FL_X', 'FL_Y'))
    args = parser.parse_args()
    names = ('front_right', 'rear_left', 'rear_right', 'front_left')
    centers = dict(zip(names, zip(args.centers_mm[::2], args.centers_mm[1::2])))
    print(json.dumps(compare(*(journal(f)[1] for f in args.journals), centers)))
