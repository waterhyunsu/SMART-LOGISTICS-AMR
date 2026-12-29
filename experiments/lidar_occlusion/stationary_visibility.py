"""Offline observability of one stationary LDS-02 capture, in the laser frame.

Each one-degree bin counts one vote per sweep for each kind of raw evidence.
No interpolation, cross-pose accumulation, map lookup or obstacle clearing.
The caller checks stationarity and sensor identity before comparing scans.
"""
from collections import Counter, defaultdict
from math import isfinite

from .field import NEAR_M
from .occlusion import wrap
from .recurring import _POST_BANDS_1228, post_label_mm_1228
from .stationary_posts import _read, _repeated


def report(scans, *, details=False):
    """Input is Capture.finish()['scans'] from the PC stationary AMCL recorder.

    Direct means a finite, in-range return farther than 30 cm. The direction
    of a sampled ray is rounded, so a return in a post bin never proves that
    the line of sight through the post itself, or its whole bin, was clear.
    """
    rows = list(scans)
    if not rows:
        raise ValueError('expected a stationary capture')
    samples = {a: Counter() for a in range(-180, 180)}
    direct = defaultdict(set)
    closest = {}
    totals = Counter()
    previous = 0
    for frame, row in enumerate(rows):
        scan, stamp = _read(row)
        if not stamp or stamp <= previous:
            raise ValueError('expected increasing source timestamps')
        previous = stamp
        complete = scan.step <= 2 and len(scan.ranges)*scan.step >= 355
        totals['partial'] += not complete
        bins = defaultdict(set)
        for i, r in enumerate(scan.ranges):
            if isinstance(r, bool) or not isinstance(r, (int, float)):
                raise ValueError('expected range in metres')
            a = round(wrap(scan.angle(i)))
            label = post_label_mm_1228(a, round(1000*r)) if 0 < r <= NEAR_M else None
            key = -180 if a == 180 else a
            if 0 < r <= NEAR_M:
                # Even below range_min, keep the near veto. Never replace
                # a narrow hit by a longer return in the same angular bin.
                kind = 'candidate' if label else 'other_near'
                totals[kind] += 1
            elif isfinite(r) and r > NEAR_M and scan.minimum <= r < scan.maximum:
                kind = 'direct'
                closest[key] = min(closest.get(key, r), r)
            else:
                kind = 'missing'
            bins[key].add(kind)
        for a, flags in bins.items():
            c = samples[a]
            c['sampled'] += 1
            c.update(flags)
            if flags & {'candidate', 'other_near'}:
                c['near'] += 1
                c['mixed_depth'] += 'direct' in flags
            if 'direct' in flags and complete:
                direct[a].add(frame)
            c['direct_only'] += flags == {'direct'}

    sectors = defaultdict(set)
    for name, lo, hi, _, _ in _POST_BANDS_1228:
        sectors[name].update(range(lo, hi+1))
    regions = {}
    for name, angles in sectors.items():
        region = sorted(angles)
        regions[name] = {
            'no_direct_deg': [a for a in region if not samples[a]['direct']],
            'direct_frames': {str(a): samples[a]['direct'] for a in region},
            'recurring_direct_deg': [a for a in region if _repeated(direct[a], len(rows)//2)],
            'other_near_deg': [a for a in region if samples[a]['other_near']],
            'behind': 'unknown',
        }

    states, all_bins = Counter(), {}
    for a, counts in samples.items():
        if not counts['sampled']:
            state = 'unsampled'
        elif not counts['direct']:
            state = 'near_without_direct' if counts['near'] else 'missing_only'
        elif counts['direct_only'] < len(rows):
            state = 'intermittent'
        else:
            state = 'direct_only'
        states[state] += 1
        if details:
            all_bins[str(a)] = dict(counts, state=state, unsampled=len(rows)-counts['sampled'],
                                    recurring_direct=_repeated(direct[a], len(rows)//2),
                                    closest_direct_m=closest.get(a))
    result = dict(frames=len(rows), partial=totals['partial'],
                  raw_near=totals['candidate'] + totals['other_near'],
                  candidate_points=totals['candidate'], other_near_points=totals['other_near'],
                  states=dict(states), regions=regions, motion_authorized=False,
                  no_direct_deg=[a for a, c in samples.items() if not c['direct']])
    if details:
        result['bearings'] = all_bins
    return result


if __name__ == '__main__':
    import argparse
    import json
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', type=argparse.FileType('r'))
    parser.add_argument('--details', action='store_true')
    args = parser.parse_args()
    with args.capture:
        data = report(json.load(args.capture)['scans'], details=args.details)
    print(json.dumps(data, allow_nan=False))
