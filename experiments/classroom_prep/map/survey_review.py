"""Check stationary AMCL samples privately. Never write waypoints or authorize motion."""
import argparse
import csv
from itertools import combinations
import json
import math
from pathlib import Path

from .check_map import INPUT_ERRORS, check_cells, open_map
from .draft_points import IDS


FIELDS = 'id,frame_id,stamp_ns,x_m,y_m,yaw_rad,var_x,var_y'.split(',')


def summarize(rows):
    """One chronological export, five different AMCL messages per surveyed stop."""
    samples = {}
    last = 0
    for row in rows:
        name, frame, stamp, *values = row
        if (name not in IDS or frame != 'map' or len(values) != 5
                or not stamp.isascii() or not stamp.isdecimal() or not last < int(stamp) < 2**63):
            raise ValueError('invalid point, frame or sample time')
        last = int(stamp)
        x, y, yaw, vx, vy = map(float, values)
        if not (math.isfinite(x) and math.isfinite(y) and abs(yaw) <= math.pi
                and 0 <= vx <= .0025 and 0 <= vy <= .0025):
            raise ValueError(f'{name}: invalid pose or covariance')
        group = samples.setdefault(name, [])
        if len(group) >= 5:
            raise ValueError(f'{name}: too many samples')
        group.append((x, y, yaw))
    if set(samples) not in (set(IDS[:2]), set(IDS)):
        raise ValueError('expected HOME and S1 or all five points')
    means = {}
    for name, group in samples.items():
        if len(group) != 5:
            raise ValueError(f'{name}: need five samples')
        for a, b in combinations(group, 2):
            if (math.dist(a[:2], b[:2]) > .02 + 1e-12 or
                    abs(math.remainder(a[2] - b[2], math.tau)) > .03 + 1e-12):
                raise ValueError(f'{name}: position or heading spread')
        xs, ys, angles = zip(*group)
        means[name] = dict(x=math.fsum(xs)/5, y=math.fsum(ys)/5,
                           yaw=math.atan2(sum(map(math.sin, angles)), sum(map(math.cos, angles))))
    return means


def review(source, samples):
    with samples.open(encoding='utf-8-sig', newline='') as stream:
        rows = csv.reader(stream, strict=True)
        if next(rows, None) != FIELDS:
            raise ValueError('unexpected AMCL columns')
        means = summarize(rows)
    with open_map(source) as (meta, image, _, _):
        check_cells(meta, image, means, 'S1')
    return {'motion_authorized': False, 'sample_means': means}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('map_yaml', type=Path)
    parser.add_argument('samples_csv', type=Path)
    args = parser.parse_args()
    try:
        result = review(args.map_yaml, args.samples_csv)
    except INPUT_ERRORS + (csv.Error,):
        parser.error('AMCL review failed. Check the private CSV and map.')
    print(json.dumps(result, allow_nan=False))
