"""Recheck saved SIM map-frame plans only. No dynamic grid or field evidence."""
import argparse
import hashlib
import json
from pathlib import Path

from experiments.classroom_prep.map import check_map, draft_points

from .budget_bench import ROUTE, _number
from .budget_trace import compare
from .field_clearance import _Raster


def _box_mask(raster, box):
    """Conservatively block every cell touching the scenario box."""
    cx, cy, w, h = box
    if not all(map(_number, box)) or w <= 0 or h <= 0:
        raise ValueError('invalid obstacle')
    cells = bytearray(raster.static)
    for row in range(raster.height):
        if (raster.y0 + row*raster.lo > cy + h/2 or
                raster.y0 + (row+1)*raster.hi < cy - h/2):
            continue
        for col in range(raster.width):
            if (raster.x0 + col*raster.lo <= cx + w/2 and
                    raster.x0 + (col+1)*raster.hi >= cx - w/2):
                cells[row*raster.width+col] = 1
    if cells == raster.static:
        raise ValueError('obstacle did not block any free cells')
    return bytes(cells)


def audit(source, draft, folders, *, radius_m):
    """Require matching maps, candidate poses, completed route and one box geometry."""
    saved = draft_points.load_draft(source, draft)['draft']
    points = {key: [pose[k] for k in ('x_m', 'y_m', 'yaw_rad')]
              for key, pose in saved['candidates'].items()}
    if set(points) != set(ROUTE) or not folders:
        raise ValueError('missing draft points or SIM results')
    with check_map.open_map(source) as (meta, image, raw, pgm):
        if saved['source_sha256'] != dict(map_yaml=hashlib.sha256(raw).hexdigest(),
                                          image=hashlib.sha256(pgm).hexdigest()):
            raise ValueError('map changed')
        raster = _Raster(meta, image, radius_m)
    plans = []
    box = None
    for folder in folders:
        trace = json.loads((folder/'result.json').read_bytes())
        state = trace['state']
        if (draft_points.load_draft(folder/'map.yaml', draft)['draft'] != saved or
                state['points'] != points or state['origin'] != meta['origin'][:2]
                or state['resolution'] != meta['resolution']):
            raise ValueError('map or candidates changed')
        trial = compare(trace)
        if len(trace['plans']) != sum(r['plans'] for r in trial['legs'].values()):
            raise ValueError('unexpected plan')
        present = state['obstacle'] is not None
        if present:
            if box is not None and state['obstacle'] != box:
                raise ValueError('incompatible obstacle scenarios')
            box = state['obstacle']
        plans.append((present, trace['plans']))
    overlay = _box_mask(raster, box) if box is not None else None
    results = []
    for present, paths in plans:
        mask = overlay if present else raster.static
        count = blocked = affected = segments = 0
        for _, path, _ in paths:
            edges = [(tuple(a), tuple(b)) for a, b in zip(path, path[1:])]
            failures = sum(not raster.free(a, b, mask) for a, b in edges)
            count += bool(failures)
            blocked += failures
            segments += len(edges)
            if not present and overlay is not None and not failures:
                affected += any(not raster.free(a, b, overlay) for a, b in edges)
        results.append(dict(box=present, plans=len(paths), segments=segments,
                            blocked_plans=count, blocked_segments=blocked,
                            blocked_if_box_added=affected if not present and box else None))
    return dict(mode='SIM', motion_authorized=False, radius_m=radius_m, runs=results)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('draft', type=Path)
    parser.add_argument('folders', type=Path, nargs='+')
    parser.add_argument('--radius-m', type=float, required=True)
    args = parser.parse_args()
    try:
        report = audit(args.source, args.draft, args.folders, radius_m=args.radius_m)
    except check_map.INPUT_ERRORS + (IndexError,):
        parser.error('invalid or incomplete private SIM inputs')
    print(json.dumps(report, allow_nan=False))
    raise SystemExit(int(any(run['blocked_plans'] for run in report['runs'])))
