"""Forward/return goals for the first real short trip. [초안-팀합의필요]

python3 -m amr_navigation.near_goal MAP_YAML --x X --y Y --yaw YAW --out PRIVATE.yaml
    [--distance 0.75 --radius 0.22 --margin 0.10]

The start pose is the converged /amcl_pose where the robot stands (the trip's
HOME). The forward goal lies ``distance`` straight ahead with the same heading;
the return goal is the start pose itself. Nothing is sent: A dispatches goals.

Refuses when the straight distance is outside (0.16, 0.90] m, when the goal is
not a free cell, or when the straight corridor or either stop leaves less than
``margin`` beyond the robot radius from occupied or unknown cells. The output
file must be outside the repository: it holds private map coordinates.
"""
import argparse
import math
import os
from pathlib import Path

import yaml

MIN_STRAIGHT, MAX_STRAIGHT = 0.16, 0.90


def read_pgm(path):
    data = Path(path).read_bytes()
    fields, pos = [], 0
    while len(fields) < 4:
        while data[pos:pos + 1].isspace():
            pos += 1
        if data[pos:pos + 1] == b'#':
            while data[pos:pos + 1] not in (b'\n', b''):
                pos += 1
            continue
        start = pos
        while pos < len(data) and not data[pos:pos + 1].isspace():
            pos += 1
        if pos == len(data):
            raise ValueError('incomplete PGM header')
        fields.append(data[start:pos])
    if fields[0] != b'P5' or int(fields[3]) != 255:
        raise ValueError('P5 PGM with maximum value 255 only')
    w, h = int(fields[1]), int(fields[2])
    if w <= 0 or h <= 0:
        raise ValueError('invalid PGM dimensions')
    pos += 2 if data[pos:pos + 2] == b'\r\n' else 1
    pix = data[pos:]
    if len(pix) != w * h:
        raise ValueError('PGM size mismatch')
    return w, h, pix


class Grid:
    """Trinary map: 0 free, 1 occupied, 2 unknown. Row 0 is the map's min y."""

    def __init__(self, map_yaml):
        meta = yaml.safe_load(Path(map_yaml).read_text())
        if meta.get('mode', 'trinary') != 'trinary' or not abs(float(meta['origin'][2])) <= 1e-9:
            raise ValueError('trinary map with origin yaw 0 only')
        self.res = float(meta['resolution'])
        if not math.isfinite(self.res) or self.res <= 0:
            raise ValueError('resolution must be finite and positive')
        self.ox, self.oy = float(meta['origin'][0]), float(meta['origin'][1])
        self.w, self.h, pix = read_pgm(Path(map_yaml).parent / meta['image'])
        neg = int(meta.get('negate', 0))
        occ, free = float(meta['occupied_thresh']), float(meta['free_thresh'])
        if neg not in (0, 1) or not 0 <= free < occ <= 1:
            raise ValueError('invalid trinary map thresholds or negate')
        self.cells = []
        for r in range(self.h):
            row = pix[(self.h - 1 - r) * self.w:(self.h - r) * self.w]
            self.cells.append([1 if p > occ else (0 if p < free else 2)
                               for p in ((v / 255.0) if neg else ((255 - v) / 255.0) for v in row)])

    def kind(self, x, y):
        c, r = int(math.floor((x - self.ox) / self.res)), int(math.floor((y - self.oy) / self.res))
        return self.cells[r][c] if 0 <= c < self.w and 0 <= r < self.h else 2

    def clearance(self, x, y, reach=1.0):
        return self.corridor((x, y), (x, y), reach)

    def corridor(self, a, b, reach=1.0):
        """Minimum centreline distance to a non-free cell rectangle, capped at reach."""
        x, y = a
        dx, dy = b[0] - x, b[1] - y
        length2 = dx * dx + dy * dy

        def indices(lo, hi, origin):
            return range(math.floor((lo - reach - origin) / self.res),
                         math.floor((hi + reach - origin) / self.res) + 1)

        best = reach
        cols = indices(min(x, b[0]), max(x, b[0]), self.ox)
        for r in indices(min(y, b[1]), max(y, b[1]), self.oy):
            for c in cols:
                if 0 <= c < self.w and 0 <= r < self.h and self.cells[r][c] == 0:
                    continue
                left, bottom = self.ox + c * self.res, self.oy + r * self.res
                right, top = left + self.res, bottom + self.res
                # Between side crossings, squared distance is constant or quadratic.
                # Its minimum is at an endpoint, a crossing or a corner projection.
                ts = [0., 1.]
                if dx:
                    ts.extend(((left - x) / dx, (right - x) / dx))
                if dy:
                    ts.extend(((bottom - y) / dy, (top - y) / dy))
                if length2:
                    ts.extend(((u - x) * dx + (v - y) * dy) / length2
                              for u in (left, right) for v in (bottom, top))
                for t in ts:
                    if 0 <= t <= 1:
                        px, py = x + t * dx, y + t * dy
                        best = min(best, math.hypot(max(0., left - px, px - right),
                                                    max(0., bottom - py, py - top)))
                        if best == 0:
                            return 0.
        return best


def plan(grid, x, y, yaw, distance=0.75, radius=0.22, margin=0.10):
    if not all(math.isfinite(value) for value in (x, y, yaw, radius, margin)):
        raise ValueError('pose, radius and margin must be finite')
    if radius <= 0 or margin < 0:
        raise ValueError('radius must be positive and margin nonnegative')
    if not MIN_STRAIGHT < distance <= MAX_STRAIGHT:
        raise ValueError(f'distance must be in ({MIN_STRAIGHT}, {MAX_STRAIGHT}] m')
    yaw = math.atan2(math.sin(yaw), math.cos(yaw))
    gx, gy = x + distance * math.cos(yaw), y + distance * math.sin(yaw)
    problems = []
    if grid.kind(x, y) != 0:
        problems.append('start is not a free cell')
    if grid.kind(gx, gy) != 0:
        problems.append('forward goal is not a free cell')
    start_clear = grid.clearance(x, y) - radius
    goal_clear = grid.clearance(gx, gy) - radius
    path_clear = grid.corridor((x, y), (gx, gy)) - radius
    for name, value in (('start', start_clear), ('goal', goal_clear), ('corridor', path_clear)):
        if value < margin:
            problems.append(f'{name} margin {value:.6g} m < {margin} m')
    report = dict(distance_m=distance, start_margin_m=round(start_clear, 6),
                  goal_margin_m=round(goal_clear, 6), corridor_margin_m=round(path_clear, 6),
                  rotation_total_rad=round(2 * math.pi, 3),
                  rotation_note='no reversing: turn about pi at the forward goal and about pi at HOME',
                  problems=problems)
    poses = {'HOME_START': dict(x=x, y=y, yaw=yaw),
             'F75': dict(x=gx, y=gy, yaw=yaw)}
    return poses, report


def main(argv=None):
    p = argparse.ArgumentParser(description='forward/return goals for the first short trip')
    p.add_argument('map_yaml')
    p.add_argument('--x', type=float, required=True)
    p.add_argument('--y', type=float, required=True)
    p.add_argument('--yaw', type=float, required=True)
    p.add_argument('--distance', type=float, default=0.75)
    p.add_argument('--radius', type=float, default=0.22)
    p.add_argument('--margin', type=float, default=0.10)
    p.add_argument('--out', required=True)
    a = p.parse_args(argv)
    out = Path(a.out).resolve()
    # A colcon installation can be outside the checkout. Check the destination
    # after resolving symlinks, including worktrees whose .git is a file.
    if any((d / '.git').exists() or ((d / 'AGENTS.md').is_file() and (d / 'ros2_ws').is_dir())
           for d in out.parents):
        raise SystemExit('refusing to write map coordinates inside the repository')
    poses, report = plan(Grid(a.map_yaml), a.x, a.y, a.yaw, a.distance, a.radius, a.margin)
    print(yaml.safe_dump(report, allow_unicode=True, sort_keys=False))
    if report['problems']:
        raise SystemExit('not written: ' + '; '.join(report['problems']))
    with open(out, 'x', opener=lambda path, flags: os.open(path, flags, 0o600)) as f:
        yaml.safe_dump(dict(frame_id='map', source='converged /amcl_pose at the start, not a survey',
                            purpose='first short trip only; A dispatches', poses=poses),
                       f, allow_unicode=True, sort_keys=False)
    print(f'written {out}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
