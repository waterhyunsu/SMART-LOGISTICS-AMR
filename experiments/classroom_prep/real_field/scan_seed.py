"""Stationary LiDAR-to-trinary-map hypotheses in the base frame, no ROS I/O.

A score ranks hypotheses within one recording. It is not a probability, an
AMCL convergence decision, a free-space test or an authorization to move.
"""
import math
from pathlib import Path

import numpy as np
from scipy.ndimage import distance_transform_edt, map_coordinates
from scipy.spatial import cKDTree

from experiments.classroom_prep.map.check_map import map_geometry, open_map


def _beams(scans, laser_xy):
    """One real observation closest to the median per rounded bearing."""
    offset = np.asarray(laser_xy, dtype=float)
    if offset.shape != (2,) or not np.isfinite(offset).all():
        raise ValueError('invalid laser offset')
    bins = {}
    for s in scans:
        start, step, low, high = (float(s[k]) for k in
                                  ('angle_min', 'angle_increment', 'range_min', 'range_max'))
        if not (all(map(math.isfinite, (start, step, low, high))) and
                0 <= low < high and 0 < step <= math.pi and
                (len(s['ranges']) - 1)*step <= math.tau + 1e-5):
            raise ValueError('invalid scan geometry')
        for i, r in enumerate(s['ranges']):
            # A missing, max-range or near return contributes no ray at all.
            if r is None or isinstance(r, bool) or not (.30000002 < r < high and r >= low):
                continue
            angle = start + i*step
            bins.setdefault(round(math.degrees(angle)) % 360, []).append((r, angle))
    if len(bins) < 12:
        raise ValueError('insufficient measured bearings')
    ranges, angles = np.array([sorted(rows)[len(rows)//2]
                               for _, rows in sorted(bins.items())]).T
    return offset, offset + ranges[:, None]*np.column_stack((np.cos(angles), np.sin(angles)))


def _rotation(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array(((c, s), (-s, c)))


def _wrap(yaw):
    return (yaw+math.pi) % math.tau - math.pi


class _Field:
    def __init__(self, path, scans, laser_xy):
        self.offset, self.points = _beams(scans, laser_xy)
        with open_map(Path(path)) as (meta, image, _, _):
            x0, y0, self.res, _ = map_geometry(meta)
            self.origin = np.array([x0, y0])
            pixels = np.asarray(image, dtype=float)[::-1]
            p = (pixels if meta['negate'] else 255-pixels)/255
            self.occupied = p > meta['occupied_thresh']
            self.free = p < meta['free_thresh']
        if not self.occupied.any() or not self.free.any():
            raise ValueError('need both occupied and free cells')
        self.distance = distance_transform_edt(~self.occupied) * self.res
        self.size = np.array(self.free.shape[::-1])
        self.tree = cKDTree(self.origin + (np.argwhere(self.occupied)[:, ::-1]+.5)*self.res)

    def coarse(self):
        """4 degree yaw grid, 2-cell XY lattice, up to three peaks per heading."""
        yy, xx = np.nonzero(self.free[::2, ::2])
        if not len(xx):
            return []
        x, y = 2*xx, 2*yy
        h, w = self.free.shape
        field = np.exp(-.5*(self.distance/.14)**2).astype('f')
        points = self.points[::math.ceil(len(self.points)/120)]
        peaks = []
        for yaw in np.deg2rad(np.arange(-180, 180, 4)):
            dx, dy = np.rint(points @ _rotation(yaw) / self.res).astype(int).T
            u, v = x[:, None] + dx, y[:, None] + dy
            valid = (u >= 0) & (u < w) & (v >= 0) & (v < h)
            scores = (field[v.clip(0,h-1), u.clip(0,w-1)]*valid).mean(axis=1)
            for _ in range(3):
                i = scores.argmax()
                if scores[i] <= 0:
                    break
                xy = self.origin + self.res*(np.array([x[i], y[i]])+.5)
                peaks.append((scores[i], *xy, yaw))
                scores[(x-x[i])**2 + (y-y[i])**2 < (.32/self.res)**2] = 0.
        return sorted(peaks, reverse=True)

    def refine(self, start):
        pose = np.asarray(start)
        steps = np.indices((3, 3, 3)).reshape(3, -1).T - 1
        px, py = self.points.T
        for scale in (1., .5, .25, .125):
            shifts = steps * ([self.res, self.res, math.radians(2.)]) * scale
            for _ in range(3):
                trial = pose + shifts
                x, y, yaw = trial.T
                c, s = np.cos(yaw[:, None]), np.sin(yaw[:, None])
                u = (x[:, None]+px*c-py*s-self.origin[0])/self.res - .5
                v = (y[:, None]+py*c+px*s-self.origin[1])/self.res - .5
                d = map_coordinates(self.distance, (v,u), order=1, cval=1.)
                scores = np.exp(-.5*(d/(.065+.04*scale))**2).mean(axis=1)
                ij = np.floor((trial[:, :2]-self.origin)/self.res).astype(int)
                valid = ((ij >= 0) & (ij < self.size)).all(axis=1)
                valid[valid] &= self.free[ij[valid, 1], ij[valid, 0]]
                scores[~valid] = -1.
                if scores.max() <= scores[13] + 1e-8:
                    break
                pose = trial[scores.argmax()]
        return pose

    def report(self, pose):
        if np.shape(pose) != (3,) or not np.isfinite(pose).all():
            raise ValueError('invalid map pose')
        x, y, yaw = map(float, pose)
        xy = np.array([x,y])
        rot = _rotation(yaw)
        start = xy + self.offset @ rot
        hits = xy + self.points @ rot
        dist = self.tree.query(hits)[0]
        dist[~(((hits-self.origin) >= 0) &
               ((hits-self.origin) < self.size*self.res)).all(axis=1)] = np.inf
        # Count only known occupied cells between the laser and a measured
        # endpoint. Unknown cells are neither obstacles nor positive matches.
        delta = hits - start
        radius = np.linalg.norm(delta, axis=1)
        extent = min(radius.max(), np.linalg.norm(self.size)*self.res)
        steps = np.arange(.30, extent, self.res*.5)
        pts = start + (delta/radius[:, None])[:,None,:] * steps[None,:,None]
        ix = np.floor((pts-self.origin)/self.res).astype(int)
        valid = ((ix >= 0) & (ix < self.size)).all(axis=2)
        valid &= steps < radius[:, None] - .12
        blocked = np.zeros_like(valid)
        blocked[valid] = self.occupied[ix[valid,1], ix[valid,0]]
        blocked = blocked.any(axis=1)
        inlier = (dist <= .10) & ~blocked
        cell = np.floor((xy-self.origin)/self.res).astype(int)
        free = bool(((cell >= 0) & (cell < self.size)).all() and self.free[tuple(cell[::-1])])
        median = float(np.median(dist))
        score = float((np.exp(-.5*(dist/.075)**2) * ~blocked).mean()) if free else 0.
        return dict(x=x, y=y, yaw=_wrap(yaw), score=score, inliers=int(inlier.sum()),
                    rays=len(hits), inlier_fraction=float(inlier.mean()),
                    median_error_m=median if math.isfinite(median) else None,
                    occluded=int(blocked.sum()), center_free=free, motion_authorized=False)


def _distinct(row, kept):
    return all(math.hypot(row[0]-x, row[1]-y) >= .25 or
               abs(_wrap(row[2]-yaw)) >= math.radians(12) for x,y,yaw in kept)


def candidates(map_yaml: Path, scans: list[dict], laser_xy=(-.064, 0.)) -> list[dict]:
    """Return at most eight distinct base poses, ordered by measured endpoint fit."""
    field = _Field(map_yaml, scans, laser_xy)
    seeds, rows = [], []
    for _, *pose in field.coarse():
        if _distinct(pose, seeds):
            seeds.append(pose)
            rows.append(field.report(field.refine(pose)))
            if len(seeds) == 28:
                break
    result, kept = [], []
    for row in sorted(rows, key=lambda v: v['score'], reverse=True):
        pose = row['x'], row['y'], row['yaw']
        if row['score'] > 0 and _distinct(pose, kept):
            result.append(row)
            kept.append(pose)
            if len(kept) == 8:
                break
    return result


def evaluate(map_yaml, scans, pose, laser_xy=(-.064, 0.)) -> dict:
    """Evaluate the given base pose without a search, suitable for held-out scans."""
    return _Field(map_yaml, scans, laser_xy).report(pose)
