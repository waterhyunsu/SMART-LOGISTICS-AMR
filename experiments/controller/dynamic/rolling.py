"""Research only. Map-aligned Frenet s=x, d=y for the airport straight."""

import math

import numpy as np

from hybrid import X, map_gap, smooth


def detect(sensor, angles, ranges):
    """Fit one known-radius cylinder in the test corridor, from laser returns."""
    x, y, yaw = sensor
    good = np.isfinite(ranges) & (ranges > 0.08) & (ranges < 4.0)
    a = angles[good] + yaw
    pts = np.column_stack((x + ranges[good] * np.cos(a), y + ranges[good] * np.sin(a)))
    pts = pts[(pts[:, 0] > x + 0.12) & (pts[:, 0] < 3.6) & (abs(pts[:, 1]) < 0.65)]
    if len(pts) < 5:
        return None
    # Reject straight walls, sparse returns and poor circle fits.
    mat = np.column_stack((2 * pts, np.ones(len(pts))))
    (cx, cy, c), _, rank, _ = np.linalg.lstsq(mat, (pts**2).sum(axis=1), rcond=None)
    if rank < 3 or not 0.13**2 < c + cx * cx + cy * cy < 0.27**2:
        return None
    centre = np.array([cx, cy])
    for _ in range(3):
        diff = centre - pts
        dist = np.linalg.norm(diff, axis=1)
        if dist.min() < 0.001:
            return None
        centre += np.linalg.lstsq(diff / dist[:, None], 0.2 - dist, rcond=None)[0]
    if max(abs(np.linalg.norm(pts - centre, axis=1) - 0.2)) > 0.04:
        return None
    return tuple(map(float, centre))


def segment(x, y, slope, end, target):
    length = end - x
    t = np.linspace(0, 1, 1 + math.ceil(length / 0.016))
    d = y + (target - y) * smooth(t) + length * slope * t * (1 - t) ** 3 * (1 + 3 * t)
    grad = (target - y) * 30 * t * t * (1 - t) ** 2 / length + slope * (1 - t) ** 2 * (
        1 + 2 * t - 15 * t * t
    )
    return np.column_stack((x + length * t, d, np.arctan(grad)))


def detour(state, centre, side):
    """Search lateral displacements. RPP retains velocity and collision checks."""
    x, y, yaw = state
    ox, oy = centre
    if (
        not all(map(math.isfinite, (*state, *centre)))
        or abs(yaw) > 1.2
        or ox - x < 0.75
        or ox > 3
        or side not in (-1, 1)
    ):
        return None
    candidates = []
    for offset in (0.93, 1.05, 1.17, 1.29):
        peak = oy + side * offset
        join = ox - 0.12
        path = np.vstack(
            (
                segment(x, y, math.tan(yaw), join, peak)[:-1],
                segment(join, peak, 0, 4.0, 0),
            )
        )
        xy = path[:, :2]
        gap = np.linalg.norm(xy - centre, axis=1).min() - 0.42
        ds = np.linalg.norm(np.diff(xy, axis=0), axis=1)
        curvature = abs(np.diff(path[:, 2]) / ds).max()
        if gap < 0.40 or ds.max() > 0.055 or curvature > 9:
            continue
        candidates.append((ds.sum() + 0.025 * curvature, path))
    for _, path in sorted(candidates, key=lambda p: p[0]):
        if map_gap(path[:, :2] + [X, 0]).min() >= 0.24:
            return path.tolist()
    return None


class Rolling:
    """Commit to one side of a single stationary obstacle until it is passed."""

    def __init__(self):
        self.path = self.centre = None
        self.mode = "raw"

    def update(self, state, centre):
        self.mode = "raw"
        if state is None:
            return None
        if self.path is not None:
            if state[0] > self.centre[0] + 0.6:
                return None
            i = min(
                range(len(self.path)),
                key=lambda j: math.dist(state[:2], self.path[j][:2]),
            )
            if math.dist(state[:2], self.path[i][:2]) < 0.20:
                self.mode = "suffix"
                return self.path[i:]
            return None
        if centre is None:
            return None
        self.path = detour(state, centre, -1 if centre[1] > 0 else 1)
        if self.path:
            self.centre = centre
            self.mode = "new"
        return self.path
