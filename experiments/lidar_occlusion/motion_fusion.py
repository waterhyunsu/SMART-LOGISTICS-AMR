"""Offline planar SIM diagnostics only. No costmap writes or motion commands.

Input poses are base poses in one continuous odom frame, on the scan clock.
The rigid laser axes are assumed parallel to base, with known offset. Nominal
geometry only: clock bias, mounting error and odometry drift are not measured.
Travel uses a disk. Pivot uses an inscribed square, a separate SIM fixture
whose edges and rotation centre have not been verified on the robot.
"""
from collections import deque
from dataclasses import dataclass
from math import ceil, cos, floor, hypot, isfinite, isnan, radians, sin, sqrt, tan

from .occlusion import EPS, Scan, Sector, wrap
from .swept_shadow import Capsule
from .translated_view import _project_disk, _tiles


@dataclass(frozen=True)
class Pose:
    stamp_s: float
    x: float
    y: float
    yaw_deg: float

    def __post_init__(self):
        if not all(map(isfinite, (self.stamp_s, self.x, self.y, self.yaw_deg))) or self.stamp_s < 0:
            raise ValueError('invalid odom pose')

    def transform(self, x, y):
        a = radians(self.yaw_deg)
        return self.x+x*cos(a)-y*sin(a), self.y+x*sin(a)+y*cos(a)


def _check_pair(a, b):
    dt = b.stamp_s-a.stamp_s
    if (dt < 0 or hypot(b.x-a.x, b.y-a.y) > .65*dt+1e-6
            or abs(wrap(b.yaw_deg-a.yaw_deg)) > 240*dt+1e-6):
        raise ValueError('non-monotone clock or discontinuous odometry')


def _align(times, poses):
    poses = tuple(poses)
    if not poses or not all(isinstance(p, Pose) for p in poses):
        raise ValueError('missing or invalid odom pose')
    if poses[0].stamp_s > times[0] or poses[-1].stamp_s < times[-1]:
        raise ValueError('pose sequence must bracket every ray')
    for a, b in zip(poses, poses[1:]):
        _check_pair(a, b)
        if a.stamp_s == b.stamp_s:
            raise ValueError('duplicate odom time')
    j = 0
    for t in times:
        while poses[j].stamp_s < t:
            j += 1
        b = poses[j]
        if b.stamp_s == t:
            yield b
            continue
        a = poses[j-1]
        dt = b.stamp_s-a.stamp_s
        if dt > .2+EPS:
            raise ValueError('pose gap too large')
        f = (t-a.stamp_s)/dt
        yield Pose(t, a.x+f*(b.x-a.x), a.y+f*(b.y-a.y),
                   a.yaw_deg+f*wrap(b.yaw_deg-a.yaw_deg))


@dataclass(frozen=True)
class _Frame:
    scan: Scan
    stamp: float
    base: Pose
    laser: tuple
    drift: float
    rotation: float
    hits: tuple
    rays: tuple

    def sees(self, tile, laser=None):
        # Enlarge the target by worst intra-scan motion. No interpolation
        # through missing beams, including at the circular seam.
        x, y, r = tile
        view = _project_disk((x, y, r+self.drift), laser or self.laser, self.rotation)
        s = self.scan
        if view is None or view.inner_m < s.minimum:
            return False
        if not s.covers(Sector(view.bearing_deg, view.half_deg)):
            return False
        centre = (view.bearing_deg-s.start) % 360
        half = view.half_deg+s.step/2+EPS
        sampled = False
        for angle in (centre-360, centre, centre+360):
            lo = max(0, ceil((angle-half)/s.step))
            hi = min(len(s.ranges)-1, floor((angle+half)/s.step))
            for i in range(lo, hi+1):
                depth = s.ranges[i]
                if not s.valid(depth) or depth >= s.maximum or depth <= view.outer_m:
                    return False
                if laser is not None:
                    sampled |= abs(i*s.step-angle) <= view.half_deg+EPS
                else:
                    ox, oy, u, v = self.rays[i]
                    # At least one actual time-aligned ray crosses this disk.
                    sampled |= (abs((x-ox)*v-(y-oy)*u) <= r
                                and (x-ox)*u+(y-oy)*v > 0)
        return sampled


def _pivot_tiles(radius, delta):
    """Enclose the new footprint of a rotating inscribed square in four strips.

    For CCW rotation by t, x > h requires x cos(t)+y sin(t) <= h,
    hence y < h tan(t/2). Rotate this bound to each face, mirror for CW.
    """
    h = radius/sqrt(2)
    t = radians(abs(delta))
    width = h*(cos(t)+sin(t)-1)
    height = h*(1+tan(t/2))
    nx, ny = ceil(width/.01), ceil(height/.01)
    dx, dy = width/nx, height/ny
    for i in range(nx):
        for j in range(ny):
            x, y = h+(i+.5)*dx, -h+(j+.5)*dy
            if delta < 0:
                y = -y
            for _ in range(4):
                yield x, y, hypot(dx, dy)/2
                x, y = -y, x


def _visibility(body, view):
    if view is None:
        return body

    def geometry(s):
        return s.yaw, s.start, s.step, len(s.ranges), s.minimum, s.maximum

    if not isinstance(view, Scan) or geometry(body) != geometry(view):
        raise ValueError('mismatched visibility geometry')
    if any(not isnan(v) and v != b for b, v in zip(body.ranges, view.ranges)):
        raise ValueError('visibility may only mask additional rays')
    return view


def _different_view(a, b):
    return hypot(a[0]-b[0], a[1]-b[1]) > EPS or abs(wrap(a[2]-b[2])) > EPS


class MotionFusion:
    """SIM assumptions: <180 ms current, 1 s history. Angles in degrees."""

    def __init__(self, offset_m=(-.064, 0.), radius_m=.22):
        Capsule(radius_m=radius_m, offset_m=offset_m, position_error_m=0.)
        self.offset = tuple(offset_m)
        self.radius = radius_m
        self.frames = deque()
        self._last_now = 0.
        self._valid = False

    def add(self, scan, stamp_s, poses, *, time_increment_s=0., now_s, visibility_scan=None):
        """Stamp is the first ray. A zero increment assumes simultaneous rays.

        Pass synchronized body and optional visibility scans. The latter can
        only add NaNs for visibility, never suppress body hits. Pose supplies yaw.
        """
        self._valid = False
        if not (isinstance(scan, Scan) and isfinite(now_s) and now_s >= self._last_now
                and isfinite(time_increment_s)
                and time_increment_s >= 0 and 0 <= stamp_s <= now_s
                and now_s < stamp_s+.180):
            raise ValueError('invalid or stale scan timing')
        view = _visibility(scan, visibility_scan)
        times = [stamp_s+i*time_increment_s for i in range(len(scan.ranges))]
        if times[-1] > now_s:
            raise ValueError('future ray')
        trajectory = list(_align(times, poses))
        if self.frames:
            last = self.frames[-1].base
            if stamp_s <= last.stamp_s:
                raise ValueError('overlapping or repeated scans')
            _check_pair(last, trajectory[0])
        base = trajectory[-1]
        lx, ly = base.transform(*self.offset)
        drift = rotation = 0.
        hits, rays = [], []
        for i, p in enumerate(trajectory):
            ox, oy = p.transform(*self.offset)
            drift = max(drift, hypot(ox-lx, oy-ly))
            rotation = max(rotation, abs(wrap(p.yaw_deg-base.yaw_deg)))
            a = radians(p.yaw_deg+scan.angle(i))
            rays.append((ox, oy, cos(a), sin(a)))
            d = scan.ranges[i]
            # Preserve positive sub-minimum echoes as blockers too.
            if 0 < d <= scan.maximum:
                hits.append((ox+d*cos(a), oy+d*sin(a)))
        while self.frames and now_s-self.frames[0].stamp > 1.+EPS:
            self.frames.popleft()
        self.frames.append(_Frame(view, stamp_s, base, (lx, ly, base.yaw_deg),
                                  drift, rotation, tuple(hits), tuple(rays)))
        self._last_now = now_s
        self._valid = True

    def report(self, *, now_s, length_m=.75, heading_deg=0.):
        """Counts refer to covering disks, except occupied counts measured echoes."""
        if (not self._valid or not isfinite(now_s) or not isfinite(heading_deg)
                or now_s < self._last_now
                or now_s >= self.frames[-1].stamp+.180):
            raise ValueError('missing, future or stale current scan')
        self._last_now = now_s
        current = self.frames[-1]
        base = current.base
        frames = [f for f in self.frames if now_s-f.stamp <= 1.+EPS]
        heading = base.yaw_deg+heading_deg
        c, s = cos(radians(heading)), sin(radians(heading))
        lx, ly, _ = current.laser
        ox, oy = lx-base.x, ly-base.y
        sweep = Capsule(length_m, self.radius, (ox*c+oy*s, oy*c-ox*s), 0., 0.)
        counts = dict(occupied=0, unknown=0, recent=0, current=0)
        for f in frames:
            for x, y in f.hits:
                dx, dy = x-base.x, y-base.y
                u, v = c*dx+s*dy, c*dy-s*dx
                if hypot(u-min(length_m, max(0., u)), v) <= self.radius+EPS:
                    counts['occupied'] += 1

        others = [f for f in frames[:-1] if _different_view(f.laser, current.laser)]
        missing = []
        for angle in range(360):
            interval = sweep.at(angle)['forward']['possible_new_m']
            if interval is None:
                continue
            for x, y, r in _tiles(angle+heading, interval, 0., 0.):
                tile = lx+x, ly+y, r
                if current.sees(tile):
                    counts['current'] += 1
                else:
                    missing.append(tile)
                    seen = any(f.sees(tile) for f in others)
                    counts['recent' if seen else 'unknown'] += 1
        state = next((k for k, v in counts.items() if v), 'unknown')
        turn, status = self._suggest(current, missing, state)
        return dict(state=state, counts=counts, turn_deg=turn, turn_state=status,
                    motion_authorized=False)

    def _suggest(self, current, missing, state):
        if state == 'occupied' or not missing:
            return None, state
        if current.drift or current.rotation:
            return None, 'unknown'
        base = current.base
        # Predict a possible view only. No synthetic measurement enters history.
        for magnitude in range(1, 9):
            for delta in (magnitude, -magnitude):
                if not all(current.sees((*base.transform(x, y), r))
                           for x, y, r in _pivot_tiles(self.radius, delta)):
                    continue
                p = Pose(base.stamp_s, base.x, base.y, base.yaw_deg+delta)
                laser = (*p.transform(*self.offset), p.yaw_deg)
                if any(current.sees(tile, laser) for tile in missing):
                    return delta, 'current'
        return None, 'unknown'
