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


_MAX_SPEED_M_S = .65
_MAX_YAW_DEG_S = 240.


def ray_span_ns(count, time_increment_s):
    """Smallest whole-nanosecond span enclosing every ray from the first."""
    if (type(count) is not int or count < 1 or type(time_increment_s) not in (int, float)
            or not isfinite(time_increment_s) or time_increment_s < 0):
        raise ValueError('invalid ray timing')
    span = (count-1)*time_increment_s*1e9
    if not isfinite(span):
        raise ValueError('invalid ray span')
    return ceil(span)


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
    if (dt < 0 or hypot(b.x-a.x, b.y-a.y) > _MAX_SPEED_M_S*dt+1e-6
            or abs(wrap(b.yaw_deg-a.yaw_deg)) > _MAX_YAW_DEG_S*dt+1e-6):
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


def _source_poses(scan, stamp, poses, offsets, intervals, now):
    """Align by raw time, then put poses back in bearing order.

    Offsets and independent measurement bounds are integer ns from the
    same sweep origin. A relative-only fit is suitable for replay, never
    visibility. No offset or pose is invented for an empty angular bin.
    """
    n = len(scan.ranges)
    if len(offsets) != n or (intervals is not None and len(intervals) != n):
        raise ValueError('source timing must match angular bins')
    times, seen = {0}, set()
    errors = [0.] * n
    for i, dt in enumerate(offsets):
        bound = None if intervals is None else intervals[i]
        if dt is None:
            if not isnan(scan.ranges[i]) or bound is not None:
                raise ValueError('missing timestamp on a return')
            continue
        if (type(dt) is not int or not 0 <= dt < 180_000_000 or dt in seen
                or not isfinite(scan.ranges[i]) or scan.ranges[i] <= 0):
            raise ValueError('invalid ray offset or return')
        seen.add(dt)
        times.add(dt)
        if intervals is not None:
            if (not isinstance(bound, (list, tuple)) or len(bound) != 2
                    or any(type(t) is not int for t in bound)
                    or not 0 <= bound[0] <= dt <= bound[1] < 180_000_000):
                raise ValueError('invalid acquisition interval')
            times.update(bound)
            errors[i] = max(dt-bound[0], bound[1]-dt) / 1e9
    if not seen:
        raise ValueError('no measured rays')
    ordered = sorted(times)
    stamps = [stamp + t/1e9 for t in ordered]
    if stamps[-1] > now or any(a >= b for a, b in zip(stamps, stamps[1:])):
        raise ValueError('future or unresolved ray time')
    aligned = dict(zip(ordered, _align(stamps, poses), strict=True))
    return ([aligned.get(dt) for dt in offsets], aligned[0], aligned[ordered[-1]],
            errors, intervals is None or any(errors))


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
    hit_errors: tuple
    timing_uncertain: bool

    def beyond(self, i, outer):
        depth = self.scan.ranges[i]
        return self.scan.valid(depth) and depth < self.scan.maximum and depth > outer

    def sees(self, tile, laser=None, *, limits=None):
        # Enlarge the target by worst intra-scan motion. No interpolation
        # through missing beams, including at the circular seam.
        if self.timing_uncertain:
            return False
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
                if limits is not None and view.outer_m > limits.get(i, 0.):
                    limits[i] = view.outer_m
                if not self.beyond(i, view.outer_m):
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
        self._ray_limits = None
        self._last_now = 0.
        self._valid = False

    def add(self, scan, stamp_s, poses, *, time_increment_s=0., now_s, visibility_scan=None,
            ray_offsets_ns=None, ray_intervals_ns=None):
        """Stamp is the sweep origin, on the same local time axis as poses.

        Supply either a uniform increment or per-bin offsets from ray_timing.
        Only independently established exact intervals permit visibility in
        the per-bin mode. A fitted receipt ceiling is not an exact interval.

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
        if ray_offsets_ns is None:
            if ray_intervals_ns is not None:
                raise ValueError('intervals require ray offsets')
            times = [stamp_s+i*time_increment_s for i in range(len(scan.ranges))]
            if times[-1] > now_s:
                raise ValueError('future ray')
            trajectory = list(_align(times, poses))
            first, base = trajectory[0], trajectory[-1]
            errors, uncertain = None, False
        else:
            if time_increment_s:
                raise ValueError('cannot mix source offsets and a uniform increment')
            trajectory, first, base, errors, uncertain = _source_poses(
                scan, stamp_s, poses, ray_offsets_ns, ray_intervals_ns, now_s)
        if self.frames:
            last = self.frames[-1].base
            if stamp_s <= last.stamp_s:
                raise ValueError('overlapping or repeated scans')
            _check_pair(last, first)
        lx, ly = base.transform(*self.offset)
        drift = rotation = 0.
        hits, rays, hit_errors = [], [], []
        for i, p in enumerate(trajectory):
            if p is None:
                rays.append(None)
                continue
            ox, oy = p.transform(*self.offset)
            drift = max(drift, hypot(ox-lx, oy-ly))
            rotation = max(rotation, abs(wrap(p.yaw_deg-base.yaw_deg)))
            a = radians(p.yaw_deg+scan.angle(i))
            rays.append((ox, oy, cos(a), sin(a)))
            d = scan.ranges[i]
            # Preserve positive sub-minimum echoes as blockers too.
            if 0 < d <= scan.maximum:
                hits.append((ox+d*cos(a), oy+d*sin(a)))
                if errors is not None:
                    # The same translation and angular limits as _check_pair.
                    arm = hypot(*self.offset)+d
                    speed_bound = _MAX_SPEED_M_S + radians(_MAX_YAW_DEG_S)*arm
                    hit_errors.append(errors[i]*speed_bound)
        while self.frames and now_s-self.frames[0].stamp > 1.+EPS:
            self.frames.popleft()
        self.frames.append(_Frame(view, stamp_s, base, (lx, ly, base.yaw_deg),
                                  drift, rotation, tuple(hits), tuple(rays),
                                  tuple(hit_errors), uncertain))
        self._last_now = now_s
        self._valid = True

    def report(self, *, now_s, length_m=.75, heading_deg=0.):
        """Counts refer to covering disks, except occupied counts measured echoes."""
        return self._evaluate(now_s, length_m, heading_deg, current_only=False)

    def has_current_view(self, *, now_s, length_m=.75, heading_deg=0.):
        """Exactly report()['state'] == 'current', without diagnostic counts or turns."""
        return self._evaluate(now_s, length_m, heading_deg, current_only=True)

    def _evaluate(self, now_s, length_m, heading_deg, *, current_only):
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
        # A 1-degree grid can place narrow far tiles between all LDS-02
        # beams even in a complete revolution. Align those sectors to the
        # actual beam centres and cover at least their full angular cells.
        # Do not close partial sweeps, invent rays or change the depth test.
        scan = current.scan
        angles, padding = range(360), 0.
        # The observed 221-bin turn has a 1.629 degree pitch. Check
        # the grid size independently of float32 angle rounding.
        if (scan.full_turn and 221 <= len(scan.ranges) <= 240
                and 1.5-EPS <= scan.step <= 360./221+EPS):
            seam = 360. - (len(scan.ranges)-1)*scan.step
            padding = (max(scan.step, seam)-1.)/2
            angles = (wrap(scan.angle(i)-heading_deg) for i in range(len(scan.ranges)))
        sweep = Capsule(length_m, self.radius, (ox*c+oy*s, oy*c-ox*s), 0., padding)
        counts = dict(occupied=0, unknown=0, recent=0, current=0)
        for f in frames:
            for i, (x, y) in enumerate(f.hits):
                margin = f.hit_errors[i] if f.hit_errors else 0.
                dx, dy = x-base.x, y-base.y
                u, v = c*dx+s*dy, c*dy-s*dx
                if hypot(u-min(length_m, max(0., u)), v) <= self.radius+margin+EPS:
                    if current_only:
                        return False
                    counts['occupied'] += 1

        if current.timing_uncertain:
            if current_only:
                return False
            state = 'occupied' if counts['occupied'] else 'unknown'
            return dict(state=state, counts=counts, turn_deg=None, turn_state=state,
                        timing_uncertain=True, motion_authorized=False)

        limits = None
        if current_only:
            # Reuse only exact ray/target geometry, never the clearance decision.
            # All hits above and every required depth below are checked anew.
            # A partial set can veto, never admit.
            key = (sweep, heading, base.x, base.y, current.laser, current.drift,
                   current.rotation, scan.start, scan.step, scan.minimum, scan.maximum,
                   current.rays)
            if self._ray_limits is not None and self._ray_limits[0] == key:
                _, required, complete = self._ray_limits
                if not all(current.beyond(i, depth) for i, depth in required.items()):
                    return False
                if complete:
                    return True
            limits = {}
        else:
            others = [f for f in frames[:-1] if _different_view(f.laser, current.laser)]
        missing = []
        for angle in angles:
            interval = sweep.at(angle)['forward']['possible_new_m']
            if interval is None:
                continue
            for x, y, r in _tiles(angle+heading, interval, 0., padding):
                tile = lx+x, ly+y, r
                if current.sees(tile, limits=limits):
                    counts['current'] += 1
                elif current_only:
                    self._ray_limits = key, limits, False
                    return False
                else:
                    missing.append(tile)
                    seen = any(f.sees(tile) for f in others)
                    counts['recent' if seen else 'unknown'] += 1
        if current_only:
            if not counts['current']:
                return False
            self._ray_limits = key, limits, True
            return True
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
