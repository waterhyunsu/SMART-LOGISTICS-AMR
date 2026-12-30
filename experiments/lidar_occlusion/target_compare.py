"""Offline same-pose target controls. No ROS, masking or motion decisions."""
from dataclasses import dataclass
from math import ceil, cos, dist, hypot, isfinite, radians

from .field import NEAR_M
from .occlusion import Scan, Sector, wrap
from .supports import review


@dataclass(frozen=True)
class Window:
    frames: int
    matched: int   # raw target-band return, once per frame
    farther: int   # every sampled ray observed beyond target
    unknown: int   # missing coverage or at least one invalid ray
    masked: int    # target-band ray removed by proposed analysis view
    near: int      # raw positive <= 30 cm, even below range_min
    closer: int = 0  # valid foreground return before target band


@dataclass(frozen=True)
class Contrast:
    before: Window
    during: Window
    after: Window

    @property
    def status(self):
        if self.during.masked:
            return 'mask_conflict'
        controls = self.before, self.after
        if any(w.matched for w in controls):
            return 'baseline_overlap'
        if (all(w.farther == w.frames for w in controls) and not self.during.unknown
                and not self.during.closer and 5 * self.during.matched >= 4 * self.during.frames):
            return 'observed_change'
        return 'inconclusive'

    @property
    def motion_authorized(self):
        return False


def target_contrast(before, during, after, *, bearing_deg, distance_m, tolerance_m, supports=()):
    """Three ordered LaserScan windows at one surveyed bearing +/-1 degree.

    Caller verifies sensor identity and stationarity. Repeat at each flank
    separately. Never infer a centre return from a flank.
    """
    if (not all(type(v) in (int, float) and isfinite(v)
                for v in (bearing_deg, distance_m, tolerance_m))
            or not 0 < tolerance_m < distance_m):
        raise ValueError('expected finite bearing and a positive radial band')
    low, high = distance_m - tolerance_m, distance_m + tolerance_m
    sector = Sector(bearing_deg, 1.)
    supports = tuple(supports)
    last = 0

    def summarize(messages):
        nonlocal last
        frames = matched = farther = unknown = masked = near = closer = 0
        for msg in messages:
            t = _stamp(msg)
            if (msg.header.frame_id != 'base_scan' or t <= last
                    or (frames and t - last >= 10**9)):
                raise ValueError('expected ordered base_scan windows without internal gaps')
            last = t
            scan = Scan.from_laserscan(msg)
            if not (scan.measured(low) and scan.measured(high) and low < high):
                raise ValueError('target band outside sensing range')
            frames += 1
            rays = [(i, r) for i, r in enumerate(scan.ranges)
                    if abs(wrap(scan.angle(i) - bearing_deg)) <= 1.]
            near += any(0 < r <= NEAR_M for _, r in rays)
            closer += any(scan.valid(r) and r < low for _, r in rays)
            hits = {i for i, r in rays if low <= r <= high}
            matched += bool(hits)
            if hits and supports:
                masked += bool(hits.intersection(review(scan, supports).self_hits))
            if (not rays or scan.step > 2. or len(scan.ranges) * scan.step < 355
                    or not scan.covers(sector) or any(not scan.measured(r) for _, r in rays)):
                unknown += 1
            elif all(r > high + tolerance_m for _, r in rays):
                farther += 1
        if frames < 5:
            raise ValueError('need at least five frames per window')
        return Window(frames, matched, farther, unknown, masked, near, closer)

    return Contrast(summarize(before), summarize(during), summarize(after))


def _stamp(msg):
    stamp = msg.header.stamp
    if (type(stamp.sec) is not int or type(stamp.nanosec) is not int
            or not 0 <= stamp.nanosec < 10**9):
        raise ValueError('invalid ROS timestamp')
    return stamp.sec * 10**9 + stamp.nanosec


def _scan_end(msg):
    period, increment = msg.scan_time, msg.time_increment
    if not all(isfinite(v) and v >= 0 for v in (period, increment)):
        raise ValueError('invalid scan timing')
    duration = max(period, increment * (len(msg.ranges) - 1))
    if not 0 < duration < 1:
        raise ValueError('need a sub-second sweep duration')
    return _stamp(msg) + ceil(duration * 10**9)


def _check_stationary(odometry, start, end, tolerance_m):
    """Check the whole trial, including target placement and removal."""
    first = last = None
    for msg in odometry:
        t = _stamp(msg)
        if (msg.header.frame_id != 'odom' or msg.child_frame_id != 'base_footprint'
                or t <= 0 or (last is not None and not 0 < t - last < 180_000_000)):
            raise ValueError('expected continuous ordered odometry')
        pose, twist = msg.pose.pose, msg.twist.twist
        p, q = pose.position, pose.orientation
        position = p.x, p.y, p.z
        rotation = q.x, q.y, q.z, q.w
        norm = hypot(*rotation)
        if (not all(map(isfinite, position)) or not .999 <= norm <= 1.001
                or not hypot(twist.linear.x, twist.linear.y, twist.linear.z) <= .02
                or not hypot(twist.angular.x, twist.angular.y, twist.angular.z) <= .05):
            raise ValueError('invalid pose or moving odometry')
        rotation = tuple(v / norm for v in rotation)
        if first is None:
            first, origin, attitude = t, position, rotation
        # q and -q represent the same attitude. Bound excursions from a single
        # reference, not just successive differences that can accumulate.
        dot = sum(a * b for a, b in zip(rotation, attitude))
        if (dist(position, origin) > min(.001, tolerance_m / 2)
                or abs(dot) < cos(radians(.25) / 2)):
            raise ValueError('pose changed during the trial')
        last = t
    if first is None or first > start or last < end:
        raise ValueError('odometry must span first through last beam')


def stationary_target_contrast(before, during, after, *, odometry, bearing_deg,
                               distance_m, tolerance_m, supports=()):
    """Check timestamped ROS odometry before returning a field comparison.

    Caller must verify continuous sensor identity, time base and physical
    stationarity independently. Odometry cannot detect sliding or lifting.
    """
    windows = tuple(map(tuple, (before, during, after)))
    result = target_contrast(*windows, bearing_deg=bearing_deg, distance_m=distance_m,
                             tolerance_m=tolerance_m, supports=supports)
    end = 0
    for window in windows:
        if _stamp(window[0]) <= end:
            raise ValueError('target windows overlap')
        end = max(_scan_end(msg) for msg in window)
    _check_stationary(odometry, _stamp(windows[0][0]), end, tolerance_m)
    return result
