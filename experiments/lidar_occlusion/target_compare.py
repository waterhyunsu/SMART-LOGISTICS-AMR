"""Offline same-pose target controls. No ROS, masking or motion decisions."""
from dataclasses import dataclass
from math import isfinite

from .field import NEAR_M
from .occlusion import Scan, wrap
from .supports import review


@dataclass(frozen=True)
class Window:
    frames: int
    matched: int   # raw target-band return, once per frame
    farther: int   # every sampled ray observed beyond target
    unknown: int   # missing coverage or at least one invalid ray
    masked: int    # target-band ray removed by proposed analysis view
    near: int      # raw positive <= 30 cm, even below range_min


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
                and 5 * self.during.matched >= 4 * self.during.frames):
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
    supports = tuple(supports)
    last = 0

    def summarize(messages):
        nonlocal last
        frames = matched = farther = unknown = masked = near = 0
        for msg in messages:
            stamp = msg.header.stamp
            t = stamp.sec * 10**9 + stamp.nanosec
            if (msg.header.frame_id != 'base_scan' or not 0 <= stamp.nanosec < 10**9
                    or t <= last or (frames and t - last >= 10**9)):
                raise ValueError('expected ordered base_scan windows without internal gaps')
            last = t
            scan = Scan.from_laserscan(msg)
            if not scan.minimum <= low < high < scan.maximum:
                raise ValueError('target band outside sensing range')
            frames += 1
            rays = [(i, r) for i, r in enumerate(scan.ranges)
                    if abs(wrap(scan.angle(i) - bearing_deg)) <= 1.]
            near += any(0 < r <= NEAR_M for _, r in rays)
            hits = {i for i, r in rays if low <= r <= high}
            matched += bool(hits)
            if hits and supports:
                masked += bool(hits.intersection(review(scan, supports).self_hits))
            if (not rays or scan.step > 2. or len(scan.ranges) * scan.step < 355
                    or any(not scan.valid(r) for _, r in rays)):
                unknown += 1
            elif all(r > high + tolerance_m for _, r in rays):
                farther += 1
        if frames < 5:
            raise ValueError('need at least five frames per window')
        return Window(frames, matched, farther, unknown, masked, near)

    return Contrast(summarize(before), summarize(during), summarize(after))
