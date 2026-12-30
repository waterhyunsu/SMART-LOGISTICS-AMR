"""Static, fixed-origin SIM. All angles are degrees, distances are metres."""
from array import array
from dataclasses import dataclass
from itertools import groupby
from math import asin, degrees, isfinite

from .field import MAX_M, MIN_M, NEAR_M, TURN_EPS_DEG, validate_geometry

EPS = 1e-6  # float32 scan angles in the Gazebo samples


def wrap(angle):
    return (angle + 180) % 360 - 180


@dataclass(frozen=True)
class Sector:
    center: float
    half: float

    def __post_init__(self):
        if not isfinite(self.center) or not 0 <= self.half <= 180:
            raise ValueError("invalid angular sector")

    def overlaps(self, other):
        return abs(wrap(self.center - other.center)) <= self.half + other.half + EPS


def post(bearing, distance, diameter):
    """Tangent rays of a round post in the laser frame."""
    if not (isfinite(distance) and 0 < diameter < 2 * distance):
        raise ValueError("invalid post geometry")
    return Sector(bearing, degrees(asin(diameter / (2 * distance))))


@dataclass(frozen=True)
class Scan:
    yaw: float  # absolute heading of the laser frame in the static scene
    start: float
    step: float
    ranges: tuple[float, ...]
    minimum: float = MIN_M
    maximum: float = 8.

    def __post_init__(self):
        if not (all(map(isfinite, (self.yaw, self.start, self.step, self.maximum)))
                and 0 <= self.minimum < self.maximum and 0 < self.step < 180
                and len(self.ranges) >= 2
                and self.step * (len(self.ranges) - 1) < 360 - TURN_EPS_DEG):
            raise ValueError("invalid scan geometry; use increasing, non-duplicate rays")

    @classmethod
    def from_laserscan(cls, msg, *, yaw=0.):
        """Copy the measured rays and bounds for offline analysis. Yaw is in degrees."""
        validate_geometry(msg)
        return cls(yaw, degrees(msg.angle_min), degrees(msg.angle_increment),
                   tuple(msg.ranges), msg.range_min, msg.range_max)

    @property
    def full_turn(self):
        # The last-to-first gap can be shorter than one nominal step.
        return len(self.ranges) * self.step >= 360 - TURN_EPS_DEG

    def angle(self, i):
        return self.start + i * self.step

    def valid(self, value):
        return value > 0 and self.minimum <= value <= self.maximum

    def measured(self, value):
        """LDS-02 direct evidence excludes saturation, even under LD08's 0..100 m metadata.

        Check raw positive near hits separately before using this for visibility.
        """
        return MIN_M <= value < MAX_M and self.minimum <= value < self.maximum

    def covers(self, local):
        span = len(self.ranges) * self.step
        mid = self.start + (span - self.step) / 2
        return self.full_turn or abs(wrap(local.center - mid)) + local.half <= span / 2 + EPS

    def has_center(self, local):
        return any(abs(wrap(self.angle(i) - local.center)) <= local.half + EPS
                   for i in range(len(self.ranges)))

    def suspect_at(self, angle, near_m):
        # Match by bearing, even if a subsequent scan has a different beam count.
        offset = (angle - self.start) % 360
        if self.full_turn:
            i = min(int(offset / self.step + .5), len(self.ranges) - 1)
            if 360 - offset <= abs(offset - i * self.step):
                i = 0
        else:
            i = int(((offset + self.step / 2) % 360) / self.step)
            if i >= len(self.ranges):
                return False
        r = self.ranges[i]
        return not self.valid(r) or r <= near_m

    def gaps(self, missing):
        """Merge adjacent beam cells, joining the seam only on a full scan."""
        runs = []
        for lost, group in groupby(range(len(self.ranges)), key=missing):
            if lost:
                indices = list(group)
                runs.append((self.angle(indices[0]), self.angle(indices[-1])))
        if (len(runs) > 1 and self.full_turn
                and runs[0][0] == self.start and runs[-1][1] == self.angle(len(self.ranges) - 1)):
            runs[0] = (runs.pop()[0] - 360., runs[0][1])
        return tuple(Sector(wrap((a + b) / 2), min(180, (b - a + self.step) / 2))
                     for a, b in runs)


def detect_fixed(frames, near_m=NEAR_M):
    """Candidate shadows, not a classification of the cause. No bare scan needed."""
    if len(frames) < 2:
        raise ValueError("repeat observations required")
    if not isfinite(near_m) or near_m < 0:
        raise ValueError("invalid near-return threshold")
    near_m = max(near_m, array("f", [near_m])[0])
    grid = frames[0]

    def persistent(i):
        hits = sum(f.suspect_at(grid.angle(i), near_m) for f in frames)
        return 5 * hits >= 4 * len(frames)

    return grid.gaps(persistent)


@dataclass(frozen=True)
class Reading:
    state: str
    nearest_m: float | None


def observe(scan, target, shadows, limit_m):
    """Inspect a world sector in an actual sample. Never predict a free ray."""
    if not scan.minimum <= limit_m <= scan.maximum:
        raise ValueError("limit outside lidar range")
    local = Sector(target.center - scan.yaw, target.half)
    # A cell partly crossing the edge can veto a view. An adjacent beam alone
    # cannot prove that a sub-beam interval was sampled.
    rays = [v for i, v in enumerate(scan.ranges)
            if abs(wrap(scan.angle(i) - local.center)) < local.half + scan.step / 2 - EPS]
    nearest = min((r for r in rays if scan.valid(r)), default=None)
    if nearest is not None and nearest <= max(limit_m, array("f", [limit_m])[0]):
        return Reading('obstacle', nearest)
    if (not scan.has_center(local) or not scan.covers(local) or not all(map(scan.valid, rays))
            or any(local.overlaps(s) for s in shadows)):
        return Reading('unknown', None)
    return Reading('observed', nearest)


def choose_turn(scan, target, shadows, limit_m, *, sim_turn_clear=False,
                candidates=range(-8, 9), margin=.25):
    """Return a relative SIM viewpoint only. No turn without an explicit fixture clearance."""
    if not 0 <= margin <= 180:
        raise ValueError("invalid angular margin")
    if sim_turn_clear is not True or observe(scan, target, shadows, limit_m).state != 'unknown':
        return None
    # Even a transient dropout cannot be counted as available visibility.
    masks = (*shadows, *scan.gaps(lambda i: not scan.valid(scan.ranges[i])))
    for delta in sorted(candidates, key=lambda v: (abs(v), -v)):
        if not 0 < abs(delta) <= 180:
            continue
        view = Sector(target.center - scan.yaw - delta, target.half)
        projected = Sector(view.center, min(180, view.half + margin))
        if (scan.has_center(view) and scan.covers(projected)
                and not any(projected.overlaps(s) for s in masks)):
            return delta
    return None
