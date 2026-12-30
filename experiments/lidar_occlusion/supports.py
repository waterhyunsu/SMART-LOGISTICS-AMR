"""Separate measured self returns in the perception view, never in the stop path."""
from dataclasses import dataclass, replace
from itertools import pairwise
from math import atan2, cos, degrees, hypot, nan, radians, sin, sqrt

from .field import MIN_M, NEAR_M, TURN_EPS_DEG
from .occlusion import Scan, Sector, observe, post, wrap


@dataclass(frozen=True)
class Support:
    """A measured round post at scan height, in the laser frame, in metres."""

    forward: float
    left: float
    diameter: float
    uncertainty_m: float = 0.  # bound on centre displacement plus radius error

    def __post_init__(self):
        d = hypot(self.forward, self.left)
        # Limit the model to thin supports close to this platform. Reject
        # centimetre/mm input mistakes rather than generating a wide mask.
        if not (0 < self.diameter <= .02 and self.diameter < d <= NEAR_M):
            raise ValueError("expected a measured Waffle Pi support in metres")
        if not 0 <= self.uncertainty_m < d - self.diameter / 2:
            raise ValueError("invalid support survey uncertainty")

    @property
    def shadow(self):
        return post(degrees(atan2(self.left, self.forward)),
                    hypot(self.forward, self.left), self.diameter + 2 * self.uncertainty_m)

    def contains_return(self, angle, distance):
        """True only inside the post for every allowed survey error."""
        return self._region(angle, distance) == "core"

    def _region(self, angle, distance):
        """Classify the endpoint against the outer and inner survey discs."""
        a = radians(angle)
        along = self.forward * cos(a) + self.left * sin(a)
        across = abs(self.left * cos(a) - self.forward * sin(a))
        outer = .5 * self.diameter + self.uncertainty_m
        if along <= 0 or across > outer:
            return None
        half = sqrt(outer**2 - across**2)
        earliest = along - half
        # Only tolerate float32 roundoff at the measured range.
        if not earliest - 1e-8 <= distance <= along + half + 1e-8:
            return None

        inner = .5 * self.diameter - self.uncertainty_m
        if across >= inner:
            return "uncertain"
        half = sqrt(inner**2 - across**2)
        # Use the latest possible near face and cap depth at 10 mm
        # from the earliest possible face. Never expand toward the laser.
        if along - half - 1e-8 <= distance <= min(along + half, earliest + .010) + 1e-8:
            return "core"
        return "uncertain"


@dataclass(frozen=True)
class SupportReview:
    raw: Scan
    view: Scan
    shadows: tuple[Sector, ...]
    self_hits: tuple[int, ...]
    candidate_pair: tuple[int, ...]
    near_hits: tuple[int, ...]
    ambiguous_hits: tuple[int, ...]

    @property
    def motion_authorized(self):
        return False

    def observe(self, target, limit_m):
        return observe(self.view, target, self.shadows, limit_m)


def _rear_pair(scan, near_hits):
    """Diagnostic signature from the field recordings. Never a rejection rule."""
    near = [(i, wrap(scan.angle(i)), round(scan.ranges[i] * 1000)) for i in near_hits
            if 117 <= wrap(scan.angle(i)) <= 127]
    if scan.full_turn and near:
        near.append(near[0])
    # An extra return before or after a pair must not make it eligible
    # for removal. An intervening close beam already vetoes both hits.
    # Field sweeps also show a second, deeper echo up to three beams
    # later. Protect both endpoints even if a support fits the first one.
    for (i, a, first), (j, b, second) in pairwise(near):
        gap = (j - i) % len(scan.ranges) if scan.full_turn else j - i
        if (119.4 - TURN_EPS_DEG <= a <= 121.8 + TURN_EPS_DEG
                and 122.2 - TURN_EPS_DEG <= b <= 124.4 + TURN_EPS_DEG and gap in (1, 2, 3)
                and 163 <= first <= 164 and 184 <= second <= 214):
            return i, j
    return ()


def review(scan: Scan, supports=(), *, shadows=()):
    """Keep all raw evidence. Separate only isolated, unambiguous survey hits.

    A near cluster can be a real obstacle crossing a post. Both adjacent
    beams must be valid and distant before a match can become unobserved.
    """
    if not isinstance(scan.ranges, tuple):
        scan = replace(scan, ranges=tuple(scan.ranges))
    supports = tuple(supports)
    near = tuple(i for i, r in enumerate(scan.ranges) if scan.valid(r) and r <= NEAR_M)
    pair = _rear_pair(scan, near)
    sectors = tuple(shadows) + tuple(s.shadow for s in supports)
    n = len(scan.ranges)

    def distant(index):
        if not scan.full_turn and not 0 <= index < n:
            return False
        value = scan.ranges[index % n]
        # LD08 metadata can advertise 100 m even on an LDS-02.
        return scan.valid(value) and NEAR_M < value < min(scan.maximum, 8.)

    hits, ambiguous = [], []
    for i in near:
        value = scan.ranges[i]
        regions = [s._region(scan.angle(i), value) for s in supports]
        if not any(regions):
            continue
        if (regions.count("core") == 1 and "uncertain" not in regions
                and i not in pair and value >= MIN_M and distant(i - 1) and distant(i + 1)):
            hits.append(i)
        else:
            ambiguous.append(i)

    view = scan
    if hits:
        ranges = list(scan.ranges)
        for i in hits:
            ranges[i] = nan
        view = replace(scan, ranges=tuple(ranges))
    return SupportReview(raw=scan, view=view, shadows=sectors, self_hits=tuple(hits),
                         candidate_pair=pair, near_hits=near, ambiguous_hits=tuple(ambiguous))
