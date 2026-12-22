"""Separate measured self returns in the perception view, never in the stop path."""
from dataclasses import dataclass, replace
from itertools import pairwise
from math import atan2, cos, degrees, hypot, isfinite, nan, radians, sin, sqrt

from .field import MIN_M, NEAR_M, TURN_EPS_DEG
from .occlusion import Scan, Sector, observe, post, wrap


@dataclass(frozen=True)
class Support:
    """A measured round post at scan height, in the laser frame, in metres."""

    forward: float
    left: float
    diameter: float

    def __post_init__(self):
        d = hypot(self.forward, self.left)
        # Limit the model to thin supports close to this platform. Reject
        # centimetre/mm input mistakes rather than generating a wide mask.
        if not (0 < self.diameter <= .02 and self.diameter < d <= NEAR_M):
            raise ValueError("expected a measured Waffle Pi support in metres")

    @property
    def shadow(self):
        return post(degrees(atan2(self.left, self.forward)),
                    hypot(self.forward, self.left), self.diameter)

    def contains_return(self, angle, distance):
        """Strict ray/disc intersection, without expanding into free space."""
        a = radians(angle)
        along = self.forward * cos(a) + self.left * sin(a)
        across = self.left * cos(a) - self.forward * sin(a)
        half_chord_sq = (.5 * self.diameter)**2 - across**2
        if along <= 0 or half_chord_sq <= 0:
            return False
        half = sqrt(half_chord_sq)
        # Only allow a floating-point roundoff margin. Never subtract the
        # sensor's ±10 mm accuracy from the predicted near face.
        entry = along - half
        return entry - 1e-8 <= distance <= min(along + half, entry + .010) + 1e-8


@dataclass(frozen=True)
class SupportReview:
    view: Scan
    shadows: tuple[Sector, ...]
    self_hits: tuple[int, ...]
    candidate_pair: tuple[int, ...]

    @property
    def motion_authorized(self):
        return False

    def observe(self, target, limit_m):
        return observe(self.view, target, self.shadows, limit_m)


def _rear_pair(scan):
    """Diagnostic signature from the field recordings. Never a rejection rule."""
    near = [(i, wrap(scan.angle(i)), round(value * 1000))
            for i, value in enumerate(scan.ranges)
            if scan.valid(value) and value <= NEAR_M and 117 <= wrap(scan.angle(i)) <= 127]
    if scan.full_turn and near:
        near.append(near[0])
    # An extra return before or after a pair must not make it eligible
    # for removal. An intervening close beam already vetoes both hits.
    for (i, a, first), (j, b, second) in pairwise(near):
        gap = (j - i) % len(scan.ranges) if scan.full_turn else j - i
        if (119.4 - TURN_EPS_DEG <= a <= 121.8 + TURN_EPS_DEG
                and 122.2 - TURN_EPS_DEG <= b <= 124.3 + TURN_EPS_DEG and gap in (1, 2)
                and 163 <= first <= 164 and 185 <= second <= 187):
            return i, j
    return ()


def review(scan: Scan, supports=(), *, shadows=()):
    """Use only surveyed posts. An empty survey preserves all raw returns.

    A near cluster can be a real obstacle crossing a post. Only an isolated
    return bounded by two valid, distant beams may be marked unobserved.
    The observer still treats any remaining obstacle as higher priority.
    """
    supports = tuple(supports)
    pair = _rear_pair(scan)
    sectors = tuple(shadows) + tuple(s.shadow for s in supports)
    if not supports:
        return SupportReview(scan, sectors, (), pair)

    n = len(scan.ranges)

    def distant(index):
        if not scan.full_turn and not 0 <= index < n:
            return False
        value = scan.ranges[index % n]
        return scan.valid(value) and value > NEAR_M

    hits = []
    for i, value in enumerate(scan.ranges):
        if (i in pair or not scan.valid(value) or not MIN_M <= value <= NEAR_M
                or not distant(i - 1) or not distant(i + 1)):
            continue
        if sum(p.contains_return(scan.angle(i), value) for p in supports) == 1:
            hits.append(i)

    if hits:
        ranges = list(scan.ranges)
        for i in hits:
            ranges[i] = nan
        scan = replace(scan, ranges=tuple(ranges))
    return SupportReview(scan, sectors, tuple(hits), pair)
