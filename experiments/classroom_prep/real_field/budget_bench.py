"""Plan-bound limits shared by the owner and the isolated memory bench."""
from dataclasses import dataclass
import math
import re


ROUTE = ('HOME', 'S1', 'S2', 'G1', 'G2', 'HOME')


def estimate(planned_m):
    """Mirror the driver-side study. Use unrounded length for both bounds."""
    if type(planned_m) not in (int, float) or not .16 < planned_m <= 5.:
        raise ValueError('outside plan study range')
    distance = max(.90, planned_m * 1.10)
    return distance, 105 + math.ceil((distance-.90)/.03)


@dataclass(frozen=True)
class PlanSample:
    goal_id: str
    plan_id: str
    revision: str
    stamp: float
    path: tuple  # current map-frame XY polyline, starting at the current pose
    observed_m: float
    issued_m: float
    turn_rad: float  # max of cumulative absolute observed and issued angles


@dataclass(frozen=True)
class LegBudget:
    goal_id: str
    plan_id: str
    revision: str
    planned_m: float
    distance_m: float
    duration_s: int
    started: float

    def fits(self, used, turn, elapsed, remaining):
        # Reserve a final 100 ms at the field speed limits, even on a new plan.
        return (0 <= remaining <= 5 and 0 <= used and 0 <= elapsed
                and 0 <= turn and turn + .01 < 6.65
                and used + remaining + .003 < self.distance_m
                and elapsed + remaining/.03 + .1 < self.duration_s)


def _number(value):
    try:
        return type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        return False


def _ns(seconds):
    # Round the two monotonic readings before subtraction. In seconds,
    # 10.18 - 10.0 compares less than 0.18 despite being exactly at expiry.
    if not _number(seconds) or not 0 < seconds < 2**63 / 1_000_000_000:
        return 0
    return round(seconds * 1_000_000_000)


def _fresh(now_ns, stamp_ns):
    return 0 < stamp_ns <= now_ns < stamp_ns + 180_000_000


def sample_current(now, stamp):
    """Shared monotonic 180 ms deadline for field observations and plan updates."""
    return _fresh(_ns(now), _ns(stamp))


class LegMonitor:
    """One non-renewable allowance. The driver independently enforces it."""

    def __init__(self, free_segment):
        # Includes endpoints and robot footprint. Point-only checks let sparse
        # planner output jump across occupied or unknown cells.
        if not callable(free_segment):
            raise ValueError('provide a map-frame swept-segment validator')
        self._free_segment = free_segment
        self._used = set()
        self.reset()

    def reset(self):
        self._last = self.budget = self.remaining = None

    @staticmethod
    def valid_grant(plan_id, path):
        return (type(plan_id) is str and bool(re.fullmatch('[0-9a-f]{32}', plan_id))
                and int(plan_id, 16) != 0 and type(path) is tuple and len(path) >= 2
                and all(type(p) is tuple and len(p) == 2 and all(map(_number, p))
                        for p in path))

    def check(self, sample, ticket, pose, target, now):
        # A new local progress observation every tick, not a republished
        # planner timestamp. Replans change remaining geometry, never the cap.
        if (type(sample) is not PlanSample
                or sample.goal_id != ticket.goal_uuid or sample.revision != ticket.map_revision
                or not re.fullmatch('[A-Za-z0-9_-]{1,128}', sample.revision)
                or not self.valid_grant(sample.plan_id, sample.path)
                or not all(_number(v) and v >= 0 for v in (
                    sample.observed_m, sample.issued_m, sample.turn_rad))):
            return False
        now_ns, stamp_ns = _ns(now), _ns(sample.stamp)
        if not _fresh(now_ns, stamp_ns):
            return False
        points = sample.path
        if math.dist(points[0], pose[:2]) > .08 or math.dist(points[-1], target[:2]) > .08:
            return False
        connected = (pose[:2], *points, target[:2])
        if not all(self._free_segment(a, b) is True for a, b in zip(connected, connected[1:])):
            return False
        length = sum(math.dist(a, b) for a, b in zip(connected, connected[1:]))
        if self.budget is None:
            if (sample.plan_id in self._used or sample.observed_m or sample.issued_m
                    or sample.turn_rad or not .16 < length <= 5):
                return False
            self.budget = LegBudget(sample.goal_id, sample.plan_id, sample.revision,
                                    length, *estimate(length), now)
            self._used.add(sample.plan_id)
        else:
            prev = self._last
            if (sample.plan_id != self.budget.plan_id or sample.goal_id != self.budget.goal_id
                    or stamp_ns <= _ns(prev.stamp) or not _fresh(now_ns, _ns(prev.stamp))
                    or sample.observed_m < prev.observed_m or sample.issued_m < prev.issued_m
                    or sample.turn_rad < prev.turn_rad):
                return False
        self._last = sample
        self.remaining = length
        return self.budget.fits(max(sample.observed_m, sample.issued_m), sample.turn_rad,
                                now-self.budget.started, length)

    def current(self, now):
        if self._last is None or not sample_current(now, self._last.stamp):
            return False
        live = getattr(self._free_segment, 'current', None)
        return live is None or live() is True


class BudgetBench(LegMonitor):
    """Only valid as BOTH driver and transport on a dedicated BENCH ledger."""
    status_gid = b'b' * 16

    def __init__(self, free_segment):
        super().__init__(free_segment)
        self.goal_id = None
        self.state = 'idle'
        self.revoked = False

    def available(self):
        return True

    def bind(self, goal_id, status_gid):
        return (self.state == 'idle' and self.budget is not None
                and self.budget.goal_id == goal_id and self.status_gid == status_gid)

    def send(self, target, *, goal_id, admit):
        if not admit():
            return None
        self.goal_id, self.state, self.revoked = goal_id, 'active', False
        return goal_id

    def poll(self):
        return self.state

    def cancel(self):
        self.state = 'canceled'

    def revoke(self, goal_id):
        self.revoked = True

    def release(self, goal_id):
        if not self.revoked or goal_id != self.goal_id:
            return False
        self.state = 'idle'
        self.reset()
        return True
