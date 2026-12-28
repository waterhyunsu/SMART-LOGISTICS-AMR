"""BENCH only: one admitted leg, one local monotonic clock, no ROS or I/O.

The caller supplies every odometry sample and issued command in consecutive
paired frames. map_xy is localized at odom_stamp. A map plan may update much
more slowly, but every frame must identify the exact plan currently in use.
Pass the returned PlanSample (including None on failure) to FieldNavigation.
BudgetBench owns segment clearance, limits and the initial grant check.
"""
from dataclasses import dataclass
import math
import re

from .budget_bench import BudgetBench, PlanSample, _number, _ns, sample_current


@dataclass(frozen=True)
class PlanUpdate:
    goal_id: str
    plan_id: str
    revision: str
    stamp: float
    path: tuple  # map-frame XY polyline


@dataclass(frozen=True)
class ProgressFrame:
    goal_id: str
    plan_id: str
    revision: str
    plan_stamp: float
    odom_seq: int
    odom_stamp: float
    odom: tuple  # continuous local x, y, yaw, not map localization
    command_seq: int
    command_stamp: float
    command: tuple  # linear m/s, angular rad/s held until the next change
    map_xy: tuple


def _vector(value, size):
    return type(value) is tuple and len(value) == size and all(map(_number, value))


def _remaining(path, xy):
    """Project onto a unique nearby branch. Never jump across a loop or a gap."""
    nearest = math.inf
    result = None
    last_near = None
    for i, (a, b) in enumerate(zip(path, path[1:])):
        dx, dy = b[0] - a[0], b[1] - a[1]
        length_sq = dx * dx + dy * dy
        if not _number(length_sq) or length_sq <= 0:
            return None
        t = ((xy[0] - a[0]) * dx + (xy[1] - a[1]) * dy) / length_sq
        if not math.isfinite(t):
            return None
        point = a if t <= 0 else b if t >= 1 else (a[0] + t * dx, a[1] + t * dy)
        distance = math.dist(xy, point)
        if distance > .08:
            continue
        if last_near is not None and (i != last_near + 1 or math.dist(xy, a) > .08):
            return None  # The path leaves this neighborhood before returning.
        last_near = i
        # Adjacent segments can share the same vertex. A tie between two
        # different positions on the polyline has no reliable remaining length.
        cursor = i + min(1., max(0., t))
        if abs(distance - nearest) <= 1e-9 and result and cursor != result[0]:
            return None
        if distance < nearest:
            nearest = distance
            result = cursor, point
    if result is None:
        return None
    cursor, point = result
    return (point, *path[min(int(cursor) + 1, len(path)-1):])


class ProgressObserver:
    """Produce plan-bound budget inputs. A missed frame invalidates this leg."""

    def __init__(self, goal_id, plan_id, revision, granted_path, target_xy):
        if (not BudgetBench.valid_grant(goal_id, granted_path)
                or not BudgetBench.valid_grant(plan_id, granted_path)
                or type(revision) is not str or not re.fullmatch('[A-Za-z0-9_-]{1,128}', revision)
                or not _vector(target_xy, 2)):
            raise ValueError('invalid progress binding')
        self._identity = goal_id, plan_id, revision
        self._grant, self._target = granted_path, target_xy
        self._plan = self._prev = self._now = self.reason = None
        self._observed = self._issued = self._turned = self._issued_turn = 0.

    def _matches(self, item):
        return (item.goal_id, item.plan_id, item.revision) == self._identity

    def _reject(self, reason):
        self.reason = reason
        return None

    def sample(self, now, frame, update=None):
        if self.reason:
            return None
        prev = self._prev
        if (type(frame) is not ProgressFrame or not self._matches(frame)
                or not _vector(frame.odom, 3) or abs(frame.odom[2]) > math.pi
                or not _vector(frame.command, 2) or not _vector(frame.map_xy, 2)
                or not 0 <= frame.command[0] <= .03 or abs(frame.command[1]) > .10):
            return self._reject('invalid frame')
        if prev and _ns(now) <= _ns(self._now):
            return self._reject('clock did not advance')
        for stream in ('odom', 'command'):
            stamp, seq = getattr(frame, stream + '_stamp'), getattr(frame, stream + '_seq')
            if type(seq) is not int or seq < 1 or not sample_current(now, stamp):
                return self._reject(stream + ' missing or expired')
            if prev:
                old = getattr(prev, stream + '_stamp')
                if (seq != getattr(prev, stream + '_seq') + 1 or _ns(stamp) <= _ns(old)
                        or not sample_current(now, old)):
                    return self._reject(stream + ' discontinuity')
        if update is not None:
            if (type(update) is not PlanUpdate or not self._matches(update)
                    or not sample_current(now, update.stamp)
                    or not BudgetBench.valid_grant(update.plan_id, update.path)
                    or math.dist(update.path[0], frame.map_xy) > .08
                    or math.dist(update.path[-1], self._target) > .08
                    or (self._plan and _ns(update.stamp) <= _ns(self._plan.stamp))):
                return self._reject('invalid plan update')
            self._plan = update
        if self._plan is None or _ns(frame.plan_stamp) != _ns(self._plan.stamp):
            return self._reject('unobserved plan')
        path = _remaining(self._plan.path, frame.map_xy)
        if not path:
            return self._reject('ambiguous remaining path')
        if prev is None:
            if self._plan.path != self._grant or any(frame.command):
                return self._reject('expected granted path at rest')
            path = self._grant
        else:
            step = math.dist(prev.odom[:2], frame.odom[:2])
            if not math.isfinite(step) or math.dist(prev.map_xy, frame.map_xy) > step + .08:
                return self._reject('map pose discontinuity')
            self._observed += step
            self._turned += abs(math.remainder(frame.odom[2] - prev.odom[2], math.tau))
            dt = (_ns(frame.command_stamp) - _ns(prev.command_stamp)) * 1e-9
            self._issued += abs(prev.command[0]) * dt
            self._issued_turn += abs(prev.command[1]) * dt
        # Charge the held interval through now without adding it twice on the
        # next tick. Reject late events which would revise an accounted interval.
        if prev and _ns(frame.command_stamp) < _ns(self._now):
            return self._reject('late command change')
        held = (_ns(now) - _ns(frame.command_stamp)) * 1e-9
        issued = self._issued + abs(frame.command[0]) * held
        turn = max(self._turned, self._issued_turn + abs(frame.command[1]) * held)
        self._prev, self._now = frame, now
        return PlanSample(*self._identity, min(frame.odom_stamp, frame.command_stamp),
                          path, self._observed, issued, turn)
