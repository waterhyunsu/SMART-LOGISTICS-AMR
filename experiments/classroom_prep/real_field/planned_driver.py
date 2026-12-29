"""Local plan-bound link to an independently clocked continuous watchdog.

The port owns hardware cut-off, command association and its own sensors. Its
exchange must be bounded. No default hardware implementation or auto-approval.
Source stamps on status/heartbeat are in the owner's monotonic domain. Board
timestamps are opaque to the owner except for ordering on that device.
"""
from dataclasses import dataclass
import math
from typing import Protocol

from .budget_bench import LegBudget, LegMonitor, sample_current
from .progress import PlanUpdate, ProgressFrame, ProgressObserver


@dataclass(frozen=True)
class Progress:
    frame: ProgressFrame
    update: PlanUpdate | None = None


@dataclass(frozen=True)
class Binding:
    leg: LegBudget
    status_gid: bytes


@dataclass(frozen=True)
class Heartbeat:
    binding: Binding
    seq: int
    stamp: float
    remaining_m: float
    # Observed, not an instruction to write to motors.
    issued: tuple


@dataclass(frozen=True)
class Feedback:
    binding: Binding
    seq: int
    stamp: float
    state: str
    zero_ack_ns: int
    read_ns: int
    checked_ns: int


class Watchdog(Protocol):
    mode: str

    def bind(self, binding: Binding) -> bool: ...
    def revoke(self, goal_id: str) -> None: ...
    def exchange(self, heartbeat: Heartbeat) -> Feedback: ...
    def stopped(self, binding: Binding, seq: int) -> Feedback: ...
    def release(self, binding: Binding) -> bool: ...


class ExecutingWatchdog(Watchdog, Protocol):
    """Before an executing goal, inspect fresh stationary data without arming."""
    requires_executing: bool

    def preflight(self, heartbeat: Heartbeat) -> Feedback: ...


class PlannedDriver:
    """One owner and one watchdog. A failed transaction cannot be retried."""

    def __init__(self, port: Watchdog, free_segment, *, clock):
        if port.mode not in ('BENCH', 'REAL') or not callable(clock):
            raise ValueError('expected an explicit driver mode and monotonic clock')
        if port.mode == 'REAL':
            from .field_clearance import SweptClearance
            if type(free_segment) is not SweptClearance:
                raise ValueError('REAL needs reconciled dynamic clearance')
        self._requires_executing = getattr(port, 'requires_executing', False)
        if (type(self._requires_executing) is not bool or
                self._requires_executing and not callable(getattr(port, 'preflight', None))):
            raise ValueError('expected a stationary preflight endpoint')
        self._sweep = free_segment
        self.mode, self._port, self._clock = port.mode, port, clock
        self.monitor = LegMonitor(free_segment)
        self._reset()

    def _reset(self):
        self.monitor.reset()
        self._observer = self._binding = self._heartbeat = self._feedback = None
        self._odom = self._pose = None
        self._seq = 0
        self._live = False
        self._revoked = self._failed = self.moving = False

    def _fail(self):
        self._failed = True
        return False

    @staticmethod
    def _near(last, point):
        # A 180 ms interval cannot explain a jump larger than the entire
        # arrival tolerance under the .03 m/s and .10 rad/s caps.
        return (math.dist(last[:2], point[:2]) <= .08 and
                abs(math.remainder(last[2] - point[2], math.tau)) <= .10)

    def stopped_near(self, pose):
        return self._pose is not None and self._near(self._pose, pose)

    def prepare(self, evidence, ticket, pose, target, grant):
        """Consume the paired measurements once. Never accept caller totals."""
        if (type(evidence) is not Progress or type(evidence.frame) is not ProgressFrame
                or self._revoked or self._failed
                or self.mode == 'REAL' and self._sweep.revision != ticket.map_revision):
            return self._fail()
        frame, update = evidence.frame, evidence.update
        now = self._clock()
        if self._observer is None:
            plan_id, path, stamp = grant
            if (type(update) is not PlanUpdate or update.stamp != stamp or
                    not sample_current(now, stamp)):
                return self._fail()
            self._observer = ProgressObserver(ticket.goal_uuid, plan_id, ticket.map_revision,
                                              path, target[:2])
        sample = self._observer.sample(now, frame, update)
        if (sample is None or math.dist(frame.map_xy, pose[:2]) > .001
                or self._pose and not self._near(self._pose, pose)
                or self._odom and not self._near(self._odom, frame.odom)
                or not self.monitor.check(sample, ticket, pose, target, now)
                or not self.monitor.current(self._clock())):
            return self._fail()
        self._pose, self._odom = pose, frame.odom
        self._heartbeat = sample.stamp, frame.command
        return True

    def bind(self, goal_id, status_gid):
        leg = self.monitor.budget
        if (self._binding or self._failed or self._revoked or not leg or leg.goal_id != goal_id
                or self._port.mode != self.mode or not self.monitor.current(self._clock())):
            return self._fail()
        self._binding = Binding(leg, status_gid)
        if self._port.bind(self._binding) is not True:
            return self._fail()
        # The UUID is reserved, but Nav2 has not received the goal yet.
        return self.advance(executing=False)

    def _accept(self, report, *, stopping):
        last = self._feedback
        early = (not stopping and self.mode == 'REAL' and self._requires_executing
                 and self._live and self.moving and type(report) is Feedback
                 and report.state == 'stopping' and report.zero_ack_ns == report.checked_ns)
        if (self._port.mode != self.mode or type(report) is not Feedback
                or report.binding != self._binding
                or type(report.seq) is not int or report.seq != self._seq
                or not sample_current(self._clock(), report.stamp)
                or any(type(t) is not int or not 0 <= t < 2**63 for t in
                       (report.zero_ack_ns, report.read_ns, report.checked_ns))
                or not 0 < report.read_ns <= report.checked_ns
                or report.checked_ns - report.read_ns >= 180_000_000
                or report.zero_ack_ns > report.checked_ns
                or (last and not last.zero_ack_ns and report.zero_ack_ns
                    and report.zero_ack_ns <= last.checked_ns)
                or (last and (not sample_current(self._clock(), last.stamp)
                              or report.stamp <= last.stamp or report.checked_ns <= last.checked_ns
                              or report.read_ns <= last.read_ns))
                or (not early and report.state not in ('pending', 'confirmed'))
                or (not stopping and not early and (report.state != 'pending' or report.zero_ack_ns))
                or (last and last.zero_ack_ns and report.zero_ack_ns != last.zero_ack_ns)
                or (last and last.state == 'confirmed' and report.state != 'confirmed')
                or (report.state == 'confirmed' and not 0 < report.zero_ack_ns < report.read_ns)):
            return self._fail()
        self._feedback = report
        return True

    def advance(self, *, executing=False):
        if (self._failed or self._revoked or not self._binding or self._port.mode != self.mode
                or (self._feedback and self._feedback.state == 'stopping')
                or not self._heartbeat or not self.monitor.current(self._clock())):
            return self._fail()
        stamp, issued = self._heartbeat
        if (type(executing) is not bool or
                getattr(self._port, 'requires_executing', False) is not self._requires_executing):
            return self._fail()
        inspect = self._requires_executing and not executing
        if self._requires_executing and ((inspect and self._live) or (not self._live and any(issued))):
            return self._fail()
        if any(issued):
            self.moving = True
        self._heartbeat = None
        self._seq += 1
        beat = Heartbeat(self._binding, self._seq, stamp, self.monitor.remaining, issued)
        # Preflight consumes a sequence and the same freshness budget as live
        # exchange. Never forward it to a worker requiring EXECUTING evidence.
        poll = self._port.preflight if inspect else self._port.exchange
        if not self._accept(poll(beat), stopping=False):
            return False
        if self._feedback.stamp < stamp or not self.current():
            return self._fail()
        self._live = not inspect
        return True

    def current(self):
        now = self._clock()
        return (self._port.mode == self.mode and not self._failed
                and not self._revoked and self._feedback is not None
                and self.monitor.current(now) and sample_current(now, self._feedback.stamp))

    def revoke(self, goal_id):
        # May also be called before binding. The port must never act on a
        # different reservation. No waiting for a response on this path.
        self._revoked = True
        self._port.revoke(goal_id)

    def observe_stop(self):
        if self._failed or not self._revoked or not self._binding or self._port.mode != self.mode:
            return self._fail()
        self._seq += 1
        return self._accept(self._port.stopped(self._binding, self._seq), stopping=True)

    def release(self, goal_id):
        if (self._failed or not self._revoked or not self._binding or self._port.mode != self.mode
                or goal_id != self._binding.leg.goal_id or self._feedback is None
                or self._feedback.state != 'confirmed'
                or not sample_current(self._clock(), self._feedback.stamp)
                or self._port.release(self._binding) is not True
                or self._port.mode != self.mode
                or not sample_current(self._clock(), self._feedback.stamp)):
            return self._fail()
        self._reset()
        return True
