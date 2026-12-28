"""One supervised field trip. HTTP only reserves, the ROS owner calls step().

The driver boundary must independently enforce its stop deadline. No Web
client can set observations, authorize a leg, release a hold or set poses.
"""
from dataclasses import dataclass
from itertools import combinations
import math
import threading
import time
from typing import Protocol
from uuid import uuid4

from mission_manager.navigation_commands import (
    Conditions, NavigationCommands, NavigationError, validate_command, validate_command_id,
)
from mission_manager.stop_window import StopWindow
from .budget_bench import BudgetBench, ROUTE, sample_current


def _valid_gid(gid):
    return isinstance(gid, bytes) and len(gid) in (16, 24) and any(gid)


def _valid_pose(pose):
    return (isinstance(pose, tuple) and len(pose) == 3 and
            all(type(v) in (int, float) and math.isfinite(v) for v in pose)
            and abs(pose[2]) <= math.pi)


@dataclass(frozen=True)
class Observation:
    """Local trusted observations only. Stamp is the oldest input, monotonic seconds."""
    stamp: float
    revision: str
    pose: tuple | None
    voltage: float
    raw_near_hits: int
    hw_ready: bool
    clearance: bool
    localized: bool
    navigation_ready: bool
    continuous_ready: bool
    brake_verified: bool
    comm_loss_verified: bool
    supervised: bool
    logistics_idle: bool
    stopped: bool
    no_active_goal: bool
    no_pending_dispatch: bool
    # Live cross-host check, independent of the local monotonic sample age.
    clock_ok: bool = False
    # Driver ownership from binding through the fresh post-stop report.
    goal_id: str | None = None
    odom_gid: bytes = b''

    def valid(self, now, revision):
        return (_valid_gid(self.odom_gid) and self.revision == revision and _valid_pose(self.pose)
                and sample_current(now, self.stamp)
                and type(self.voltage) in (float, int) and 11.20 <= self.voltage <= 13.
                and type(self.raw_near_hits) is int and self.raw_near_hits == 0
                and all(v is True for v in (
                    self.hw_ready, self.clearance, self.localized, self.navigation_ready,
                    self.continuous_ready, self.brake_verified, self.comm_loss_verified,
                    self.supervised, self.logistics_idle, self.clock_ok)))

    def idle(self):
        return (self.stopped is True and self.no_active_goal is True
                and self.no_pending_dispatch is True)


class Driver(Protocol):
    """One local owner. Binding a stopped session never enables the motors."""
    def bind(self, goal_id: str, status_gid: bytes) -> bool: ...
    def revoke(self, goal_id: str) -> None: ...
    def release(self, goal_id: str) -> bool:
        """True only with independent, current zero-write and wheel proof."""
        ...


class FieldNavigation:
    """Thread-safe API around A's durable ledger, polled from one ROS executor."""

    def __init__(self, path, revision, targets, transport, driver: Driver, *,
                 clock=time.monotonic, clock_ns=time.time_ns, bench=False):
        if not isinstance(revision, str) or not revision.strip():
            raise ValueError('map and targets revision required')
        if type(bench) is not bool:
            raise ValueError('expected explicit boolean mode')
        from .destinations import FieldFiles, validated_ids
        # Long circuits run only against a single in-memory receiver. Never
        # combine this mode with a real transport, a driver or a REAL ledger.
        self._replay = type(transport) is BudgetBench
        if self._replay or type(driver) is BudgetBench:
            if not bench or transport is not driver or set(targets) != set(ROUTE):
                raise ValueError('expected a single isolated five-stop budget bench')
        if not bench:
            if not isinstance(targets, FieldFiles):
                raise ValueError('REAL needs reconciled field files')
            targets = targets.load(revision)
        self._points = {k: tuple(targets[k]) for k in validated_ids(targets)}
        if (not all(_valid_pose(p) for p in self._points.values())
                or any(math.dist(a[:2], b[:2]) <= .16
                       for a, b in combinations(self._points.values(), 2))
                or (not self._replay and any(
                    math.dist(self._points['HOME'][:2], p[:2]) > .90 for p in self._points.values()))):
            raise ValueError('overlapping stops or out-of-budget field pair')
        self._revision = revision
        self._transport, self._driver, self._clock = transport, driver, clock
        self._lock = threading.Lock()
        self._mode = 'BENCH' if bench else 'REAL'
        self._origin = 'HOME'
        self._choices = ROUTE[1:2] if self._replay else tuple(k for k in self._points if k != 'HOME')
        trial = 'BUDGET' if self._replay else self._mode
        self._obs = self._permit = self._ticket = None
        self._sent = self._accepted = self._cancel = self._halted = False
        self._revoked = self._stop_pending = False
        self._claiming = False
        self._claimed_at = None
        self._endpoint = False
        self._clock_ns = clock_ns
        self._finished = self._terminal = self._window = None
        self._odom_gid = self._status_gid = None
        self._ledger = NavigationCommands(path, sample=self._conditions,
                                          dispatch=self._queue, request_cancel=self._interrupt,
                                          clock=clock, ledger_identity=f'{trial}/{revision}')
        # No saved observation or permission survives restart. Only a confirmed
        # arrival can change which stop may be approved after fresh observations.
        last = self._ledger.last_leg()
        if last is not None:
            self._after_leg(last['waypoint_id'] if last['state'] == 'ARRIVED' else None)

    def _after_leg(self, arrived):
        # A completed return ends the trial. Never infer a second outbound leg.
        self._choices = ('HOME',) if arrived in self._points and arrived != 'HOME' else ()
        if self._replay and arrived in ROUTE[1:-1]:
            self._choices = (ROUTE[ROUTE.index(arrived) + 1],)
        self._origin = arrived

    @property
    def mode(self):
        return self._mode

    def reserve_logistics(self, mission_id):
        """A-only exclusion, never motion permission. Serialize with nav grants."""
        validate_command_id(mission_id)
        with self._lock:
            if (self._ticket or self._ledger.logistics_claim()
                    or self._permit and self._conditions().approved):
                raise NavigationError(409, 'owner_busy')
            if self._origin != 'HOME' or not self._idle_at_origin():
                raise NavigationError(409, 'not_ready')
            token = uuid4().hex
            self._permit = None
            self._claiming = True
            try:
                reason = self._ledger.claim_logistics(mission_id, token)
            finally:
                self._claiming = False
            if reason:
                raise NavigationError(409, reason)
            self._claimed_at = self._clock()
            return token

    def _idle_at_origin(self):
        return (self._origin in self._points and self._fresh() and self._obs.idle()
                and self._obs.goal_id is None and self._at(self._origin))

    def finish_logistics(self, mission_id, token, *, reconciled=False):
        """Require local mission reconciliation and a new idle pose. No HTTP route."""
        with self._lock:
            claim = self._ledger.logistics_claim()
            if (reconciled is not True or not claim or self._ticket or self._origin != 'HOME'
                    or not self._idle_at_origin()
                    or claim != {'mission_id': mission_id, 'token': token}):
                return False
            if self._claimed_at is None:
                return self._ledger.confirm_logistics_idle(token)
            if self._obs.stamp <= self._claimed_at or not self._ledger.release_logistics(token):
                return False
            self._claimed_at = None
            return True

    def _queue(self, ticket):
        if self._ticket is not None:
            raise RuntimeError('already occupied')
        self._ticket = ticket

    def _interrupt(self, ticket):
        if ticket != self._ticket:
            raise RuntimeError('unknown cancellation')
        self._cancel = True
        # Revoke locally even if the ROS loop is delayed. The only operation
        # allowed here is a thread-safe, nonblocking stop latch.
        if self._sent and not self._revoked:
            self._driver.revoke(ticket.goal_uuid)
            self._revoked = True

    def _fresh(self):
        return (self._obs is not None and self._endpoint and not self._halted
                and self._obs.valid(self._clock(), self._revision))

    def _at(self, name):
        pose, target = self._obs.pose, self._points[name]
        return (math.dist(pose[:2], target[:2]) <= .08 and
                abs(math.remainder(pose[2] - target[2], math.tau)) <= .10)

    def _start_ok(self, target):
        return (target in self._choices and self._fresh() and self._obs.idle()
                and self._obs.goal_id is None
                and self._at(self._origin)
                and (self._replay or math.dist(self._obs.pose[:2], self._points[target][:2]) <= .90))

    def _conditions(self):
        obs = self._obs
        valid = self._fresh()
        grant = self._permit
        allowed = self._claiming or self._sent or (
            grant is not None and self._start_ok(grant[1])
            and 0 <= self._clock() - grant[2] < 2.)
        return Conditions(map_revision=self._revision, waypoints=tuple(self._points),
                          pose=obs.pose if valid else None, stamp=obs.stamp if valid else None,
                          hardware=valid, navigation=valid, approved=allowed,
                          stopped=valid and obs.stopped is True,
                          logistics_busy=not valid or obs.logistics_idle is not True,
                          cancel_available=(self._ticket is not None and not self._cancel
                                            and self._terminal is None))

    def grant(self, command_id, waypoint_id, *, plan_id=None, path=None):
        """Local operator only. A distinct one-use grant is required per leg."""
        validate_command(command_id, waypoint_id, self._revision)
        with self._lock:
            if (self._ticket or self._ledger.logistics_claim() or not self._start_ok(waypoint_id)
                    or self._ledger.context()['blocked_reason'] in ('review', 'owner_busy')):
                raise NavigationError(409, 'not_ready')
            if self._replay:
                if not self._driver.valid_grant(plan_id, path):
                    raise NavigationError(409, 'invalid_plan_binding')
            elif plan_id is not None or path is not None:
                raise NavigationError(409, 'invalid_plan_binding')
            self._permit = command_id, waypoint_id, self._clock(), plan_id, path

    def context(self):
        with self._lock:
            data = self._ledger.context()
            choices = list(self._choices)
            if self._ticket:
                choices = []
            elif data['ready'] and self._permit:
                choices = [self._permit[1]]
            data.update(mode=self._mode, waypoints=choices)
            if self._ledger.logistics_claim():
                data.update(ready=False, blocked_reason='owner_busy', waypoints=[])
            if not self._fresh() or data['blocked_reason'] == 'review':
                data.update(current_pose=None, ready=False)
                data['waypoints'] = []
            return data

    def get(self, command_id):
        with self._lock:
            return self._ledger.get(command_id)

    def submit(self, command_id, waypoint_id, map_revision):
        validate_command(command_id, waypoint_id, map_revision)
        with self._lock:
            if map_revision != self._revision or waypoint_id not in self._points:
                raise NavigationError(409, 'unknown_stop_or_map')
            # Replay the original receipt without requiring another operator action.
            try:
                receipt = self._ledger.get(command_id)
            except NavigationError as exc:
                if exc.status != 404:
                    raise
            else:
                if (receipt['waypoint_id'], receipt['map_revision']) != (waypoint_id, map_revision):
                    raise NavigationError(409, 'command_id_conflict')
                return receipt
            if (self._ticket or self._permit is None or waypoint_id not in self._choices
                    or self._permit[:2] != (command_id, waypoint_id)):
                raise NavigationError(409, 'owner_busy' if self._ticket else 'not_ready')
            return self._ledger.submit(command_id, waypoint_id, map_revision)

    def cancel(self, command_id):
        validate_command_id(command_id)
        with self._lock:
            return self._ledger.cancel(command_id)

    def _stop(self):
        ticket = self._ticket
        if ticket is not None:
            # An exception may escape a driver or transport before latching
            # cancellation. Retry the stop only, never the goal, on a held tick.
            self._stop_pending = True
            try:
                if not self._revoked:
                    self._driver.revoke(ticket.goal_uuid)
                    self._revoked = True
            finally:
                if self._sent:
                    self._transport.cancel()
            self._stop_pending = False

    def _hold(self):
        self._halted = True
        self._permit = None
        try:
            self._stop()
        finally:
            if self._ticket:
                self._ledger.require_review(self._ticket)

    def _dispatch(self):
        ticket = self._ticket
        gid = ticket.goal_uuid
        # Hold the ledger reservation across the last check and asynchronous send.
        def send():
            owner = self._transport.status_gid
            if not _valid_gid(owner):
                # Lost navigator identity. Fall through to a durable hold without
                # killing the owner loop needed for late result processing.
                return None
            if (not self._conditions().ready(self._clock()) or
                    self._driver.bind(gid, owner) is not True or
                    not self._conditions().ready(self._clock())):
                raise RuntimeError('driver reservation not confirmed')
            def admit():
                if (self._sent or self._cancel or not self._conditions().ready(self._clock())
                        or (self._replay and not self._driver.current(self._clock()))):
                    return False
                self._odom_gid, self._status_gid = self._obs.odom_gid, owner
                self._sent = True
                return True

            sent = self._transport.send(self._points[ticket.waypoint_id],
                                        goal_id=gid, admit=admit)
            return sent if self._sent else None

        if self._ledger.dispatch_queued(ticket, send) != gid:
            self._hold()
        self._permit = None

    def odometry(self, msg, publisher_gid):
        """Feed each /odom receipt once from the same local executor as step()."""
        with self._lock:
            if self._halted or not (self._permit or self._ticket):
                return
            expected = self._odom_gid if self._sent else self._obs.odom_gid
            if not _valid_gid(publisher_gid) or publisher_gid != expected:
                if not self._ticket:
                    self._permit = None
                    return
                self._hold()
                return
            if self._window is not None:
                self._window.add(msg, self._clock_ns(), self._clock())

    def _finish(self, state):
        ticket = self._ticket
        if self._finished is None:
            if not self._revoked:
                self._driver.revoke(ticket.goal_uuid)
                self._revoked = True
            self._finished, self._terminal = self._clock(), state
            return
        obs = self._obs
        # Keep the existing 2 s deadline to see an idle handoff. Allow up to
        # 6 s total for sustained evidence, never extending the motion budget.
        now = self._clock()
        if now - self._finished >= (2. if self._window is None else 6.):
            self._hold()
            return
        if obs.stamp <= self._finished or not obs.idle():
            if self._window is not None:
                # A late child or queued command invalidates the handoff.
                self._hold()
            return
        if state == 'succeeded':
            if self._cancel or not self._at(ticket.waypoint_id):
                self._hold()
                return
        if self._window is None:
            # StopWindow's default permits 250 ms in MOCK. Field samples must
            # be strictly younger than 180 ms, including at the point of use.
            self._window = StopWindow(max_gap_ns=180_000_000 - 1)
            self._window.begin(ticket.goal_uuid, self._clock_ns(), now)
            return
        if not self._window.confirmed(ticket.goal_uuid, self._clock_ns(), now):
            return
        # Retire the already revoked binding only after fresh idle proof. A
        # failed handoff cannot free the durable slot for the return leg.
        if self._driver.release(ticket.goal_uuid) is not True:
            self._hold()
            return
        # A driver check can outlive the last observation or cross a clock
        # discontinuity. Do not retire the mission reservation on old data.
        self._endpoint = self._transport.available()
        now = self._clock()
        if (not self._fresh() or self._transport.status_gid != self._status_gid
                or self._transport.goal_id != ticket.goal_uuid or now - self._finished >= 6.
                or not self._window.confirmed(ticket.goal_uuid, self._clock_ns(), now)):
            self._hold()
            return
        if not self._ledger.report(ticket, 2, state.upper(), nav2_error_code=0,
                                   stopped=True, no_active_goal=True, no_pending_dispatch=True):
            self._hold()
            return
        arrived = self._ledger.get(ticket.command_id)['state'] == 'ARRIVED'
        self._after_leg(ticket.waypoint_id if arrived else None)
        self._ticket = self._finished = self._window = self._terminal = None
        self._odom_gid = self._status_gid = None
        self._sent = self._accepted = self._cancel = self._revoked = False

    def step(self, observation, *, plan=None):
        """One serialized ROS owner tick. Keep polling even on loss for late cancellation."""
        with self._lock:
            if self._halted:
                if self._stop_pending:
                    self._stop()
                self._transport.poll()
                return
            try:
                now = self._clock()
                previous = self._obs
                gap = previous and (not previous.valid(now, self._revision) or
                                    observation.stamp < previous.stamp or
                                    observation.odom_gid != previous.odom_gid)
                self._obs = observation
                self._endpoint = self._transport.available()
                if (gap or not self._fresh() or
                        (not self._sent and self._permit and not self._start_ok(self._permit[1]))):
                    self._permit = None
                    if self._ticket:
                        self._hold()
                    return
                ticket = self._ticket
                if ticket is None:
                    return
                if self._ledger.get(ticket.command_id)['state'] == 'REVIEW':
                    self._hold()
                    return
                if self._replay and self._terminal is None and not self._cancel:
                    if (not self._driver.check(plan, ticket, observation.pose,
                                               self._points[ticket.waypoint_id], self._clock())
                            or not self._driver.current(self._clock())
                            or (not self._sent and self._permit[3:] != (plan.plan_id, plan.path))):
                        self._hold()
                        return
                if not self._sent:
                    if self._cancel:
                        self._hold()
                    else:
                        self._dispatch()
                    return
                if self._cancel:
                    self._stop()
                state = self._transport.poll()
                if (state == 'lost' or not self._fresh()
                        or self._transport.goal_id != ticket.goal_uuid
                        or self._transport.status_gid != self._status_gid
                        or observation.odom_gid != self._odom_gid
                        or (self._terminal is not None and state != self._terminal)
                        or observation.goal_id != ticket.goal_uuid):
                    self._hold()
                    return
                if state not in ('pending', 'rejected') and not self._accepted:
                    # A pre-accept cancellation can still end in a rejection.
                    if state == 'canceling':
                        return
                    if not self._ledger.report(ticket, 1, 'ACCEPTED'):
                        self._hold()
                        return
                    self._accepted = True
                if state in ('succeeded', 'canceled', 'aborted', 'rejected'):
                    self._finish(state)
                elif state not in ('pending', 'active', 'canceling'):
                    self._hold()
            except Exception:
                self._hold()
                raise

    def halt(self):
        """Latch on local acquisition failures, before tearing down any servers."""
        with self._lock:
            self._hold()

    def close(self):
        with self._lock:
            try:
                if self._ticket:
                    self._hold()
            finally:
                self._ledger.close()
