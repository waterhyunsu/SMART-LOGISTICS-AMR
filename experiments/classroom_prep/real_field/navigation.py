"""One supervised field trip. HTTP only reserves, the ROS owner calls step().

The driver boundary must independently enforce its stop deadline. No Web
client can set observations, authorize a leg, release a hold or set poses.
"""
from dataclasses import dataclass, replace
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
from .planned_driver import PlannedDriver, Progress
from .stop_policy import DriveConfig, StopEvidence, stop_blockers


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
    brake_verified: bool | None
    comm_loss_verified: bool | None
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
    drive: DriveConfig | None = None
    stop_evidence: StopEvidence | None = None

    def live_valid(self, now, revision):
        """Current operating conditions only. Idle and stop qualification are separate."""
        return self.clearance is True and self._live_inputs(now, revision)

    def _live_inputs(self, now, revision):
        return (_valid_gid(self.odom_gid) and self.revision == revision and _valid_pose(self.pose)
                and sample_current(now, self.stamp)
                and type(self.voltage) in (float, int) and 11.20 <= self.voltage <= 13.
                and type(self.raw_near_hits) is int and self.raw_near_hits == 0
                and all(v is True for v in (
                    self.hw_ready, self.localized, self.navigation_ready,
                    self.continuous_ready, self.supervised, self.logistics_idle, self.clock_ok)))

    def with_stop_evidence(self, drive, evidence):
        return replace(self, drive=drive, stop_evidence=evidence)

    def stop_blockers(self):
        return stop_blockers(self.brake_verified, self.comm_loss_verified,
                             self.drive, self.stop_evidence)

    def valid(self, now, revision):
        return self.live_valid(now, revision) and not self.stop_blockers()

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
        self._mode = 'BENCH' if bench else 'REAL'
        self._planned = type(driver) is PlannedDriver
        if self._planned and driver.mode != self._mode:
            raise ValueError('watchdog mode mismatch')
        self._needs_plan = self._replay or self._planned
        from .direct_trip import F75Pair
        direct = not bench and self._planned and type(targets) is F75Pair
        self._direct = direct
        if not bench:
            if not direct and not isinstance(targets, FieldFiles):
                raise ValueError('REAL needs reconciled field files')
            targets = targets.load(revision)
        ids = ('HOME', 'F75') if direct else validated_ids(targets)
        self._points = {k: tuple(targets[k]) for k in ids}
        if (not all(_valid_pose(p) for p in self._points.values())
                or any(math.dist(a[:2], b[:2]) <= .16
                       for a, b in combinations(self._points.values(), 2))
                or (not self._needs_plan and any(
                    math.dist(self._points['HOME'][:2], p[:2]) > .90 for p in self._points.values()))):
            raise ValueError('overlapping stops or out-of-budget field pair')
        self._revision = revision
        self._transport, self._driver, self._clock = transport, driver, clock
        self._lock = threading.Lock()
        self._origin = 'HOME'
        self._choices = ROUTE[1:2] if self._replay else tuple(k for k in self._points if k != 'HOME')
        trial = 'BUDGET' if self._replay else self._mode
        self._obs = self._permit = self._ticket = None
        self._claiming = False
        self._claimed_at = None
        self._sent = self._accepted = self._cancel = self._halted = False
        self._revoked = self._stop_pending = False
        self._early_zero = None
        self._endpoint = False
        self._clock_ns = clock_ns
        self._finished = self._terminal = self._window = None
        self._odom_gid = self._status_gid = None
        # F75 reads this ledger in the watchdog loop. Propagate lock errors
        # immediately instead of waiting longer than the 100 ms deadline.
        self._ledger = NavigationCommands(path, sample=self._conditions, fail_fast=direct,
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

    def reservation(self):
        """Immutable local ticket for the ROS loop. Do not await a web reply."""
        with self._lock:
            return self._ticket if not self._halted else None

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
        return self._fresh() and self._stationary_at_origin()

    def _stationary_at_origin(self):
        return (self._origin in self._points and self._obs.idle()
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
        return (target in self._choices and self._idle_at_origin()
                and (self._needs_plan or math.dist(self._obs.pose[:2], self._points[target][:2]) <= .90))

    def _conditions(self):
        obs = self._obs
        valid = self._fresh()
        grant = self._permit
        allowed = self._claiming or self._sent or (
            grant is not None and self._start_ok(grant[1])
            and 0 <= self._clock() - grant[2] < 2.
            and (not self._planned or sample_current(self._clock(), grant[5])))
        return Conditions(map_revision=self._revision, waypoints=tuple(self._points),
                          pose=obs.pose if valid else None, stamp=obs.stamp if valid else None,
                          hardware=valid, navigation=valid, approved=allowed,
                          stopped=valid and obs.stopped is True,
                          logistics_busy=not valid or obs.logistics_idle is not True,
                          cancel_available=(self._ticket is not None and not self._cancel
                                            and self._terminal is None))

    def _can_prepare(self, waypoint_id):
        return (not self._ticket and not self._ledger.logistics_claim()
                and self._start_ok(waypoint_id)
                and self._ledger.context()['blocked_reason'] not in ('review', 'owner_busy'))

    def can_plan(self, waypoint_id):
        """Readiness for a local planning action. Does not reserve either slot."""
        with self._lock:
            return self._can_prepare(waypoint_id) and not self._conditions().approved

    def can_preview(self, waypoint_id):
        """Allow a stationary F75 path query only. No reservation or motion grant."""
        with self._lock:
            obs = self._obs
            if not self._direct or obs is None or obs.clearance is not False:
                return self._can_prepare(waypoint_id) and not self._conditions().approved
            if (waypoint_id not in self._choices or self._ticket or self._permit is not None
                    or self._claiming or self._sent or self._halted or not self._endpoint
                    or not obs._live_inputs(self._clock(), self._revision) or obs.stop_blockers()
                    or not self._stationary_at_origin() or self._ledger.logistics_claim()):
                return False
            # context() can latch REVIEW. Only read the last reserved leg here.
            last = self._ledger.last_leg()
            return last is None or last['state'] == 'ARRIVED'

    def grant(self, command_id, waypoint_id, *, plan_id=None, path=None, plan_stamp=None,
              decided_at=None):
        """Local operator only. A distinct one-use grant is required per leg."""
        validate_command(command_id, waypoint_id, self._revision)
        with self._lock:
            if not self._can_prepare(waypoint_id):
                raise NavigationError(409, 'not_ready')
            if self._planned:
                if (not self._driver.monitor.valid_grant(plan_id, path)
                        or not sample_current(self._clock(), plan_stamp)):
                    raise NavigationError(409, 'invalid_plan_binding')
            elif plan_stamp is not None:
                raise NavigationError(409, 'invalid_plan_binding')
            elif self._replay:
                if not self._driver.valid_grant(plan_id, path):
                    raise NavigationError(409, 'invalid_plan_binding')
            elif plan_id is not None or path is not None:
                raise NavigationError(409, 'invalid_plan_binding')
            now = self._clock()
            if decided_at is None:
                decided_at = now
            elif (not self._planned or type(decided_at) not in (int, float)
                  or not 0 < decided_at <= now < decided_at + 2.):
                raise NavigationError(409, 'expired_approval')
            self._permit = command_id, waypoint_id, decided_at, plan_id, path, plan_stamp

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
                        or (self._replay and not self._driver.current(self._clock()))
                        or (self._planned and not self._driver.current())):
                    return False
                self._odom_gid, self._status_gid = self._obs.odom_gid, owner
                self._sent = True
                return True

            limits = {'leg': self._driver.monitor.budget} if self._planned else {}
            sent = self._transport.send(self._points[ticket.waypoint_id],
                                        goal_id=gid, admit=admit, **limits)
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
            self._finished, self._terminal = self._clock(), state
            if not self._revoked:
                self._driver.revoke(ticket.goal_uuid)
                self._revoked = True
                # Revoke requests zero but publishes no new board group. Start
                # the first stop read now. If already revoked, _progress did it.
                if self._planned and (not self._driver.observe_stop() or not self._fresh()):
                    self._hold()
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
        self._early_zero = None

    def _progress(self, plan, ticket, state):
        """Never write another heartbeat after a terminal result or revocation."""
        if (state == 'canceling' and not self._cancel
                or state == 'pending' and self._accepted
                or state == 'succeeded' and (
                    not self._driver.moving or not self._driver.stopped_near(self._obs.pose))):
            return False
        if (self._revoked or state not in ('pending', 'active')) and plan is not None:
            if type(plan) is not Progress or plan.frame.command != (0., 0.):
                return False
        if self._revoked:
            if (self._early_zero is not None and self._terminal is None
                    and self._clock() - self._early_zero >= 2.):
                return False
            return self._driver.observe_stop()
        if state not in ('pending', 'active'):
            return True
        if not self._driver.prepare(plan, ticket, self._obs.pose,
                                    self._points[ticket.waypoint_id], None):
            return False
        if not any(plan.frame.command) and self._driver.moving:
            # The final zero can precede the action result. Stop immediately
            # and wait for this UUID only. A transient pause cannot re-arm it.
            self._driver.revoke(ticket.goal_uuid)
            self._revoked = True
            self._early_zero = self._clock()
            return self._driver.observe_stop()
        return ((state == 'active' or not any(plan.frame.command))
                and self._fresh() and self._driver.advance(executing=state == 'active')
                and self._fresh())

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
                            or (not self._sent and self._permit[3:5] != (plan.plan_id, plan.path))):
                        self._hold()
                        return
                if not self._sent:
                    if self._cancel:
                        self._hold()
                    elif self._planned and plan is None:
                        # An HTTP submission can win the lock between collecting
                        # observations and step(). Wait only inside the original
                        # grant for the first measured zero. Nothing is bound.
                        if not self._conditions().approved:
                            self._hold()
                    elif self._planned and not self._driver.prepare(
                            plan, ticket, observation.pose, self._points[ticket.waypoint_id],
                            self._permit[3:]):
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
                if self._planned and not self._progress(plan, ticket, state):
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

    def close(self):
        with self._lock:
            try:
                if self._ticket:
                    self._hold()
            finally:
                try:
                    retire = getattr(self._transport, 'retire', None)
                    if retire is not None:
                        retire()
                finally:
                    self._ledger.close()

    def halt(self):
        """Latch on local acquisition failures, before tearing down any servers."""
        with self._lock:
            self._hold()
