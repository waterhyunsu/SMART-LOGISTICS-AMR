"""A-side single-destination commands. Isolated classroom MOCK, no ROS transport."""
import fcntl
from dataclasses import dataclass, replace
from math import isfinite
import re
import sqlite3
from threading import Lock
from time import monotonic
from uuid import uuid4


class NavigationError(Exception):
    def __init__(self, status, reason):
        super().__init__(reason)
        self.status = status
        self.reason = reason


def validate_command_id(value):
    if not isinstance(value, str) or not re.fullmatch(r'[A-Za-z0-9_-]{1,64}', value):
        raise NavigationError(422, 'invalid_id')
    return value


def _code(value):
    return isinstance(value, str) and bool(value.strip()) and not re.search(r'[\ud800-\udfff]', value)


def _finite(value):
    try:
        return type(value) in (int, float) and isfinite(value)
    except OverflowError:
        return False


def validate_command(command_id, waypoint_id, map_revision):
    validate_command_id(command_id)
    if not _code(waypoint_id) or not _code(map_revision):
        raise NavigationError(422, 'invalid_request')


@dataclass(frozen=True)
class Conditions:
    """One trusted MOCK observation. Stamp is the oldest local sample time."""
    map_revision: str | None = 'classroom-example-01'
    waypoints: tuple[str, ...] = ('S1', 'HOME')
    pose: tuple[float, float, float] | None = None
    stamp: float | None = None
    hardware: bool = False
    navigation: bool = False
    approved: bool = False
    stopped: bool = False
    logistics_busy: bool | None = False
    cancel_available: bool = True
    result_timeout: bool = False

    def current_pose(self, now):
        if (not _finite(self.stamp) or not 0 <= now - self.stamp < 1
                or not isinstance(self.pose, tuple) or len(self.pose) != 3
                or not all(_finite(x) for x in self.pose)):
            return None
        return dict(frame_id='map', x_m=self.pose[0], y_m=self.pose[1], yaw_rad=self.pose[2])

    def ready(self, now, *, moving=False):
        return (self.hardware is True and self.navigation is True and self.approved is True
                and (moving or self.stopped is True) and type(self.logistics_busy) is bool
                and _code(self.map_revision) and bool(self.waypoints)
                and self.current_pose(now) is not None)


@dataclass(frozen=True)
class MockGoal:
    """Immutable A/D identifiers. Each command has one plan and one attempt."""
    command_id: str
    mission_id: str
    step_id: str
    plan_version: int
    waypoint_id: str
    attempt_id: str
    goal_uuid: str
    map_revision: str


def _goal(row):
    key = row['command_id']
    return MockGoal(key, 'navigation-' + key, '' if row['waypoint_id'] == 'HOME' else key,
                    1, row['waypoint_id'], row['attempt_id'], row['goal_uuid'], row['map_revision'])


def _receipt(row):
    if row is None:
        raise NavigationError(404, 'unknown_command')
    if row['reason']:
        raise NavigationError(409, row['reason'])
    return {k: row[k] for k in ('command_id', 'waypoint_id', 'map_revision',
                               'goal_uuid', 'state', 'revision')}


# A single reserved slot also blocks re-entry after failure until A confirms idle.
_SCHEMA = """
CREATE TABLE IF NOT EXISTS navigation_commands (
    command_id TEXT PRIMARY KEY, waypoint_id TEXT, map_revision TEXT,
    reason TEXT, goal_uuid TEXT UNIQUE, attempt_id TEXT, state TEXT,
    revision INTEGER NOT NULL DEFAULT 1, event_seq TEXT NOT NULL DEFAULT '0',
    cancel_requested INTEGER NOT NULL DEFAULT 0,
    accepted INTEGER NOT NULL DEFAULT 0, slot INTEGER UNIQUE CHECK(slot=1)
)
"""
_CANCELABLE = ('ACCEPTED', 'NAVIGATING', 'WAITING_OBSTACLE')
_NEED_APPROVAL = ('FAILED', 'CANCELED')


class NavigationCommands:
    """One owner per SQLite file. Callbacks only enqueue in-process MOCK events.

    The lock covers both durable reservation and handoff. Never re-enter this
    service from a send callback. D observations arrive later via report().
    """

    def __init__(self, path, *, sample, dispatch, request_cancel, clock=monotonic,
                 existing_only=False, ledger_identity=None, fail_fast=False):
        self._lock = Lock()
        self._forwarded = None
        self._pending_review = None
        self._review_reason = 'review_required'
        self._reopened = None
        self._no_load = None
        # A durable claim blocks other work. Only this live session may also
        # advance it. A restart or a single bad observation revokes that grant.
        self._logistics_revision = None
        self._sample = sample
        self._dispatch = dispatch
        self._request_cancel = request_cancel
        self._clock = clock
        if str(path) in ('', ':memory:'):
            raise ValueError('a persistent MOCK database file is required')
        self._file = open(path, 'r+b' if existing_only else 'a+b')
        try:
            fcntl.flock(self._file, fcntl.LOCK_EX | fcntl.LOCK_NB)
            self._db = sqlite3.connect(path, check_same_thread=False,
                                       timeout=0.0 if fail_fast else 0.25)
            self._db.row_factory = sqlite3.Row
            tables = {r[0] for r in self._db.execute(
                "SELECT name FROM sqlite_schema WHERE type='table' AND name NOT GLOB 'sqlite_*'")}
            known = {'navigation_commands', 'logistics_claim'}
            if ledger_identity is not None:
                # Reject mismatches *before* the restart UPDATE. An old or unlabeled
                # database cannot be adopted by a field or test session.
                if not _code(ledger_identity) or existing_only:
                    raise ValueError('invalid scoped ledger')
                known.add('ledger_identity')
                if tables:
                    if tables != known or [r[0] for r in self._db.execute(
                            'SELECT identity FROM ledger_identity')] != [ledger_identity]:
                        raise ValueError('ledger identity mismatch')
            if tables - known:
                raise ValueError('use a dedicated MOCK database')
            if existing_only:
                # A typo or an empty file must not create a second command ledger.
                self._db.execute('SELECT command_id FROM navigation_commands LIMIT 0')
                self._db.execute('SELECT mission_id FROM logistics_claim LIMIT 0')
                # Inspection and targeted reconciliation are not server restarts.
                # In particular a logistics query must not rewrite a navigation row.
                claim = self.logistics_claim()
                self._interrupted = claim['token'] if claim else None
                return
            with self._db:
                if ledger_identity is not None and not tables:
                    self._db.execute('BEGIN IMMEDIATE')
                    self._db.execute('CREATE TABLE ledger_identity (identity TEXT NOT NULL)')
                    self._db.execute('INSERT INTO ledger_identity VALUES (?)', (ledger_identity,))
                self._db.execute(_SCHEMA)
                self._db.execute("""
                    CREATE TABLE IF NOT EXISTS logistics_claim (
                        slot INTEGER PRIMARY KEY CHECK(slot=1),
                        mission_id TEXT NOT NULL, token TEXT NOT NULL UNIQUE
                    )
                """)
                claim = self.logistics_claim()
                self._interrupted = claim['token'] if claim else None
                self._db.execute("""
                    UPDATE navigation_commands SET state='REVIEW', revision=revision+1
                    WHERE slot=1 AND state IN
                    ('ACCEPTED','NAVIGATING','WAITING_OBSTACLE','CANCELING')
                """)
                pending = self._slot()
                if pending:
                    self._reopened = pending['command_id']
        except Exception:
            self.close()
            raise

    def close(self):
        with self._lock:
            try:
                if hasattr(self, '_db'):
                    self._db.close()
            finally:
                self._file.close()

    def bind_no_load(self, check):
        """Optional combined MOCK gate. The callback must never reenter this ledger."""
        with self._lock:
            if self._no_load is not None or not callable(check):
                raise ValueError('invalid no-load guard')
            self._no_load = check

    def _permitted(self, target):
        if self._no_load is None:
            return True
        try:
            return self._no_load(target) is True
        except Exception:
            return False

    def last_leg(self):
        """Return the latest reserved leg, distinguishing a failure from a new ledger."""
        with self._lock:
            row = self._db.execute("""
                SELECT state, waypoint_id FROM navigation_commands
                WHERE reason IS NULL ORDER BY rowid DESC LIMIT 1
            """).fetchone()
            return dict(row) if row else None

    def last_arrival(self):
        """Return only an independently completed last leg, never a live pose."""
        row = self.last_leg()
        return row['waypoint_id'] if row and row['state'] == 'ARRIVED' else None

    def _find(self, key):
        return self._db.execute(
            'SELECT * FROM navigation_commands WHERE command_id=?', (key,)).fetchone()

    def _slot(self):
        return self._db.execute('SELECT * FROM navigation_commands WHERE slot=1').fetchone()

    def _logistics(self):
        return self._db.execute('SELECT mission_id, token FROM logistics_claim WHERE slot=1').fetchone()

    def logistics_claim(self):
        with self._lock:
            row = self._logistics()
            return dict(row) if row else None

    def claim_logistics(self, mission_id, token):
        # Both directions hold this same lock across the check and COMMIT. The
        # lifetime file lock prevents another server writing a competing claim.
        with self._lock:
            if self._slot() or self._logistics():
                return 'owner_busy'
            inputs, _, now = self._observe()
            reason = self._blocked(inputs, None, now)
            if reason:
                return reason
            with self._db:
                self._db.execute('INSERT INTO logistics_claim VALUES (1, ?, ?)', (mission_id, token))
            self._logistics_revision = inputs.map_revision
            return None

    def logistics_ready(self, token):
        """Refresh the live grant without treating our own claim as a conflict."""
        with self._lock:
            if not token or self._logistics_revision is None:
                return False
            try:
                claim = self._logistics()
                if not claim or claim['token'] != token:
                    return False
                self._observe()
            except (NavigationError, sqlite3.Error):
                self._logistics_revision = None
            return self._logistics_revision is not None

    def release_logistics(self, token):
        with self._lock, self._db:
            claim = self._logistics()
            if not claim or claim['token'] != token:
                return False
            # Even a failed DELETE or COMMIT must not allow an automatic retry.
            self._logistics_revision = None
            return self._db.execute('DELETE FROM logistics_claim WHERE token=?', (token,)).rowcount == 1

    def confirm_logistics_idle(self, token):
        """Offline MOCK reconciliation only. Never clear a live session's reservation."""
        return bool(token and token == self._interrupted and self.release_logistics(token))

    def _change(self, row, state, *, seq=None, accepted=False, cause='review_required'):
        slot = None if state in ('ARRIVED', 'CLOSED_UNCONFIRMED') else 1
        # One slot, under the ledger lock. Keep the ID if UPDATE or COMMIT
        # fails, even when the next sample looks healthy. Restart also holds it.
        self._pending_review = row['command_id']
        with self._db:
            self._db.execute("""
                UPDATE navigation_commands SET state=?, revision=revision+?,
                    event_seq=coalesce(?,event_seq), accepted=accepted OR ?,
                    cancel_requested=cancel_requested OR ?, slot=?
                WHERE command_id=?
            """, (state, int(state != row['state']), str(seq) if seq is not None else None,
                  accepted, state == 'CANCELING', slot, row['command_id']))
        self._pending_review = None
        if state == 'REVIEW':
            self._review_reason = cause
        return self._find(row['command_id'])

    def _observe(self):
        """Loss of evidence latches REVIEW even if the next sample is good."""
        row = self._slot()
        if row and self._pending_review == row['command_id']:
            row = self._change(row, 'REVIEW')
        logistics = self._logistics()
        try:
            inputs = self._sample()
            if (not isinstance(inputs, Conditions)
                    or (inputs.map_revision is not None and not _code(inputs.map_revision))
                    or not isinstance(inputs.waypoints, tuple)
                    or not all(_code(w) for w in inputs.waypoints)
                    or len(set(inputs.waypoints)) != len(inputs.waypoints)):
                raise ValueError('invalid MOCK observation')
            now = self._clock()
            if not _finite(now):
                raise ValueError('invalid observation time')
        except Exception:
            self._logistics_revision = None
            if row and row['state'] in (*_CANCELABLE, 'CANCELING'):
                self._change(row, 'REVIEW')
            raise NavigationError(503, 'result_unknown') from None
        if logistics is not None:
            # Check raw evidence first. The paired MOCK keeps the no-load
            # controller idle throughout a logistics run.
            if (row or inputs.logistics_busy is not False or not inputs.ready(now)
                    or inputs.map_revision != self._logistics_revision):
                self._logistics_revision = None
            inputs = replace(inputs, logistics_busy=True)
        if row and row['state'] not in (*_NEED_APPROVAL, 'REVIEW'):
            if (not inputs.ready(now, moving=True) or inputs.logistics_busy
                    or (row['state'] == 'ACCEPTED' and not self._permitted(row['waypoint_id']))
                    or row['map_revision'] != inputs.map_revision
                    or row['waypoint_id'] not in inputs.waypoints):
                cause = 'result_timeout' if inputs.result_timeout else 'readiness_lost'
                row = self._change(row, 'REVIEW', cause=cause)
        return inputs, row, now

    @staticmethod
    def _blocked(inputs, slot, now):
        if slot and slot['state'] == 'REVIEW':
            return 'review'
        if slot and slot['state'] in _NEED_APPROVAL:
            return 'not_ready'
        if not inputs.ready(now, moving=slot is not None):
            return 'not_ready'
        if inputs.logistics_busy or slot:
            return 'owner_busy'
        return None

    def context(self):
        with self._lock:
            inputs, slot, now = self._observe()
            reason = self._blocked(inputs, slot, now)
            active = slot if slot and slot['state'] not in _NEED_APPROVAL else None
            if reason is None and not self._permitted(None):
                reason = 'not_ready'
            restart = ((slot is not None and self._reopened == slot['command_id'])
                       or (self._interrupted is not None and self._logistics() is not None))
            recovery = self._review_reason if reason == 'review' else None
            return dict(mode='MOCK', map_revision=inputs.map_revision,
                        waypoints=list(inputs.waypoints),
                        current_pose=None if restart else inputs.current_pose(now),
                        recovery_reason='restart' if restart else recovery,
                        ready=reason is None, blocked_reason=reason,
                        active_command_id=active['command_id'] if active else None,
                        can_cancel=bool(active and active['state'] in _CANCELABLE
                                        and inputs.cancel_available is True))

    def _latest(self, row):
        if row and row['state'] in (*_CANCELABLE, 'CANCELING'):
            self._observe()
            row = self._find(row['command_id'])
        return _receipt(row)

    def get(self, command_id):
        validate_command_id(command_id)
        with self._lock:
            return self._latest(self._find(command_id))

    def _send(self, row, callback):
        try:
            callback(_goal(row))
        except Exception as exc:
            self._change(row, 'REVIEW')
            raise NavigationError(503, 'result_unknown') from exc
        return _receipt(row)

    def submit(self, command_id, waypoint_id, map_revision):
        validate_command(command_id, waypoint_id, map_revision)
        with self._lock:
            old = self._find(command_id)
            if old:
                if old['reason'] != 'retired_command' and (
                        old['waypoint_id'], old['map_revision']) != (waypoint_id, map_revision):
                    raise NavigationError(409, 'command_id_conflict')
                return self._latest(old)

            inputs, slot, now = self._observe()
            if map_revision != inputs.map_revision or waypoint_id not in inputs.waypoints:
                reason = 'unknown_stop_or_map'
            else:
                reason = self._blocked(inputs, slot, now)
                if reason == 'review' or (reason is None and not self._permitted(waypoint_id)):
                    reason = 'not_ready'
            with self._db:
                self._db.execute("""
                    INSERT INTO navigation_commands
                    (command_id,waypoint_id,map_revision,reason,goal_uuid,attempt_id,state,slot)
                    VALUES (?,?,?,?,?,?,?,?)
                """, (command_id, waypoint_id, map_revision, reason,
                      None if reason else uuid4().hex, None if reason else uuid4().hex,
                      None if reason else 'ACCEPTED', None if reason else 1))
            if reason:
                raise NavigationError(409, reason)

            # First side effect is allowed only after COMMIT and a second readiness check.
            inputs, row, _ = self._observe()
            if row['state'] == 'REVIEW' or inputs.stopped is not True:
                return _receipt(self._change(row, 'REVIEW'))
            return self._send(row, self._dispatch)

    def cancel(self, command_id):
        validate_command_id(command_id)
        with self._lock:
            row = self._find(command_id)
            if not row or row['cancel_requested'] or row['state'] not in (*_CANCELABLE, 'REVIEW'):
                return self._latest(row)
            inputs, row, _ = self._observe()
            if row['state'] == 'REVIEW' or inputs.cancel_available is not True:
                raise NavigationError(409, 'cancel_unavailable')
            return self._send(self._change(row, 'CANCELING'), self._request_cancel)

    def report(self, ticket, event_seq, event, *, nav2_error_code=None,
               stopped=False, no_active_goal=False, no_pending_dispatch=False):
        """D-side fixture only. A dispatch receipt is not a goal acceptance."""
        with self._lock:
            inputs, row, _ = self._observe()
            if (not row or row['state'] in (*_NEED_APPROVAL, 'REVIEW')
                    or not isinstance(ticket, MockGoal) or type(ticket.plan_version) is not int
                    or ticket != _goal(row) or type(event_seq) is not int
                    or not int(row['event_seq']) < event_seq < 2**64):
                return False
            state = row['state']
            accepted = bool(row['accepted'])
            if event == 'ACCEPTED':
                if state == 'ACCEPTED':
                    state = 'NAVIGATING'
                accepted = True
            elif event in ('WAITING_OBSTACLE', 'NAVIGATING') and accepted:
                if state != 'CANCELING':
                    state = event
            elif (event == 'SUCCEEDED' and accepted
                  and type(nav2_error_code) is int and nav2_error_code == 0):
                state = 'ARRIVED'
            elif (event in ('CANCELED', 'ABORTED', 'REJECTED')
                  and stopped is True and inputs.stopped is True
                  and no_active_goal is True and no_pending_dispatch is True
                  and (event != 'CANCELED' or row['cancel_requested'])
                  and accepted == (event != 'REJECTED')):
                state = 'CANCELED' if event == 'CANCELED' else 'FAILED'
            else:
                state = 'REVIEW'
            self._change(row, state, seq=event_seq, accepted=accepted)
            return True

    def dispatch_queued(self, ticket, enqueue):
        """Recheck a queued MOCK ticket and call the nonblocking sender at most once.

        Only one slot exists. A restart converts it to REVIEW, so a process-local
        duplicate check also prevents reuse after a crash. Do not call back into
        this ledger from enqueue.
        """
        with self._lock:
            if ticket == self._forwarded:
                return None
            inputs, row, _ = self._observe()
            if not row or row['state'] != 'ACCEPTED' or ticket != _goal(row):
                return None
            if inputs.stopped is not True:
                self._change(row, 'REVIEW')
                return None
            self._forwarded = ticket
            try:
                return enqueue()
            except Exception:
                self._change(row, 'REVIEW')
                raise

    def require_review(self, ticket, *, cause='review_required'):
        """Hold only this in-flight command when its transport proof is lost."""
        with self._lock:
            row = self._slot()
            if (row and row['state'] in (*_CANCELABLE, 'CANCELING')
                    and ticket == _goal(row)):
                self._change(row, 'REVIEW', cause=cause)
                return True
            return False

    @staticmethod
    def _idle(inputs, now, approved, no_active_goal, no_pending_dispatch):
        return (approved is True and no_active_goal is True and no_pending_dispatch is True
                and inputs.ready(now) and inputs.logistics_busy is False)

    def confirm_idle(self, command_id, *, approved=False, no_active_goal=False,
                     no_pending_dispatch=False):
        """Trusted operator action after reconciling D. Never available over HTTP."""
        validate_command_id(command_id)
        with self._lock:
            # Only release a hold already recorded for this exact command.
            # The offline fixture's synthetic map must not create that hold.
            row = self._slot()
            if (not row or row['command_id'] != command_id
                    or row['state'] not in (*_NEED_APPROVAL, 'REVIEW')):
                return False
            inputs, row, now = self._observe()
            if not self._idle(inputs, now, approved, no_active_goal, no_pending_dispatch):
                return False
            if row['state'] == 'REVIEW':
                self._change(row, 'CLOSED_UNCONFIRMED')
            elif row['state'] in _NEED_APPROVAL:
                with self._db:
                    self._db.execute('UPDATE navigation_commands SET slot=NULL WHERE command_id=?',
                                     (command_id,))
            else:
                return False
            return True

    def retire(self, command_id, *, reconciled=False, approved=False, no_active_goal=False,
               no_pending_dispatch=False):
        """Retire only an absent ID after D and E have both been reconciled."""
        validate_command_id(command_id)
        with self._lock:
            if self._slot() or self._logistics() or reconciled is not True:
                return False
            inputs, _, now = self._observe()
            if not self._idle(inputs, now, approved, no_active_goal, no_pending_dispatch):
                return False
            with self._db:
                return self._db.execute("""
                    INSERT INTO navigation_commands(command_id,reason) VALUES (?,'retired_command')
                    ON CONFLICT(command_id) DO NOTHING
                """, (command_id,)).rowcount == 1
