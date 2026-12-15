"""Offline contract sketch. No transport, middleware, motion command or persistence."""
from dataclasses import dataclass, replace
from threading import Lock
from uuid import uuid4


class Rejected(Exception):
    pass


@dataclass(frozen=True)
class Receipt:
    command_id: str
    waypoint_id: str
    map_revision: str
    goal_uuid: str
    state: str


class MockLedger:
    """Shared A ledger for one process only. A cold start has no ownership proof."""
    def __init__(self):
        self.lock = Lock()
        self.rows = {}
        self.refusals = {}
        self.active = None
        self.mission = False
        self.generation = 0
        self.mock_accepts = 0


class OperatorMock:
    """submit_request and status model E input. Readiness and results are A-side fixtures."""
    MAP = 'classroom-example-01'
    STOPS = frozenset({'HOME', 'S1', 'S2', 'G1', 'G2'})

    def __init__(self, ledger):
        self.db = ledger
        with ledger.lock:
            ledger.generation += 1
            self.generation = ledger.generation
            self.ready = False
            self.verified = False
            self._hold_active()

    def _check_instance(self):
        if self.generation != self.db.generation:
            raise Rejected('retired_instance')

    def _hold_active(self):
        key = self.db.active
        if key is not None:
            self.db.rows[key] = replace(self.db.rows[key], state='REVIEW')

    def observe_readiness(self, ok):
        with self.db.lock:
            self._check_instance()
            self.ready = ok is True
            if not self.ready:
                self.verified = False
                self._hold_active()

    def review_idle(self, *, approved, no_active_goal, no_pending_dispatch):
        """A test fixture representing review AFTER checking the matching D ledger."""
        with self.db.lock:
            self._check_instance()
            if not (approved is True and no_active_goal is True and
                    no_pending_dispatch is True and self.ready) or self.db.mission:
                raise Rejected('review_incomplete')
            key = self.db.active
            if key is not None:
                old = self.db.rows[key]
                if old.state != 'REVIEW':
                    raise Rejected('active_command')
                self.db.rows[key] = replace(old, state='CLOSED_UNCONFIRMED')
                self.db.active = None
            self.verified = True

    def mission_owner(self, busy):
        """Stand-in for the same A ownership check when a logistics mission starts."""
        with self.db.lock:
            self._check_instance()
            if busy is not False and (self.db.active or not self.verified or not self.ready):
                raise Rejected('not_available')
            self.db.mission = busy is not False

    def submit_request(self, body):
        if not isinstance(body, dict) or set(body) != {'command_id', 'waypoint_id', 'map_revision'}:
            raise Rejected('invalid_request')
        return self.submit(**body)

    def submit(self, command_id, waypoint_id, map_revision):
        with self.db.lock:
            self._check_instance()
            if not isinstance(command_id, str) or not command_id.strip():
                raise Rejected('invalid_id')
            old = self.db.rows.get(command_id)
            if old is not None:
                if (waypoint_id, map_revision) != (old.waypoint_id, old.map_revision):
                    raise Rejected('command_id_conflict')
                return old
            if not isinstance(waypoint_id, str) or not isinstance(map_revision, str):
                raise Rejected('invalid_request')
            refusal = self.db.refusals.get(command_id)
            if refusal:
                if refusal[:2] != (waypoint_id, map_revision):
                    raise Rejected('command_id_conflict')
                raise Rejected(refusal[2])

            # A delayed duplicate must not start a trip after the busy period ends.
            reason = None
            if waypoint_id not in self.STOPS or map_revision != self.MAP:
                reason = 'unknown_stop_or_map'
            elif not (self.ready and self.verified):
                reason = 'not_ready'
            elif self.db.mission or self.db.active:
                reason = 'owner_busy'
            if reason:
                self.db.refusals[command_id] = (waypoint_id, map_revision, reason)
                raise Rejected(reason)
            row = Receipt(command_id, waypoint_id, map_revision, uuid4().hex, 'ACCEPTED')
            self.db.rows[command_id] = row
            self.db.active = command_id
            self.db.mock_accepts += 1
            return row

    def result(self, command_id, goal_uuid, outcome):
        """A synthetic D event. Unknown, failure or cancel never proves idle."""
        with self.db.lock:
            self._check_instance()
            old = self.db.rows.get(command_id)
            if (old is None or old.goal_uuid != goal_uuid or
                    self.db.active != command_id or old.state != 'ACCEPTED'):
                return False
            if outcome == 'ARRIVED' and self.ready and self.verified:
                self.db.rows[command_id] = replace(old, state='ARRIVED')
                self.db.active = None
            else:
                self.verified = False
                self._hold_active()
            return True

    def status(self, command_id):
        with self.db.lock:
            self._check_instance()
            if not isinstance(command_id, str) or not command_id.strip():
                raise Rejected('invalid_id')
            if command_id in self.db.refusals:
                raise Rejected(self.db.refusals[command_id][2])
            return self.db.rows.get(command_id)
