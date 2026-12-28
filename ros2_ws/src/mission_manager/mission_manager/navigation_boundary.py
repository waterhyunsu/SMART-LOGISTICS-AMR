"""A-owned Nav2 dispatch contract. No Nav2 client or robot I/O.

The trusted D adapter must use the persisted UUID for the Nav2 goal and inspect
both active goals and delayed outbound sends after a process restart.
"""
from dataclasses import dataclass
from time import monotonic
from uuid import uuid4

from mission_manager.node import NavigationGoal, NavigationObservation, RecoveryCheck


RETRY_EVIDENCE_TTL_SEC = 2.0


@dataclass(frozen=True)
class DispatchTicket:
    goal: NavigationGoal
    nav_goal_id: str  # Nav2 UUID as lowercase hexadecimal, 32 characters


@dataclass(frozen=True)
class RecoveryLookup:
    check: RecoveryCheck
    nav_goal_id: str | None


@dataclass(frozen=True)
class RecoveryReport:
    lookup: RecoveryLookup
    observation: NavigationObservation
    no_pending_dispatch: bool = False


class NavigationDispatchBoundary:
    """Single-executor A/D bridge: persist before handing a goal to D."""

    def __init__(self, manager, *, clock=monotonic):
        self._clock = clock
        self._lookup_started = None
        self.manager = manager
        self._prepared = None
        self._submitted = None
        self._lookup = None
        self._absence = None

    def prepare_dispatch(self, goal):
        """Persist one Nav2 UUID for this attempt before any external send."""
        state = self.manager.state
        if (not isinstance(goal, NavigationGoal)
                or goal != self.manager.current_goal()
                or not self.manager.motion_ready() or state.recovery_required or state.waiting
                or not goal.attempt_id or state.nav_goal_id is not None):
            return None
        nav_goal_id = uuid4().hex
        state.bind_nav_goal(goal.attempt_id, nav_goal_id)
        self._prepared = DispatchTicket(goal, nav_goal_id)
        return self._prepared

    def prepared_ticket(self):
        """Only this live boundary can prove that its current UUID was never sent."""
        ticket = self._prepared
        state = self.manager.state
        if (ticket is None or state.recovery_required or state.waiting
                or ticket.nav_goal_id != state.nav_goal_id
                or ticket.goal != self.manager.current_goal()):
            return None
        return ticket

    def submit_once(self, ticket, sender):
        """Invoke the D sender once; invocation does NOT prove Nav2 accepted it.

        Even if sending throws, do not automatically retry the same ticket.
        Reconcile with D before authorizing a new execution attempt.
        """
        if (not isinstance(ticket, DispatchTicket) or ticket != self.prepared_ticket()
                or not self.manager.motion_ready()):
            return False
        self._prepared = None
        self._submitted = ticket
        try:
            sender(ticket)
        except Exception:
            self.report_dispatch_uncertain(ticket)
            raise
        return True

    def report_dispatch_uncertain(self, ticket):
        """Hold the current attempt after send failure or an inconclusive acceptance."""
        if not isinstance(ticket, DispatchTicket) or ticket == self._prepared:
            return False
        return self.manager.require_dispatch_recovery(ticket.goal, ticket.nav_goal_id)

    def observe(self, ticket, observation):
        """UUID persistence alone is not evidence that this boundary sent the goal."""
        if (not isinstance(ticket, DispatchTicket) or ticket != self._submitted
                or ticket.goal != self.manager.current_goal()
                or self.manager.state.recovery_required
                or self.manager.state.nav_goal_id != ticket.nav_goal_id):
            return False
        return self.manager.handle_navigation_observation(
            ticket.goal, observation, nav_goal_id=ticket.nav_goal_id)

    def begin_recovery_lookup(self):
        """Create a new correlation ID for inspection of the persisted UUID."""
        self._absence = None
        self._lookup_started = self._clock()
        check = self.manager.begin_recovery_check()
        self._lookup = RecoveryLookup(check, self.manager.state.nav_goal_id)
        return self._lookup

    def handle_recovery_report(self, report):
        """NO_ACTIVE_GOAL also requires proof that delayed dispatch is excluded."""
        if (self._lookup is None or not isinstance(report, RecoveryReport)
                or report.lookup != self._lookup
                or report.lookup.nav_goal_id != self.manager.state.nav_goal_id
                or not isinstance(report.observation, NavigationObservation)):
            return False
        if (report.observation is NavigationObservation.NO_ACTIVE_GOAL
                and report.no_pending_dispatch is not True):
            return False
        accepted = self.manager.handle_recovery_observation(
            report.lookup.check, report.observation)
        self._lookup = None
        self._absence = (
            report.lookup if accepted and
            report.observation is NavigationObservation.NO_ACTIVE_GOAL else None)
        return accepted

    def fresh_absence(self, lookup):
        """Age evidence from the start of the check, including transport time."""
        return (self._absence is not None and lookup == self._absence
                and 0 <= self._clock() - self._lookup_started < RETRY_EVIDENCE_TTL_SEC)

    def approve_retry(self, lookup, *, explicitly_approved=False):
        """A authorizes one retry after trusted D absence proof; no auto-send."""
        if (explicitly_approved is not True or not self.fresh_absence(lookup)
                or self.manager.state.recovery_required is not True):
            return None
        goal = self.manager.approve_goal_retry(lookup.check)
        if goal is not None:
            self._absence = None
        return goal
