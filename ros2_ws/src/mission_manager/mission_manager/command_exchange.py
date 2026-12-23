"""One no-load HTTP command ↔ D's existing Jazzy services, for isolated MOCK.

Run on one executor, after NavigationCommands has committed and enqueued the
ticket. No ROS graph, REAL endpoint or hardware approval is created here.
"""
from logistics_msgs.srv import DispatchGoal, ReportGoalEvent

from mission_manager.navigation_services import _execution_context, _matches


class CommandExchange:
    """Correlate a dispatch receipt and a separate stream of Nav2 events."""

    def __init__(self, commands, ticket, map_revision):
        if ticket.map_revision != map_revision:
            commands.require_review(ticket)
            raise ValueError('A and D map revisions differ')
        self.commands = commands
        self.ticket = ticket
        self.context = _execution_context(ticket, ticket.goal_uuid)
        self.received = False
        self.accepted = False
        self.last_seq = 0
        self.pending_success = None
        self.closed = False

    def request(self):
        return DispatchGoal.Request(**self.context)

    def dispatch(self, call_async):
        if self.closed:
            return None
        try:
            return self.commands.dispatch_queued(self.ticket, lambda: call_async(self.request()))
        except Exception:
            self.hold()
            raise

    def hold(self, *, cause='review_required'):
        """Called on timeout, missing transport evidence or conflicting reports."""
        # Never consume a delayed receipt after a failed SQLite write. Retrying
        # the hold is safe because the ledger matches the entire ticket.
        self.closed = True
        self.pending_success = None
        self.commands.require_review(self.ticket, cause=cause)

    def receipt(self, reply):
        if self.closed or self.received:
            return
        r = DispatchGoal.Response
        if (not isinstance(reply, r) or reply.nav_goal_id != self.ticket.goal_uuid
                or reply.attempt_id != self.ticket.attempt_id
                or reply.result not in (r.RESULT_ACCEPTED, r.RESULT_DUPLICATE)
                or reply.goal_state not in (r.STATE_SENT, r.STATE_ACTIVE, r.STATE_SUCCEEDED)):
            self.hold()
            return
        self.received = True
        if self.pending_success is not None:
            self._arrive(self.pending_success)

    def _arrive(self, seq):
        self.closed = True
        try:
            return self.commands.report(self.ticket, seq, 'SUCCEEDED', nav2_error_code=0)
        except Exception:
            self.hold()
            raise

    def report(self, req):
        if (self.closed or not isinstance(req, ReportGoalEvent.Request)
                or not _matches(req, self.context) or req.event_seq <= self.last_seq):
            return False
        self.last_seq = req.event_seq
        try:
            return self._apply(req)
        except Exception:
            self.closed = True
            self.pending_success = None
            raise

    def _apply(self, req):
        if self.pending_success is not None or req.nav2_error_code != 0:
            self.hold()
            return False
        if req.event == req.EVENT_ACCEPTED:
            self.accepted = self.commands.report(self.ticket, req.event_seq, 'ACCEPTED')
            return self.accepted
        if req.event == req.EVENT_SUCCEEDED and self.accepted:
            if self.received:
                return self._arrive(req.event_seq)
            # An early result must not release the slot before D's receipt.
            current = self.commands.get(self.ticket.command_id)
            if (current['goal_uuid'] != self.ticket.goal_uuid
                    or current['state'] not in ('NAVIGATING', 'WAITING_OBSTACLE', 'CANCELING')):
                self.hold()
                return False
            self.pending_success = req.event_seq
            return True
        # ReportGoalEvent alone proves neither a verified stop nor the absence
        # of delayed sends. A failure or cancellation therefore requires review.
        self.hold()
        return False
