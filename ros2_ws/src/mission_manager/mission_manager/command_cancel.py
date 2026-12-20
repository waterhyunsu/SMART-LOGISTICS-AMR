"""Opt-in no-load cancel protocol. All callbacks run on the A executor.

NavigationCommands calls request_cancel while holding its lock. Never call
the ledger back there. ROS futures are consumed only by poll(), not inline.
"""
from math import isfinite
from time import monotonic
from uuid import uuid4

from action_msgs.srv import CancelGoal
from logistics_msgs.srv import LookupGoal

from mission_manager.command_exchange import CommandExchange
from mission_manager.navigation_services import _matches
from mission_manager.stop_window import StopWindow


class CancelableExchange(CommandExchange):
    def __init__(self, commands, ticket, map_revision, cancel_client, lookup_client, *,
                 now_ns, clock=monotonic, timeout=6.0):
        super().__init__(commands, ticket, map_revision)
        if not isfinite(timeout) or timeout <= 0:
            raise ValueError('invalid cancellation deadline')
        self._cancel = cancel_client
        self._lookup = lookup_client
        self._now_ns = now_ns
        self._clock = clock
        self._timeout = timeout
        self._deadline = None
        self._ack = None
        self._terminal = None
        self._window = None
        self._proof = None
        self._check_id = None

    @property
    def canceling(self):
        return not self.closed and self._deadline is not None

    def can_cancel(self):
        return (not self.closed and self.received and self.accepted
                and self.pending_success is None and self._deadline is None
                and self._cancel.service_is_ready() and self._lookup.service_is_ready())

    def request_cancel(self, ticket):
        """Only the durable CANCELING transition invokes this nonblocking sender."""
        if ticket != self.ticket or not self.can_cancel():
            raise ValueError('cancellation target unavailable')
        goal = bytes.fromhex(ticket.goal_uuid)
        if len(goal) != 16 or not any(goal):
            raise ValueError('single nonzero goal UUID required')
        request = CancelGoal.Request()
        # Never set a time cutoff. In ROS that would include other goals.
        request.goal_info.goal_id.uuid = list(goal)
        self._deadline = self._clock() + self._timeout
        try:
            self._ack = self._cancel.call_async(request)
        except Exception:
            self.closed = True
            raise

    def _apply(self, req):
        if self._deadline is None:
            return super()._apply(req)
        # Store the final fact until the cancel response and stop proof arrive.
        # A second, distinct event after this is contradictory.
        if (self._clock() >= self._deadline or self._terminal is not None
                or self.commands.get(self.ticket.command_id)['state'] != 'CANCELING'
                or req.event not in (req.EVENT_CANCELED, req.EVENT_SUCCEEDED)
                or req.nav2_error_code != 0):
            self.hold()
            return False
        self._terminal = req
        return True

    def odometry(self, message):
        if not self.closed and self._window is not None:
            self._window.add(message, self._now_ns(), self._clock())

    def _confirmed(self):
        return self._window.confirmed(self.ticket.goal_uuid, self._now_ns(), self._clock())

    def poll(self):
        if self.closed:
            return
        try:
            # Observe even when the operator is not polling HTTP. A transient
            # loss must latch REVIEW before a later valid sample can mask it.
            state = self.commands.get(self.ticket.command_id)['state']
            if self._deadline is None:
                if state not in ('ACCEPTED', 'NAVIGATING', 'WAITING_OBSTACLE'):
                    self.hold()
            elif self._clock() >= self._deadline or state != 'CANCELING':
                self.hold()
            elif self._ack.done():
                self._advance(self._ack.result())
        except Exception:
            # A transport or database failure must never release the owner.
            self.hold()

    def _advance(self, ack):
        r = CancelGoal.Response
        event = self._terminal
        if not isinstance(ack, r):
            self.hold()
            return
        if ack.return_code in (r.ERROR_GOAL_TERMINATED, r.ERROR_REJECTED):
            if ack.goals_canceling or (event and event.event != event.EVENT_SUCCEEDED):
                self.hold()
            elif event:
                self._arrive(event.event_seq)
            # A proven success can race a refusal. Otherwise time out to REVIEW.
            return
        if (ack.return_code != r.ERROR_NONE or len(ack.goals_canceling) != 1
                or bytes(ack.goals_canceling[0].goal_id.uuid).hex() != self.ticket.goal_uuid):
            self.hold()
            return
        if event is None:
            return
        if event.event != event.EVENT_CANCELED:
            self.hold()
            return
        if self._window is None:
            self._window = StopWindow()
            self._window.begin(self.ticket.goal_uuid, self._now_ns(), self._clock())
        if self._proof is None:
            if self._confirmed():
                self._check_id = uuid4().hex
                request = LookupGoal.Request(**self.context, check_id=self._check_id)
                self._proof = self._lookup.call_async(request)
            return
        if not self._confirmed():
            self.hold()
            return
        if not self._proof.done():
            return
        reply = self._proof.result()
        if (not isinstance(reply, LookupGoal.Response)
                or not _matches(reply, self.context) or reply.check_id != self._check_id
                or reply.observation != reply.OBS_NO_ACTIVE_GOAL
                or reply.no_pending_dispatch is not True):
            self.hold()
            return
        # The ledger also samples current readiness, map and stopping evidence.
        if not self.commands.report(self.ticket, event.event_seq, 'CANCELED',
                                    stopped=True, no_active_goal=True, no_pending_dispatch=True):
            self.hold()
        self.closed = True
