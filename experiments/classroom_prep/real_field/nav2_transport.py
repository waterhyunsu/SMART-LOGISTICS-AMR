"""Single-owner Jazzy NavigateToPose transport. No server or executor is started here.

The ROS loop provides admission, authenticated ownership, current localization,
the motion interlocks and independent stop evidence. Call poll even after loss
so a late acceptance is canceled. An action result alone never proves a stop.
"""
from dataclasses import dataclass
import math
import time
from uuid import UUID, uuid4


ACTION = '/navigate_to_pose'
_IN_FLIGHT = ('pending', 'active', 'canceling')
_DEFAULT = object()


@dataclass(frozen=True, slots=True)
class TransportSnapshot:
    """Local action client evidence only. No Nav2-wide idle or stop inference.

    goal_id identifies the last send attempt, retained on rejection, loss and
    completion. status_gid is the pinned publisher, not a fresh graph check.
    pending_dispatch covers unresolved acceptance. outstanding additionally
    covers result and cancellation waits. Loss keeps both interlocks set.
    """
    goal_id: str | None
    status_gid: bytes | None
    state: str
    pending_dispatch: bool
    outstanding: bool


def _done(future):
    # A canceled rclpy Future does not report done().
    if future.cancelled():
        raise RuntimeError('local action future canceled')
    return future.done()


class Nav2Transport:
    """Use send, cancel and poll serially from the ROS owner, never from HTTP."""

    def __init__(self, node, free_cell, *, accept_s=2., result_s=_DEFAULT, cancel_s=2.):
        from rclpy.action import ActionClient
        from nav2_msgs.action import NavigateToPose

        self._plan_deadline = result_s is _DEFAULT
        if self._plan_deadline:
            result_s = 105.
        if not callable(free_cell) or not all(
                type(s) in (float, int) and math.isfinite(s) and s > 0
                for s in (accept_s, result_s, cancel_s)):
            raise ValueError('expected free-cell validator and positive finite deadlines')
        self._node = node
        self._free = free_cell
        self._accept_s, self._result_s, self._cancel_s = accept_s, result_s, cancel_s
        self._client = ActionClient(node, NavigateToPose, ACTION)
        self._prefix = node.resolve_topic_name(ACTION) + '/_action/'
        self._seen = set()
        self._state = 'idle'
        self._owner = self._goal_id = None
        self._reason = ''

    @property
    def goal_id(self):
        return self._goal_id

    @property
    def status_gid(self):
        """Pinned action status publisher for the local driver's independent check."""
        return self._owner

    @property
    def reason(self):
        return self._reason

    def snapshot(self) -> TransportSnapshot:
        """Read the serialized owner's state without polling or advancing futures."""
        state = self._state
        pending = state in ('pending', 'lost') or (state == 'canceling' and self._handle is None)
        return TransportSnapshot(self._goal_id, self._owner, state, pending,
                                 state in _IN_FLIGHT or state == 'lost')

    def _endpoint(self):
        """Refuse simulated time, split/duplicate services and server replacement."""
        try:
            if (self._node.get_parameter('use_sim_time').value is not False or
                    self._node.get_clock().ros_time_is_active or
                    self._node.count_publishers('/clock') or not self._client.server_is_ready()):
                return None
            for part in ('send_goal', 'get_result', 'cancel_goal'):
                if self._node.count_services(self._prefix + part) != 1:
                    return None
            status, = self._node.get_publishers_info_by_topic(self._prefix + 'status')
            gid = bytes(status.endpoint_gid)
            return gid if any(gid) else None
        except Exception:
            return None

    def available(self):
        if self._client is None:
            return False
        owner = self._endpoint()
        if owner is None or self._state == 'lost':
            return False
        # Keep the navigator observed at admission for the whole trip. Recheck
        # just before each send, even if the previous leg already completed.
        if self._owner is None:
            self._owner = owner
        return owner == self._owner

    def send(self, target, *, goal_id=None, admit=None, leg=None):
        """Reserve the attempt before the first possibly ambiguous network call."""
        from nav2_msgs.action import NavigateToPose
        from unique_identifier_msgs.msg import UUID as GoalID
        from .plan_pair import _pose

        if self._state in _IN_FLIGHT or self._state == 'lost':
            raise RuntimeError('previous attempt outstanding or uncertain')
        gid = uuid4().hex if goal_id is None else goal_id
        if (not isinstance(gid, str) or len(gid) != 32 or UUID(gid).hex != gid or
                gid == '0' * 32 or gid in self._seen):
            raise ValueError('invalid or reused goal UUID')
        if (not isinstance(target, (list, tuple)) or len(target) != 3 or
                not all(type(v) in (float, int) and math.isfinite(v) for v in target)):
            raise ValueError('expected finite map x, y, yaw')
        point = tuple(map(float, target))
        if abs(point[2]) > math.pi or self._free(*point[:2]) is not True:
            raise ValueError('invalid heading or unobserved target')
        if not self.available():
            raise RuntimeError('Nav2 action server or field clock unavailable')
        stamp = self._node.get_clock().now().to_msg()
        if stamp.sec <= 0 or not 0 <= stamp.nanosec < 10**9:
            raise RuntimeError('invalid field clock')
        goal = NavigateToPose.Goal(pose=_pose(point, stamp))
        uid = GoalID(uuid=list(bytes.fromhex(gid)))
        # A plan-bound transport shares the original owner deadline. Replans,
        # slow dispatch or a later acceptance cannot renew it. Keep explicitly
        # shorter transport settings and both acknowledgement deadlines.
        end = None
        if leg is not None:
            from .budget_bench import LegBudget, estimate, sample_current
            if (type(leg) is not LegBudget or leg.goal_id != gid or admit is None
                    or (leg.distance_m, leg.duration_s) != estimate(leg.planned_m)
                    or not sample_current(time.monotonic(), leg.started)):
                raise ValueError('missing or invalid plan-bound deadline')
            end = leg.started + (leg.duration_s if self._plan_deadline
                                 else min(self._result_s, leg.duration_s))
        # Map validation and DDS graph discovery can outlive the observation.
        # A new ROS stamp must never renew the operator's previous approval.
        if self._free(*point[:2]) is not True:
            raise ValueError('target or command path changed during discovery')
        if admit is not None and admit() is not True:
            return None
        start = time.monotonic()
        if leg is not None and (not sample_current(start, leg.started) or start >= end):
            return None
        self._seen.add(gid)
        self._goal_id = gid
        self._handle = self._accept = self._result = self._ack = None
        self._cancel_sent = self._ack_ok = False
        self._state, self._reason = 'pending', ''
        self._end = start + self._result_s if end is None else end
        self._deadline = min(start + self._accept_s, self._end)
        try:
            self._accept = self._client.send_goal_async(goal, goal_uuid=uid)
            if self._accept is None:
                self._lose('send_uncertain')
        except Exception:
            self._lose('send_uncertain')
        return gid

    def _cancel_once(self):
        if self._handle is None or self._cancel_sent:
            return
        self._cancel_sent = True
        try:
            # Only the verified, nonzero UUID. Never send a wildcard cancellation.
            if bytes(self._handle.goal_id.uuid).hex() != self._goal_id:
                raise ValueError('changed handle')
            self._ack = self._handle.cancel_goal_async()
            if self._ack is None:
                self._lose('cancel_uncertain')
        except Exception:
            self._lose('cancel_uncertain')

    def _lose(self, reason):
        if self._state != 'lost':
            self._state, self._reason = 'lost', reason
        self._cancel_once()

    def cancel(self):
        """Latch cancellation before acceptance. Do not extend a pending deadline."""
        if self._state in ('pending', 'active'):
            self._deadline = min(self._deadline, time.monotonic() + self._cancel_s)
            self._state = 'canceling'
            self._cancel_once()

    def retire(self):
        """Final owner call. Fence the client and catch acceptance after shutdown.

        An idle or completed client must leave the node before the next leg.
        Keep the executor and client alive for uncertain goals. Sending a
        cancellation never clears a review lock or proves termination.
        """
        if self._state not in _IN_FLIGHT and self._state != 'lost':
            if self._client is not None:
                self._client.destroy()
                self._client = None
            return
        self._lose('owner_closed')
        # poll() is serialized with retirement. Transfer a pending acceptance
        # to the callback exactly once so no later poll can consume it too.
        future, self._accept = self._accept, None
        if future is None:
            return
        expected = self._goal_id

        def cancel_late(reply):
            try:
                handle = reply.result()
                if (handle.accepted is True and self._goal_id == expected
                        and bytes(handle.goal_id.uuid).hex() == expected):
                    self._handle = handle
                    self._cancel_once()
            except Exception:
                # An ambiguous acceptance stays lost. No wildcard retries.
                return

        if future.done():
            cancel_late(future)
        else:
            future.add_done_callback(cancel_late)

    def _expired(self):
        # A ready future can be consumed after a preemption in this same poll.
        if self._state in _IN_FLIGHT and time.monotonic() >= self._deadline:
            self._lose(self._state + '_timeout')
        return self._state == 'lost'

    def _accepted(self):
        if not _done(self._accept):
            return
        future, self._accept = self._accept, None
        handle = future.result()
        self._expired()  # Still inspect a late acceptance to cancel its exact UUID.
        if bytes(handle.goal_id.uuid).hex() != self._goal_id:
            self._lose('wrong_goal')
        elif handle.accepted is False:
            if self._state != 'lost':
                self._state = 'rejected'
        elif handle.accepted is True:
            self._handle = handle
            if self._state in ('canceling', 'lost'):
                self._cancel_once()
            else:
                self._state, self._deadline = 'active', self._end
            if self._state != 'lost':
                self._result = handle.get_result_async()
        else:
            self._lose('invalid_acceptance')

    def _outcome(self):
        from action_msgs.msg import GoalStatus
        from action_msgs.srv import CancelGoal

        if self._state == 'canceling' and self._ack is not None and _done(self._ack):
            reply = self._ack.result()
            if self._expired():
                return
            if (reply.return_code != CancelGoal.Response.ERROR_NONE or
                    len(reply.goals_canceling) != 1 or
                    bytes(reply.goals_canceling[0].goal_id.uuid).hex() != self._goal_id):
                self._lose('cancel_not_confirmed')
                return
            self._ack_ok = True
            self._ack = None
        if not _done(self._result):
            return
        reply = self._result.result()
        code = reply.result.error_code
        if self._expired():
            return
        if self._state == 'canceling':
            if reply.status != GoalStatus.STATUS_CANCELED or code != 0:
                self._lose('cancel_race')
            elif self._ack_ok:
                self._state = 'canceled'
        elif reply.status == GoalStatus.STATUS_SUCCEEDED and code == 0:
            self._state = 'succeeded'
        elif reply.status == GoalStatus.STATUS_ABORTED:
            self._state = 'aborted'
        else:
            self._lose('unconfirmed_result')

    def poll(self):
        """Return a transport state. 'lost' remains latched for this instance."""
        if self._state not in _IN_FLIGHT and self._state != 'lost':
            return self._state
        try:
            if self._state != 'lost':
                if not self.available():
                    self._lose('endpoint_changed')
                else:
                    self._expired()
            if self._accept is not None:
                self._accepted()
            if self._handle is not None and self._state in ('active', 'canceling'):
                self._outcome()
        except Exception:
            self._lose('transport_error')
        return self._state
