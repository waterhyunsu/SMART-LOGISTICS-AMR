"""Single-owner Jazzy NavigateToPose transport. No server or executor is started here.

The ROS loop provides admission, authenticated ownership, current localization,
the motion interlocks and independent stop evidence. Call poll even after loss
so a late acceptance is canceled. An action result alone never proves a stop.
"""
import math
import time
from uuid import UUID, uuid4


ACTION = '/navigate_to_pose'
_IN_FLIGHT = ('pending', 'active', 'canceling')


def _done(future):
    # A canceled rclpy Future does not report done().
    if future.cancelled():
        raise RuntimeError('local action future canceled')
    return future.done()


class Nav2Transport:
    """Use send, cancel and poll serially from the ROS owner, never from HTTP."""

    def __init__(self, node, free_cell, *, accept_s=2., result_s=105., cancel_s=2.):
        from rclpy.action import ActionClient
        from nav2_msgs.action import NavigateToPose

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
        owner = self._endpoint()
        if owner is None or self._state == 'lost':
            return False
        # Keep the navigator observed at admission for the whole trip. Recheck
        # just before each send, even if the previous leg already completed.
        if self._owner is None:
            self._owner = owner
        return owner == self._owner

    def send(self, target, *, goal_id=None, admit=None):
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
        # Map validation and DDS graph discovery can outlive the observation.
        # A new ROS stamp must never renew the operator's previous approval.
        if admit is not None and admit() is not True:
            return None
        self._seen.add(gid)
        self._goal_id = gid
        self._handle = self._accept = self._result = self._ack = None
        self._cancel_sent = self._ack_ok = False
        self._state, self._reason = 'pending', ''
        start = time.monotonic()
        self._end = start + self._result_s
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

    def _accepted(self):
        if not _done(self._accept):
            return
        future, self._accept = self._accept, None
        handle = future.result()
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
                elif time.monotonic() >= self._deadline:
                    self._lose(self._state + '_timeout')
            if self._accept is not None:
                self._accepted()
            if self._handle is not None and self._state in ('active', 'canceling'):
                self._outcome()
        except Exception:
            self._lose('transport_error')
        return self._state
