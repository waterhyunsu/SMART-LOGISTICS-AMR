"""One local planner request at a time. No approval or navigation action."""
from dataclasses import dataclass
import math
import time
from uuid import uuid4

from mission_manager.navigation_commands import validate_command

from .budget_bench import _ns
from .destinations import FIELD_IDS, Proposal
from .field_inputs import read_action_path
from .nav2_transport import _done
from .navigation import _valid_gid, _valid_pose


ACTION = '/compute_path_to_pose'


@dataclass(frozen=True)
class PlannedPath:
    proposal: Proposal
    path: object  # Original nav_msgs/Path. Recheck at use without restamping.


class PlanRequest:
    """Poll on the serialized owner loop. A failed request retires this client."""

    def __init__(self, node, status_gid, *, clock=time.monotonic):
        from nav2_msgs.action import ComputePathToPose
        from rclpy.action import ActionClient

        if not _valid_gid(status_gid) or not callable(clock):
            raise ValueError('expected a pinned planner and steady clock')
        self._node, self._gid, self._clock = node, status_gid, clock
        self._prefix = node.resolve_topic_name(ACTION) + '/_action/'
        self._client = ActionClient(node, ComputePathToPose, ACTION)
        self._used = set()
        self._reviewed = None
        self._proposal = self._accept = self._result = None
        self._aborted = False

    def _check(self):
        node = self._node
        if (node.get_parameter('use_sim_time').value is not False
                or node.get_clock().ros_time_is_active or node.count_publishers('/clock')
                or not self._client.server_is_ready()
                or any(node.count_services(self._prefix + part) != 1
                       for part in ('send_goal', 'get_result', 'cancel_goal'))):
            raise RuntimeError('planner or clock unavailable')
        publisher, = node.get_publishers_info_by_topic(self._prefix + 'status')
        now = _ns(self._clock())
        if (bytes(publisher.endpoint_gid) != self._gid or not 0 < self._last <= now < self._end):
            raise RuntimeError('planner changed or expired')
        self._last = now

    def begin(self, proposal, target):
        """Target must come from A's reconciled local file for this proposal."""
        return self._issue(proposal, target, verify=False)

    def recheck(self, proposal):
        """One fresh query for the exact target after a local operator decision."""
        if self._reviewed is None or self._reviewed != proposal:
            raise ValueError('no matching preview')
        return self._issue(proposal, self._target, verify=True)

    def _issue(self, proposal, target, *, verify):
        from nav2_msgs.action import ComputePathToPose
        from unique_identifier_msgs.msg import UUID
        from .plan_pair import _pose

        if self._proposal is not None or self._aborted:
            raise RuntimeError('planning session busy or retired')
        if (type(proposal) is not Proposal or proposal.waypoint_id not in (*FIELD_IDS, 'F75')
                or not _valid_pose(target)):
            raise ValueError('invalid planning inputs')
        validate_command(proposal.command_id, proposal.waypoint_id, proposal.map_revision)
        if not verify and proposal.command_id in self._used:
            raise ValueError('proposal already planned')
        self._reviewed = None
        self._verifying = verify
        self._used.add(proposal.command_id)
        self._proposal, self._target = proposal, target
        self._uuid = uuid4().bytes
        try:
            self._last = _ns(self._clock())
            self._end = self._last + 5_000_000_000
            stamp = self._node.get_clock().now().to_msg()
            if stamp.sec <= 0 or not 0 <= stamp.nanosec < 10**9:
                raise ValueError('invalid request time')
            self._sent = stamp.sec * 10**9 + stamp.nanosec
            goal = ComputePathToPose.Goal(planner_id='GridBased', use_start=False,
                                         goal=_pose(target, stamp))
            self._check()
            self._accept = self._client.send_goal_async(goal, goal_uuid=UUID(uuid=list(self._uuid)))
            if self._accept is None:
                raise RuntimeError('planner send uncertain')
            return self._uuid.hex()
        except Exception:
            self.abort()
            raise RuntimeError('planner request unavailable') from None

    def abort(self):
        """Retire immediately. A late acceptance is canceled only for this UUID."""
        if self._aborted:
            return
        self._aborted = True
        if self._accept is None:
            self._client.destroy()
        else:
            if self._accept.done():
                self._cancel(self._accept)
            else:
                self._accept.add_done_callback(self._cancel)

    def _cancel(self, future):
        try:
            handle = future.result()
            if handle.accepted is True and bytes(handle.goal_id.uuid) == self._uuid:
                handle.cancel_goal_async()
        except Exception:
            # There is no permission to retry even if cancellation is uncertain.
            return

    def poll(self):
        """Consume one success once. None means pending or no outstanding request."""
        from action_msgs.msg import GoalStatus
        from nav2_msgs.action import ComputePathToPose

        if self._proposal is None or self._aborted:
            return None
        try:
            self._check()
            if not _done(self._accept):
                return None
            handle = self._accept.result()
            if handle.accepted is not True or bytes(handle.goal_id.uuid) != self._uuid:
                raise RuntimeError('unconfirmed planner goal')
            if self._result is None:
                self._result = handle.get_result_async()
            if not _done(self._result):
                return None
            reply = self._result.result()
            if (type(reply) is not ComputePathToPose.Impl.GetResultService.Response
                    or reply.status != GoalStatus.STATUS_SUCCEEDED or reply.result.error_code != 0):
                raise RuntimeError('planning failed')
            path = reply.result.path
            wall = self._node.get_clock().now().nanoseconds
            steady = _ns(self._clock())
            points, oldest = read_action_path(path, wall, steady)
            if (wall - (steady - _ns(oldest)) < self._sent
                    or math.dist(points[-1], self._target[:2]) > .08):
                raise ValueError('unrelated plan')
            self._check()
            result = PlannedPath(self._proposal, path)
            if not self._verifying:
                self._reviewed = self._proposal
            self._proposal = self._accept = self._result = None
            return result
        except Exception:
            self.abort()
            raise RuntimeError('planning result unconfirmed') from None
