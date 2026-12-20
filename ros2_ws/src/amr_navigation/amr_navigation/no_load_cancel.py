"""Opt-in cancellation for A's isolated no-load MOCK commands."""
from collections.abc import Callable
import os
import re
from threading import Lock

from action_msgs.srv import CancelGoal
from rclpy.callback_groups import ReentrantCallbackGroup

from .gate1_mock import GoalContext, Nav2Dispatcher, uuid_hex


class CancelableDispatcher(Nav2Dispatcher):
    """Expose UUID-only cancellation when an independent idle check is supplied.

    controller_idle(gid) must attest that this terminal goal's controller and
    child actions are quiescent and no delayed work can start. A separately
    checks measured standstill. Neither a cancel ack nor a parent result is
    sufficient to release a slot.
    """

    def __init__(self, node, waypoints, *, controller_idle: Callable[[str], bool], **kwargs):
        if not callable(controller_idle):
            raise TypeError('controller_idle must be a goal-specific idle check')
        if (os.getenv('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'OFF'
                or any(map(os.getenv, ('ROS_STATIC_PEERS', 'ROS_DISCOVERY_SERVER',
                                        'ROS_LOCALHOST_ONLY', 'FASTRTPS_DEFAULT_PROFILES_FILE',
                                        'FASTDDS_DEFAULT_PROFILES_FILE', 'FASTDDS_ENVIRONMENT_FILE',
                                        'CYCLONEDDS_URI')))):
            raise RuntimeError('cancel dispatcher requires isolated MOCK discovery')
        super().__init__(node, waypoints, **kwargs)
        self._controller_idle = controller_idle
        self._cancel_lock = Lock()
        self._requests = {}
        self._acknowledged = {}
        # The action client must remain runnable while this service awaits it.
        self._cancel_service = node.create_service(
            CancelGoal, 'cancel_navigation_goal', self._on_cancel,
            callback_group=ReentrantCallbackGroup())

    def _matches(self, gid, record):
        ctx = self.node.contexts.get(gid)
        if (not isinstance(ctx, GoalContext) or ctx.nav_goal_id != gid
                or ctx.plan_version != 1 or ctx.problems(self.waypoints)
                or self.node.attempts.get(ctx.attempt_id) != gid
                or record.ticket.nav_goal_id != gid or record.ticket.goal != ctx):
            return False
        command = re.fullmatch(r'navigation-([A-Za-z0-9_-]{1,64})', ctx.mission_id)
        handle = record.goal_handle
        return (command is not None
                and ctx.step_id == ('' if ctx.waypoint_id == 'HOME' else command[1])
                and handle is not None and handle.accepted is True
                and uuid_hex(handle.goal_id.uuid) == gid)

    async def _on_cancel(self, request, response):
        # Only a verified refusal may be reconciled with a racing success.
        # Fail closed if Nav2 cannot confirm the targeted goal or response.
        response.return_code = response.ERROR_UNKNOWN_GOAL_ID
        info = request.goal_info
        # ROS CancelGoal interprets these as all goals or a time range.
        if info.stamp.sec or info.stamp.nanosec or not any(info.goal_id.uuid):
            return response
        gid = uuid_hex(info.goal_id.uuid)
        try:
            with self._cancel_lock:
                record = self.records.get(gid)
                if record is None or not self._matches(gid, record):
                    return response
                if record.state == 'DONE':
                    response.return_code = response.ERROR_GOAL_TERMINATED
                    return response
                if record.state != 'ACTIVE':
                    return response
                if gid not in self._requests:
                    # Reserve before sending, even if the outcome is uncertain.
                    self._requests[gid] = None
                    self._requests[gid] = record.goal_handle.cancel_goal_async()
                future = self._requests[gid]
            if future is None:
                return response
            ack = await future
            if not isinstance(ack, CancelGoal.Response):
                return response
            if (ack.return_code in (ack.ERROR_REJECTED, ack.ERROR_GOAL_TERMINATED)
                    and not ack.goals_canceling):
                return ack
            if (ack.return_code == ack.ERROR_NONE
                    and len(ack.goals_canceling) == 1
                    and uuid_hex(ack.goals_canceling[0].goal_id.uuid) == gid):
                self._acknowledged[gid] = record
                return ack
        except Exception as exc:
            self.log.warn(f'Cancel unconfirmed for {gid}: {exc}')
        return response

    def confirmed_stop(self, gid):
        record = self.records.get(gid)
        if (record is None or self._acknowledged.get(gid) is not record
                or record.state != 'DONE' or record.terminal != 'CANCELED'
                or record.error_code != 0):
            return False
        try:
            return self._matches(gid, record) and self._controller_idle(gid) is True
        except Exception as exc:
            self.log.warn(f'Controller stop unconfirmed for {gid}: {exc}')
            return False
