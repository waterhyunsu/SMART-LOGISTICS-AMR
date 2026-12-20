"""Single synthetic controller used only by the isolated classroom server."""
from time import monotonic
from uuid import uuid4

from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.task import Future

from amr_navigation.gate1_mock import MockNav2Server, uuid_hex


class SyntheticMotion(MockNav2Server):
    """Hold one child until the fixture completes it. Never publish a velocity."""

    def __init__(self, owner, start, counts, *, delay):
        super().__init__()
        self._owner = owner
        self._counts = counts
        self._delay = delay
        self._active = None
        self.pose = start
        self.observed = None
        self._odom = self.create_publisher(Odometry, 'odom', 10)
        self.create_timer(.05, self._tick)

    @property
    def stopped(self):
        return self._active is None

    def on_cancel(self, handle):
        self._counts['cancels'] += 1
        self._owner.seal(uuid_hex(handle.goal_id.uuid))
        return super().on_cancel(handle)

    async def execute(self, handle):
        gid = uuid_hex(handle.goal_id.uuid)
        self._counts['sends'] += 1
        child = uuid4().hex
        release = Future()

        def launch():
            self._active = handle, monotonic(), release

        if not self.stopped or not self._owner.send(gid, child, launch):
            handle.abort()
            return NavigateToPose.Result()
        await release
        self._owner.seal(gid)
        if handle.is_cancel_requested:
            handle.canceled()
            status = GoalStatus.STATUS_CANCELED
        else:
            goal = handle.request.pose.pose
            self.pose = (goal.position.x, goal.position.y, 0.)
            handle.succeed()
            status = GoalStatus.STATUS_SUCCEEDED
        self._owner.finish(gid, child, status)
        self._active = None
        return NavigateToPose.Result()

    def _tick(self):
        if self._active:
            handle, started, release = self._active
            due = self._delay is not None and monotonic() - started >= self._delay
            if not release.done() and (handle.is_cancel_requested or due):
                release.set_result(None)
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_footprint'
        msg.pose.pose.orientation.w = 1.
        msg.pose.pose.position.x, msg.pose.pose.position.y = self.pose[:2]
        if not self.stopped:
            msg.twist.twist.linear.x = .1
        self._odom.publish(msg)
        self.observed = monotonic()
