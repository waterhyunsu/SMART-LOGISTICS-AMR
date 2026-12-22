"""Single-consumer Nav2 adapter for stationary route previews on a private field map."""
import math
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from rclpy.action import ActionClient


def _pose(target, stamp):
    x, y, yaw = target
    if not all(math.isfinite(v) for v in target):
        raise ValueError('invalid temporary point')
    msg = PoseStamped()
    msg.header.frame_id = 'map'
    msg.header.stamp = stamp
    msg.pose.position.x = float(x)
    msg.pose.position.y = float(y)
    msg.pose.orientation.z = math.sin(yaw / 2)
    msg.pose.orientation.w = math.cos(yaw / 2)
    return msg


def _measure(response, target, free_cell):
    if response.status != GoalStatus.STATUS_SUCCEEDED or response.result.error_code != 0:
        raise RuntimeError('planning failed')
    path = response.result.path
    if path.header.frame_id != 'map' or len(path.poses) < 2:
        raise ValueError('missing map path')
    points = [(p.pose.position.x, p.pose.position.y) for p in path.poses]
    if not all(math.isfinite(x) and math.isfinite(y) and free_cell(x, y)
               for x, y in points):
        raise ValueError('invalid or unobserved path point')
    length = sum(math.dist(a, b) for a, b in zip(points, points[1:]))
    goal_error = math.dist(points[-1], target[:2])
    if goal_error > .08 or not 0 < length < math.inf:
        raise ValueError('path endpoint or length outside preview limits')
    return dict(length_m=round(length, 4), n=len(points), goal_error_m=goal_error,
                status=response.status, code=response.result.error_code)


class PlanPair:
    """Poll from an existing sensor loop. Terminate the trial on any exception."""

    def __init__(self, node, session, free_cell):
        self._client = ActionClient(node, ComputePathToPose, '/compute_path_to_pose')
        self._session = session
        self._free = free_cell
        self._job = self._accepted = self._result = None
        self._legs = []

    def available(self):
        return self._client.server_is_ready()

    def step(self, stamp, targets, inputs_ready):
        """Start from live localization. The return leg starts at the temporary goal."""
        if not inputs_ready or not self.available():
            if self._job:
                raise RuntimeError('lost planning inputs')
            return
        if self._job is None:
            self._job = self._session.take()
            if self._job is None:
                return
            self._targets = {key: tuple(targets[key]) for key in ('HOME', self._job.destination)}
            self._deadline = time.monotonic() + 5
        if time.monotonic() >= self._deadline or not self._session.status()['preview_busy']:
            raise RuntimeError('expired preview')
        src, dst = 'HOME', self._job.destination
        if self._legs:
            src, dst = dst, src
        if self._accepted is not None:
            if not self._accepted.done():
                return
            handle = self._accepted.result()
            self._accepted = None
            if not handle.accepted:
                raise RuntimeError('planner rejected request')
            self._result = handle.get_result_async()
        if self._result is None:
            goal = ComputePathToPose.Goal()
            goal.planner_id = 'GridBased'
            goal.use_start = src != 'HOME'
            if goal.use_start:
                goal.start = _pose(self._targets[src], stamp)
            goal.goal = _pose(self._targets[dst], stamp)
            self._accepted = self._client.send_goal_async(goal)
            return
        if not self._result.done():
            return
        values = _measure(self._result.result(), self._targets[dst], self._free)
        self._result = None
        self._legs.append(dict(src=src, dst=dst, from_live_pose=src == 'HOME', **values))
        if len(self._legs) == 2:
            if not self._session.finish(self._job, *(leg['length_m'] for leg in self._legs)):
                raise RuntimeError('expired or discarded preview')
            completed, self._legs = self._legs, []
            self._job = None
            return completed
