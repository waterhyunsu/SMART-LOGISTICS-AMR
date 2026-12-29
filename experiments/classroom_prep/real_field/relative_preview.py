"""One ephemeral map-frame HOME and forward target for a direct Nav2 preview.

No waypoint changes, action dispatch, clearance inference or execution approval.
The owner must check localization, stillness and map identity independently.
"""
from dataclasses import dataclass
import math

from .field_inputs import _source, _stamp, _xy


@dataclass(frozen=True)
class RelativePreview:
    home: tuple
    forward: tuple
    observed_ns: int


def preview_75(msg, publisher_gid, expected_gid, wall_ns, steady_ns):
    """Freeze the original heading too. Do not project HOME from the far end."""
    from geometry_msgs.msg import PoseStamped

    _source(msg, PoseStamped, publisher_gid, expected_gid, wall_ns, steady_ns)
    observed = _stamp(msg.header, wall_ns, steady_ns)
    x, y = _xy(msg.pose)
    q = msg.pose.orientation
    yaw = math.remainder(2 * math.atan2(q.z, q.w), math.tau)
    end = (x + .75 * math.cos(yaw), y + .75 * math.sin(yaw), yaw)
    if not math.isclose(math.dist((x, y), end[:2]), .75, abs_tol=1e-9):
        raise ValueError('invalid relative displacement')
    return RelativePreview((x, y, yaw), end, observed)


@dataclass(frozen=True)
class PreviewGoal:
    """A detached draft, never a command or a motor grant."""
    waypoint: str
    goal_uuid: str
    target: tuple
    nominal_s: float
    imu_margin_s: float
    motion_authorized = False

    def message(self):
        """Build an unstamped Jazzy message for inspection, without creating a node."""
        from builtin_interfaces.msg import Time
        from nav2_msgs.action import NavigateToPose
        from .plan_pair import _pose

        return NavigateToPose.Goal(pose=_pose(self.target, Time()))


class SplitReview:
    """One in-memory F75 → HOME rehearsal. No ledger, transport or recovery.

    Inputs use a common recorded monotonic clock in ns (Observation.stamp in
    seconds). Only the odometry header and its paired wall clock use ROS time.
    """
    def __init__(self, msg, publisher_gid, expected_gid, wall_ns, steady_ns, *, revision):
        from .near_trip import turn_at_target

        if type(revision) is not str or not revision.strip():
            raise ValueError('missing map revision')
        pair = preview_75(msg, publisher_gid, expected_gid, wall_ns, steady_ns)
        self._targets = (pair.home, turn_at_target(pair.forward), pair.home)
        self._observed = pair.observed_ns
        self._revision = revision
        self._created = steady_ns
        self._stopped = 0
        self._odom_gid = None
        self._goals = []
        self._commands = set()
        self._reviewed = []
        self._phase = 'F75'

    def report(self):
        """Share only completed checks, without private poses or identifiers."""
        return dict(mode='OFFLINE', motion_authorized=False, reviewed=list(self._reviewed))

    def _at_rest(self, observation, now_ns, index, goal_id):
        from .navigation import Observation
        from .planned_driver import PlannedDriver

        if (type(observation) is not Observation
                or not observation.valid(now_ns / 1e9, self._revision)
                or not observation.idle() or observation.goal_id != goal_id
                or (self._odom_gid is not None and observation.odom_gid != self._odom_gid)
                or not PlannedDriver._near(observation.pose, self._targets[index])):
            raise ValueError('missing fresh idle observation at expected pose')

    def prepare(self, waypoint, observation, *, command_id, approved_ns, now_ns, parked):
        """Review one recorded decision and a separate stationary IMU fit."""
        from uuid import uuid4
        from mission_manager.navigation_commands import NavigationError, validate_command_id
        from experiments.imu_drift.travel_bias import TravelBias
        from .budget_bench import _fresh
        from .field_replay import _timestamp
        from .near_trip import budget

        # Any failure, including malformed input, closes this rehearsal.
        expected, self._phase = self._phase, 'closed'
        index = len(self._reviewed)
        if (expected not in ('F75', 'HOME') or waypoint != expected
                or not _timestamp(now_ns) or not _timestamp(approved_ns)
                or not self._stopped < approved_ns <= now_ns < approved_ns + 2_000_000_000
                or approved_ns < self._created
                or (index == 0 and not _fresh(now_ns, self._observed))):
            raise ValueError('wrong leg, stale HOME or expired decision')
        try:
            validate_command_id(command_id)
        except NavigationError as exc:
            raise ValueError('invalid command ID') from exc
        if command_id in self._commands:
            raise ValueError('reused command ID')
        self._at_rest(observation, now_ns, index, None)
        fit = TravelBias()
        for row in parked:
            if (not _timestamp(row[0]) or not self._stopped < row[0] <= approved_ns
                    or fit.epoch is not None):
                raise ValueError('expected a separate stationary fit before each decision')
            fit.update(*row)
        if fit.epoch is None:
            raise ValueError('incomplete stationary IMU fit')
        start, target = self._targets[index:index+2]
        limits = budget(start, target, (now_ns - fit.epoch) / 1e9)
        if not limits['within_nominal_limits']:
            raise ValueError('nominal leg exceeds its current budget')
        uid = uuid4().hex
        if uid in self._goals:
            raise ValueError('reused goal UUID')
        self._goals.append(uid)
        self._commands.add(command_id)
        self._odom_gid = observation.odom_gid
        self._departure, self._fit = now_ns, fit.epoch
        self._phase = 'result'
        return PreviewGoal(waypoint, uid, target, limits['nominal_s'], limits['imu_margin_s'])

    def finish(self, goal_uuid, observation, *, accepted, status, error_code, follow_path_status,
               zero_verified, terminal_ns, idle_samples):
        """Check an action result, independent zero proof and post-result stop window.

        idle_samples contains consecutive (Odometry, wall_ns, steady_ns) rows.
        The first marks idle entry, the last is the instant of the handoff.
        """
        from action_msgs.msg import GoalStatus
        from mission_manager.stop_window import StopWindow
        from experiments.imu_drift.travel_bias import TravelBias
        from .field_replay import DEADLINE_NS, _timestamp

        expected, self._phase = self._phase, 'closed'
        if (expected != 'result' or goal_uuid != self._goals[-1]
                or accepted is not True or zero_verified is not True
                or any(type(s) is not int or s != GoalStatus.STATUS_SUCCEEDED
                       for s in (status, follow_path_status))
                or type(error_code) is not int or error_code != 0
                or not _timestamp(terminal_ns) or terminal_ns <= self._departure
                or type(idle_samples) not in (tuple, list) or not idle_samples):
            raise ValueError('unconfirmed result or missing stop evidence')
        window = StopWindow(max_gap_ns=DEADLINE_NS - 1)
        last = terminal_ns
        for i, (msg, wall, now) in enumerate(idle_samples):
            if (not _timestamp(wall) or not _timestamp(now) or not last < now
                    or now - terminal_ns >= (2 if i == 0 else 6) * 10**9
                    or now - self._fit >= TravelBias.MAX_TRIAL_NS):
                raise ValueError('out-of-order or expired handoff')
            if i == 0:
                window.begin(goal_uuid, wall, now / 1e9)
            else:
                window.add(msg, wall, now / 1e9)
            last = now
        if not window.confirmed(goal_uuid, wall, last / 1e9):
            raise ValueError('missing sustained stop')
        self._at_rest(observation, last, len(self._goals), goal_uuid)
        self._stopped = last
        self._reviewed.append(('F75', 'HOME')[len(self._reviewed)])
        self._phase = 'HOME' if len(self._reviewed) == 1 else 'closed'
