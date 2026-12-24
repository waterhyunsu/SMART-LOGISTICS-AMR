"""A's post-terminal odometry evidence. Never authorizes a physical stop on its own."""

import math
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from nav_msgs.msg import Odometry


# MOCK engineering defaults based on airport_sim's stationary_window.
MIN_SAMPLES = 10
DURATION_S = 2
MAX_GAP_S = .25
NS_PER_S = 1_000_000_000
MAX_GAP_NS = int(MAX_GAP_S * NS_PER_S)
MAX_TRAVEL_M = .02
MAX_ROTATION_RAD = math.radians(1)
# Tighter than the preflight speed bounds. These are not calibrated REAL limits.
MAX_LINEAR_MPS = .001
MAX_ANGULAR_RADPS = .001
QUATERNION_NORM_TOLERANCE = .001


def _below_limit(value, limit):
    # Treat roundoff at a motion threshold as motion.
    return value < limit and not math.isclose(value, limit)


def _quiet_pose(msg):
    if msg.header.frame_id != 'odom' or msg.child_frame_id != 'base_footprint':
        return None
    v, w = msg.twist.twist.linear, msg.twist.twist.angular
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    position = (p.x, p.y, p.z)
    orientation = (q.x, q.y, q.z, q.w)
    norm = math.hypot(*orientation)
    if (all(map(math.isfinite, position))
            and abs(norm - 1) <= QUATERNION_NORM_TOLERANCE
            and _below_limit(math.hypot(v.x, v.y, v.z), MAX_LINEAR_MPS)
            and _below_limit(math.hypot(w.x, w.y, w.z), MAX_ANGULAR_RADPS)):
        return position, tuple(component / norm for component in orientation)
    return None


class StopWindow:
    """Collect one uninterrupted run after the terminal report and D acknowledgement."""

    def __init__(self, *, max_gap_ns: int = MAX_GAP_NS):
        if type(max_gap_ns) is not int or not 0 < max_gap_ns <= MAX_GAP_NS:
            raise ValueError('can only tighten the default freshness limit')
        self._max_gap_ns = max_gap_ns
        self._max_gap_s = max_gap_ns / NS_PER_S
        self._gid = None

    def begin(self, gid: str, now_ns: int, steady: float) -> None:
        """Discard all earlier evidence, even when retrying the same goal."""
        self._gid = gid if isinstance(gid, str) and gid.strip() else None
        self._now_ns = self._steady = 0
        if self._observe_clocks(now_ns, steady):
            self._reset()

    def _reset(self):
        self._count = 0
        self._stamp_ns = self._now_ns
        self._received = self._steady

    def _observe_clocks(self, now_ns, steady):
        if self._gid is None:
            return False
        if (type(now_ns) is not int or now_ns <= 0 or now_ns < self._now_ns
                or not math.isfinite(steady) or steady < self._steady):
            # After a clock reset the original cancellation cutoff is meaningless.
            self._gid = None
            return False
        self._now_ns, self._steady = now_ns, steady
        return True

    def add(self, msg: 'Odometry', now_ns: int, steady: float) -> None:
        """Accept only fresh samples with strictly increasing source and receipt times."""
        if not self._observe_clocks(now_ns, steady):
            return
        pose = _quiet_pose(msg)
        stamp = msg.header.stamp
        stamp_ns = stamp.sec * NS_PER_S + stamp.nanosec
        if (pose is None or not 0 <= stamp.nanosec < NS_PER_S
                or not 0 <= now_ns - stamp_ns <= self._max_gap_ns
                or stamp_ns <= self._stamp_ns or steady <= self._received):
            self._reset()
            return

        position, orientation = pose
        if (not self._count or stamp_ns - self._stamp_ns > self._max_gap_ns
                or steady - self._received > self._max_gap_s):
            self._count = 0
            self._start_ns, self._start_steady = stamp_ns, steady
            self._travel = self._rotation = 0.
        else:
            # Sum excursions even when the robot returns to its starting pose.
            self._travel += math.dist(self._position, position)
            # Use the shorter quaternion arc (q == -q) without acos near 1.
            minus = math.dist(self._orientation, orientation)
            plus = math.dist(self._orientation, tuple(-v for v in orientation))
            self._rotation += 4 * math.atan2(min(minus, plus), max(minus, plus))
            if (not _below_limit(self._travel, MAX_TRAVEL_M)
                    or not _below_limit(self._rotation, MAX_ROTATION_RAD)):
                self._reset()
                return
        self._position, self._orientation = position, orientation
        self._count += 1
        self._stamp_ns, self._received = stamp_ns, steady

    def confirmed(self, gid: str, now_ns: int, steady: float) -> bool:
        """Recheck freshness on both clocks at the point of use."""
        if not self._observe_clocks(now_ns, steady) or gid != self._gid:
            return False
        if (now_ns - self._stamp_ns > self._max_gap_ns
                or steady - self._received > self._max_gap_s):
            self._reset()
            return False
        return (
            self._count >= MIN_SAMPLES
            and self._stamp_ns - self._start_ns >= DURATION_S * NS_PER_S
            and self._received >= self._start_steady + DURATION_S
        )
