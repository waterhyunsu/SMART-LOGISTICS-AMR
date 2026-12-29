"""Independent stop evidence for a sealed FollowPath generation in the airport SIM."""
from collections import deque
import math

from report_runs import stationary_window


class StopEvidence:
    def __init__(self, children):
        self.children = frozenset(children)
        self.states = {}
        self.quiet = False
        self.samples = deque(maxlen=512)
        self.received = None
        self.not_before_ns = None
        self.last_clock_ns = None

    def status(self, updates):
        self.states.update(updates)
        # An unrelated active goal vetoes release, but is never canceled by us.
        self.quiet = bool(self.children) and all(
            self.states.get(child) in (4, 5, 6) for child in self.children
        ) and all(state in (4, 5, 6) for state in self.states.values())
        if not self.quiet:
            self.reset_window()

    def reset_window(self):
        self.samples.clear()
        self.not_before_ns = None
        self.last_clock_ns = None
        self.received = None

    def cancel_targets(self):
        return {child for child in self.children if self.states.get(child) in (1, 2)}

    def position(self, stamp_ns, pose, received, sim_now_ns):
        if not self.quiet:
            return
        if (sim_now_ns <= 0 or stamp_ns <= 0 or not math.isfinite(received)
                or len(pose) != 3 or not all(map(math.isfinite, pose))):
            self.reset_window()
            return
        if self.last_clock_ns is not None and sim_now_ns < self.last_clock_ns:
            self.reset_window()
        self.last_clock_ns = sim_now_ns
        if self.not_before_ns is None:
            self.not_before_ns = sim_now_ns
        # Delivery can lag behind action status by an entire subscription queue.
        if stamp_ns < self.not_before_ns:
            return
        if self.samples and (stamp_ns <= self.samples[-1][0] or
                             stamp_ns - self.samples[-1][0] > 250_000_000 or
                             not 0 <= received - self.received <= .25):
            self.samples.clear()
        self.samples.append((stamp_ns, pose))
        self.received = received
        while self.samples and stamp_ns - self.samples[0][0] > 2_250_000_000:
            self.samples.popleft()

    def hold_reason(self, sim_now_ns, steady_now):
        """Report the blocking condition without extending or consuming the proof."""
        if not self.quiet:
            return 'motion_goal_unresolved'
        if not self.samples:
            return 'no_world_pose'
        if not 0 <= steady_now - self.received <= .25:
            return 'receipt_clock_or_age'
        age = sim_now_ns - self.samples[-1][0]
        if age < 0:
            return 'pose_ahead_of_clock'
        if not age <= 250_000_000:
            return 'pose_stale'
        try:
            if "max_yaw_drift_rad" not in stationary_window(list(self.samples)):
                return 'missing_heading'
        except ValueError as error:
            return str(error)
        return None

    def confirmed(self, sim_now_ns, steady_now):
        return self.hold_reason(sim_now_ns, steady_now) is None
