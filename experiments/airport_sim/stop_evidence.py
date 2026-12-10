"""Independent stop evidence for a sealed FollowPath generation in the airport SIM."""
from collections import deque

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
        if sim_now_ns <= 0:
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
                             received - self.received > .25):
            self.samples.clear()
        self.samples.append((stamp_ns, pose))
        self.received = received
        while self.samples and stamp_ns - self.samples[0][0] > 2_250_000_000:
            self.samples.popleft()

    def confirmed(self, sim_now_ns, steady_now):
        if not self.quiet or not self.samples:
            return False
        if not (0 <= steady_now - self.received <= .25 and
                0 <= sim_now_ns - self.samples[-1][0] <= 250_000_000):
            return False
        try:
            return "max_yaw_drift_rad" in stationary_window(list(self.samples))
        except ValueError:
            return False
