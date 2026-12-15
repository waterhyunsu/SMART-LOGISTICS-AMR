"""A-side decision only. No ROS graph discovery or hardware safety inference."""
from math import isfinite
from time import monotonic


class Readiness:
    """A paired C/D observation, timestamped at the oldest local observation."""

    def __init__(self, clock=monotonic):
        self.clock = clock
        self.stamp = None
        self.passed = False

    def observe(self, hardware, navigation, stamp):
        # A delayed OK may not clear a newer fault. A malformed sample fails closed.
        self.passed = False
        if (type(stamp) not in (float, int) or not isfinite(stamp)
                or stamp > self.clock() or (self.stamp is not None and stamp < self.stamp)):
            return
        self.stamp = stamp
        self.passed = hardware is True and navigation is True

    def ready(self):
        return self.passed and 0 <= self.clock() - self.stamp < 1.0
