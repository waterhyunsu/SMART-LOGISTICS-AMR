"""A-side decision only. No ROS graph discovery or hardware safety inference."""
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
        now = self.clock()
        if (type(stamp) not in (float, int) or not now - 1.0 < stamp <= now
                or (self.stamp is not None and stamp < self.stamp)):
            return
        self.stamp = stamp
        self.passed = hardware is True and navigation is True

    def ready(self):
        # An expired or future observation cannot become valid again on a clock jump.
        if self.passed and not 0 <= self.clock() - self.stamp < 1.0:
            self.passed = False
        return self.passed
