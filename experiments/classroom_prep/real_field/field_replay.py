"""Conservative PC-side timing for the field owner's sensor inputs. No ROS or I/O."""
from dataclasses import replace
from math import nextafter

from .budget_bench import _ns


DEADLINE_NS = 180_000_000
CLOCK_STEP_NS = 5_000_000
PAIRED = frozenset(('/joint_states', '/moveit/imu_corrected', '/odom'))
REQUIRED = PAIRED | {'/scan', '/battery_state'}


def _timestamp(ns):
    return type(ns) is int and 0 < ns < 2**63


def _restrict(observation, oldest, now, flag):
    if oldest is None or not 0 < _ns(observation.stamp) <= now:
        return replace(observation, **{flag: False})
    seconds = oldest / 1_000_000_000
    if _ns(seconds) > oldest:
        seconds = nextafter(seconds, 0.)
    return replace(observation, stamp=min(observation.stamp, seconds))


class SensorWindow:
    """One serialized consumer per observation session.

    The caller validates values, publishers and physical interlocks separately.
    Only an exact match of all three board-derived stamps refreshes feedback.
    A newer partial tuple must never extend the previous tuple's deadline.
    """

    def __init__(self):
        self._last = {}
        self._received = {}
        self._pending = {}
        self._feedback = None
        self._wall = self._steady = 0
        self.reason = None

    def _fault(self, reason):
        self.reason = reason
        return False

    def _advance(self, wall_ns, steady_ns):
        if self.reason:
            return False
        if (not _timestamp(wall_ns) or not _timestamp(steady_ns)
                or wall_ns < self._wall or steady_ns < self._steady):
            return self._fault('invalid or regressed PC clock')
        self._wall, self._steady = wall_ns, steady_ns
        # Check the held input before replacing it. Neither a wall clock
        # adjustment nor a new reception can forgive a missed deadline.
        for stamp, reference, _ in self._last.values():
            if max(wall_ns - stamp, steady_ns - reference) >= DEADLINE_NS:
                return self._fault('sensor expired')
        if self._feedback:
            stamp, reference = self._feedback
            if max(wall_ns - stamp, steady_ns - reference) >= DEADLINE_NS:
                return self._fault('feedback tuple expired')
        return True

    def observe(self, topic, stamp_ns, wall_ns, steady_ns, *, sequence=None):
        """Add one report. Success means buffered, not ready or authorized.

        All times are integer ns. stamp_ns is the original publisher's system
        time. wall_ns and steady_ns are PC system and monotonic reception times.
        Sequence, when available, is a source counter per stream, not a locally
        generated callback count. Archives without counters are diagnostic only.
        """
        if not self._advance(wall_ns, steady_ns):
            return False
        if type(topic) is not str or topic not in REQUIRED or not _timestamp(stamp_ns):
            return self._fault('invalid sensor input')
        age = wall_ns - stamp_ns
        if not 0 <= age < DEADLINE_NS or steady_ns <= age:
            return self._fault('future or stale source')
        if sequence is not None and (type(sequence) is not int or sequence < 0):
            return self._fault('invalid sequence')
        previous = self._last.get(topic)
        if previous:
            old_stamp, _, old_seq = previous
            if stamp_ns <= old_stamp or steady_ns <= self._received[topic]:
                return self._fault('duplicate or regressed time')
            if sequence != (None if old_seq is None else old_seq + 1):
                return self._fault('source sequence changed or skipped')
        # Charge the measured transmission age once, then age on the local
        # monotonic clock. Keep checking wall age independently at point of use.
        reference = steady_ns - age
        self._last[topic] = stamp_ns, reference, sequence
        self._received[topic] = steady_ns
        if topic in PAIRED:
            group = self._pending.setdefault(stamp_ns, {})
            group[topic] = reference
            if len(self._pending) > 32:
                return self._fault('feedback backlog')
            if self._feedback:
                for stamp, members in self._pending.items():
                    if any(self._last[t][0] > stamp for t in PAIRED - members.keys()):
                        return self._fault('skipped feedback stamp')
            if len(group) == len(PAIRED):
                self._feedback = stamp_ns, min(group.values())
                # During startup the raw wheel stream can precede the filter.
                self._pending = {k: v for k, v in self._pending.items() if k > stamp_ns}
        return True

    def oldest_ns(self, wall_ns, steady_ns):
        """Oldest timing evidence in PC monotonic ns, never a motor permit."""
        refs = self.references_ns(wall_ns, steady_ns)
        return min(refs.values()) if refs else None

    def references_ns(self, wall_ns, steady_ns):
        """Snapshot each contributing monotonic reference for offline attribution."""
        if (not self._advance(wall_ns, steady_ns) or not self._feedback
                or self._last.keys() != REQUIRED):
            return None
        return {'feedback': self._feedback[1], '/scan': self._last['/scan'][1],
                '/battery_state': self._last['/battery_state'][1]}

    def matched_ns(self, stamp):
        """Only the exact completed tuple, even with newer parts in flight."""
        if self.reason or not self._feedback or self._feedback[0] != stamp:
            return None
        return self._feedback[1]

    def restrict(self, observation, wall_ns, steady_ns):
        """Only tighten an existing trusted Observation. Missing counters veto readiness."""
        oldest = self.oldest_ns(wall_ns, steady_ns)
        if any(seq is None for _, _, seq in self._last.values()):
            oldest = None
        return _restrict(observation, oldest, steady_ns, 'hw_ready')


class ClockWindow:
    """A veto on clock_ok from matched four-stamp probes during one session.

    The owner authenticates each peer, binds the reply to a pending probe and
    supplies both original PC send times. No summary or archived run can be
    used in place of individual replies. No time offset is applied to commands.
    """

    def __init__(self):
        self._last = None
        self._wall = self._steady = 0
        self.offset_bounds_ns = None
        self._lead_reserve_ns = 0
        self.reason = None

    def _fault(self, reason):
        self.reason = reason
        return False

    def _advance(self, wall_ns, steady_ns):
        if self.reason:
            return False
        if (not _timestamp(wall_ns) or not _timestamp(steady_ns)
                or wall_ns < self._wall or steady_ns < self._steady):
            return self._fault('invalid or regressed PC clock')
        self._wall, self._steady = wall_ns, steady_ns
        if self._last:
            t1, sent = self._last[1], self._last[5]
            if max(wall_ns - t1, steady_ns - sent) >= DEADLINE_NS:
                return self._fault('probe expired')
            if abs((wall_ns - t1) - (steady_ns - sent)) >= CLOCK_STEP_NS:
                return self._fault('PC clock step')
        return True

    def observe(self, sequence, t1_ns, t2_ns, t3_ns, t4_ns, sent_ns, received_ns):
        """t1/t4 PC wall, t2/t3 robot wall, sent/received PC monotonic ns."""
        if not self._advance(t4_ns, received_ns):
            return False
        probe = (sequence, t1_ns, t2_ns, t3_ns, t4_ns, sent_ns, received_ns)
        if (type(sequence) is not int or sequence < 0
                or not all(map(_timestamp, probe[1:]))):
            return self._fault('invalid probe')
        if self._last and (sequence != self._last[0] + 1 or any(
                a <= b for a, b in zip(probe[1:], self._last[1:]))):
            return self._fault('duplicate, reversed or missing probe')
        elapsed = received_ns - sent_ns
        rtt = t4_ns - t1_ns
        # Direct-clock captures checked PC wall RTT against PC monotonic RTT
        # within 5 ms. Both must also fit the owner's tighter input lifetime.
        if (not 0 < elapsed < DEADLINE_NS or not 0 < rtt < DEADLINE_NS
                or abs(rtt - elapsed) >= CLOCK_STEP_NS):
            return self._fault('stale probe or clock step')
        if not t1_ns <= t2_ns <= t3_ns <= t4_ns or t2_ns - t1_ns >= 150_000_000:
            return self._fault('future, reversed or expired transmission')
        # Robot minus PC offset, matching clock_report. A future timestamp in
        # either direction was rejected above, so zero lies in each interval.
        low, high = t3_ns - t4_ns, t2_ns - t1_ns
        # A robot clock ahead of the PC makes robot -> PC samples look
        # younger. Do not assume a constant offset or symmetric network.
        # A faster reply must not rejuvenate an older held observation.
        self._lead_reserve_ns = max(self._lead_reserve_ns, high)
        if self.offset_bounds_ns:
            low = max(low, self.offset_bounds_ns[0])
            high = min(high, self.offset_bounds_ns[1])
        self.offset_bounds_ns = low, high
        self._last = probe
        return True

    def oldest_ns(self, wall_ns, steady_ns):
        if not self._advance(wall_ns, steady_ns) or not self._last:
            return None
        return self._last[5]

    def restrict_robot(self, observation, wall_ns, steady_ns):
        """Charge the largest observed upper offset once, after SensorWindow.

        Applies only to robot-sourced evidence. Independent clock sync and
        the ordinary restriction for probe age are still required.
        """
        stamp = _ns(observation.stamp)
        charged = stamp - self._lead_reserve_ns
        if (self.oldest_ns(wall_ns, steady_ns) is None or stamp > steady_ns
                or charged <= 0 or steady_ns - charged >= DEADLINE_NS):
            charged = None
        return _restrict(observation, charged, steady_ns, 'clock_ok')

    def restrict(self, observation, wall_ns, steady_ns):
        """The caller's independent clock_ok must also be true."""
        return _restrict(observation, self.oldest_ns(wall_ns, steady_ns), steady_ns, 'clock_ok')
