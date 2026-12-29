"""One bounded Nav2 goal in Gazebo. No ROS, serial port or hardware mode."""
from math import hypot, isfinite


ZERO = (0., 0.)
# Our public world uses 50 Hz odometry and the classroom 100 Hz. Scans are 5 Hz.
MAX_AGE = {'odom': .18, 'imu': .25, 'scan': .50}
COMMAND_LEASE = .2
FIRST_COMMAND_TIMEOUT = 5.
GOAL_TIMEOUT = 25.


def milliseconds(delta):
    value = delta * 1000
    return round(value, 3) if isfinite(value) else None


def within_limits(pair):
    v, w = pair
    return 0 <= v <= .20 and abs(w) <= .80


class World:
    """Independent simulator pose evidence, including movement before a cut."""

    def __init__(self):
        self.rows = []

    def record(self, wall, stamp, x, y, speed, angular):
        row = (wall, stamp, x, y, speed, angular)
        if (not all(map(isfinite, row)) or stamp <= 0
                or self.rows and (wall < self.rows[-1][0] or stamp <= self.rows[-1][1])):
            raise ValueError('invalid simulator observation')
        self.rows.append(row)

    def moved(self, start, end):
        path = [r for r in self.rows if start <= r[0] <= end]
        return (len(path) > 1 and max(r[4] for r in path) > .01 and
                hypot(path[-1][2]-path[0][2], path[-1][3]-path[0][3]) > .02)

    def settled(self, since, wall, sim):
        last = self.rows[-6:]
        return (len(last) == 6 and last[0][0] >= since
                and 0 <= wall-last[-1][0] < .18 and -.04 <= sim-last[-1][1] < .18
                and all(row[4] < .002 and row[5] < .002 for row in last))


class Session:
    """Use elapsed seconds on BOTH clocks. A fault permanently ends this trial."""

    goal_timeout = GOAL_TIMEOUT

    def __init__(self):
        self.samples = {}
        self.stopped = 0
        self.started = self.last_clock = self.last_command = None
        self.duplicates = self.duplicates_at_accept = 0
        self.accepted_at = None
        self.reason = None
        self.timing = {}
        self.clock_observed = None
        self.clock_dds = {}
        self.clock_spins = 0

    def stop(self, reason, **details):
        if not self.reason:
            self.reason = reason
            self.timing.update(details)
        return ZERO

    def sample(self, topic, wall, stamp, *, stopped=False):
        limit = MAX_AGE[topic]
        previous = self.samples.get(topic)
        gap = previous and (wall - previous[0] >= limit or stamp - previous[1] >= limit
                            or wall < previous[0] or stamp <= previous[1])
        if gap or not (isfinite(wall) and isfinite(stamp) and stamp > 0):
            self.stopped = 0
            self.samples.pop(topic, None)
            if self.started:
                self.stop(topic, phase='sample',
                          wall_gap_ms=milliseconds(wall - previous[0]) if previous else None,
                          stamp_gap_ms=milliseconds(stamp - previous[1]) if previous else None)
            return
        self.samples[topic] = wall, stamp
        if topic == 'odom':
            self.stopped = min(4, self.stopped + 1) if stopped else 0

    def missing(self, wall, sim):
        for topic, age in MAX_AGE.items():
            pair = self.samples.get(topic)
            # Individual DDS streams may lead the latest /clock by one update.
            if not pair or not (0 <= wall-pair[0] < age and -.04 <= sim-pair[1] < age):
                return topic
        return None

    def begin(self, wall, sim):
        if (self.reason or self.started or self.stopped != 4 or not sim > 0
                or self.missing(wall, sim)):
            return False
        self.started = self.last_clock = wall, sim
        return True

    def wait_budget(self, wall, sim):
        """Cap the idle wait only. A running callback may take longer."""
        if not self.started or self.reason:
            return .01
        remaining = [.01, self.started[0] + self.goal_timeout - wall, self.started[1] + self.goal_timeout - sim]
        for topic, age in MAX_AGE.items():
            if topic not in self.samples:
                return 0.
            received, stamp = self.samples[topic]
            remaining.extend((received + age - wall, stamp + age - sim))
        if self.last_command:
            deadline, stamp = self.last_command
            remaining.extend((deadline - wall, stamp + COMMAND_LEASE - sim))
        else:
            remaining.append(self.started[0] + FIRST_COMMAND_TIMEOUT - wall)
        return max(0., min(remaining))

    def check(self, wall, sim, *, phase='poll'):
        if self.reason or not self.started:
            return False
        if not (wall >= self.last_clock[0] and sim >= self.last_clock[1]):
            self.stop('clock', phase=phase)
        self.last_clock = wall, sim
        missing = self.missing(wall, sim)
        if missing:
            pair = self.samples.get(missing)
            self.stop(missing, phase=phase,
                      sample_wall_ms=milliseconds(wall - pair[0]) if pair else None,
                      sample_sim_ms=milliseconds(sim - pair[1]) if pair else None)
        if wall - self.started[0] >= self.goal_timeout or sim - self.started[1] >= self.goal_timeout:
            self.stop('goal timeout', phase=phase)
        if self.last_command:
            deadline, stamp = self.last_command
            if wall >= deadline or sim >= stamp + COMMAND_LEASE:
                self.stop('command', phase=phase, expired_wall=wall >= deadline,
                          expired_sim=sim >= stamp + COMMAND_LEASE,
                          wall_over_ms=milliseconds(wall - deadline),
                          sim_over_ms=milliseconds(sim - (stamp + COMMAND_LEASE)),
                          effective_wall_budget_ms=milliseconds(deadline - self.accepted_at),
                          since_valid_wall_ms=milliseconds(wall - self.accepted_at),
                          duplicates_since_valid=self.duplicates - self.duplicates_at_accept)
        elif wall - self.started[0] >= FIRST_COMMAND_TIMEOUT:
            self.stop('no command', phase=phase)
        return not self.reason

    def command(self, wall, sim, stamp, pair, *, entered=None):
        """None discards a repeated smoother tick without extending either deadline."""
        if not self.check(wall, sim, phase='incoming'):
            return ZERO
        if pair == ZERO:
            return self.stop('zero') if self.last_command else ZERO
        if not within_limits(pair):
            return self.stop('limit')
        # /clock and header stamps are integer ROS nanoseconds. At 100 Hz
        # subtracting two floats can make exactly one tick exceed 10 ms.
        if not isfinite(stamp) or not 0 < stamp <= sim + 1.:
            return self.stop('stamp')
        age_ns = round(sim * 1e9) - round(stamp * 1e9)
        if (not -10_000_000 <= age_ns < 150_000_000 or stamp < self.started[1]
                or (self.last_command and stamp < self.last_command[1])):
            return self.stop('stamp', age_ns=age_ns, before_start=stamp < self.started[1])
        if self.last_command and stamp == self.last_command[1]:
            # A second smoother tick may carry the same controller header.
            # Never forward its velocity or use its arrival to keep driving.
            self.duplicates += 1
            return None
        # /clock callbacks cannot run during a synchronous graph lookup. Keep
        # the earlier of the entry and admission deadlines. Subtracting both
        # delays would double count them when simulated time also advanced.
        deadline = wall + COMMAND_LEASE - max(0., sim - stamp)
        if entered is not None:
            received, clock = entered
            if not (self.started[0] <= received <= wall and self.started[1] <= clock <= sim):
                return self.stop('clock', phase='incoming')
            deadline = min(deadline, received + COMMAND_LEASE - max(0., clock - stamp))
            if wall >= deadline:
                return self.stop('command', phase='incoming', expired_wall=True, expired_sim=False,
                                 wall_over_ms=milliseconds(wall - deadline),
                                 sim_over_ms=milliseconds(sim - (stamp + COMMAND_LEASE)))
        self.accepted_at = wall
        self.duplicates_at_accept = self.duplicates
        self.last_command = deadline, stamp
        return pair

    def _peak(self, key, seconds):
        if isfinite(seconds) and seconds >= 0:
            self.timing[key] = max(self.timing.get(key, 0.), milliseconds(seconds))

    def observe_command(self, wall, epoch_ns, sim, stamp, info):
        """Diagnostics only. DDS timestamps must never affect the lease."""
        if not self.started or self.reason:
            return

        self._observe_dds(epoch_ns, info, '')
        if self.last_command and stamp > self.last_command[1]:
            self._peak('max_update_gap_ms', wall - self.accepted_at)
            self._peak('max_sim_age_ms', sim - stamp)

    def observe_sensor(self, topic, epoch_ns, info, checked_after):
        """Keep bridge DDS timing separate from the graph and validation work."""
        if not self.started or self.reason:
            return

        self._peak(topic + '_max_validation_ms', checked_after)
        self._observe_dds(epoch_ns, info, topic + '_')

    def _observe_dds(self, epoch_ns, info, prefix):
        window = self.clock_dds.setdefault(prefix.rstrip('_') or 'command', {})
        window['callbacks'] = window.get('callbacks', 0) + 1

        def elapsed(stage, ns):
            if ns < 0:
                return
            self._peak(prefix + 'max_' + stage, ns * 1e-9)
            window[stage] = max(window.get(stage, 0.), milliseconds(ns * 1e-9))

        # MessageInfo can be a mapping or an object depending on the binding.
        if isinstance(info, dict):
            received = info.get('received_timestamp', 0)
            source = info.get('source_timestamp', 0)
        else:
            received = getattr(info, 'received_timestamp', 0)
            source = getattr(info, 'source_timestamp', 0)
        if type(received) is int and 0 < received < 2**64:
            elapsed('receive_to_callback_ms', epoch_ns - received)
            if type(source) is int and 0 < source < 2**64:
                elapsed('source_to_receive_ms', received - source)


class CircuitSession(Session):
    # Bounded separately from the short public SIM probe. No hardware interface.
    goal_timeout = 75.

    def host_stall(self):
        """A wall deadline was missed while the corresponding SIM input was young."""
        t = self.timing
        if self.reason == 'command':
            return t.get('expired_wall') is True and t.get('sim_over_ms', 0) <= -50
        if self.reason not in MAX_AGE:
            return False
        wall = t.get('sample_wall_ms', t.get('wall_gap_ms'))
        sim = t.get('sample_sim_ms', t.get('stamp_gap_ms'))
        limit = MAX_AGE[self.reason]*1000
        if 'stamp_gap_ms' in t and sim == 0:
            return False  # A duplicate stamp is not proof of a host stall.
        return (wall is not None and sim is not None and wall >= limit
                and 0 <= sim <= limit-50)
