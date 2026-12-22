"""One bounded Nav2 goal in Gazebo. No ROS, serial port or hardware mode."""
from math import hypot, isfinite


ZERO = (0., 0.)
# The packaged model publishes odometry at 30 Hz and laser scans at 5 Hz.
MAX_AGE = {'odom': .18, 'imu': .25, 'scan': .50}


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

    def __init__(self):
        self.samples = {}
        self.stopped = 0
        self.started = self.last_clock = self.last_command = None
        self.duplicates = 0
        self.reason = None

    def stop(self, reason):
        self.reason = self.reason or reason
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
                self.stop(topic)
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

    def check(self, wall, sim):
        if self.reason or not self.started:
            return False
        if not (wall >= self.last_clock[0] and sim >= self.last_clock[1]):
            self.stop('clock')
        self.last_clock = wall, sim
        missing = self.missing(wall, sim)
        if missing:
            self.stop(missing)
        if wall - self.started[0] >= 25 or sim - self.started[1] >= 25:
            self.stop('goal timeout')
        if self.last_command:
            deadline, stamp = self.last_command
            if wall >= deadline or sim >= stamp + .2:
                self.stop('command')
        elif wall - self.started[0] >= 5:
            self.stop('no command')
        return not self.reason

    def command(self, wall, sim, stamp, pair):
        """None discards a repeated smoother tick without extending either deadline."""
        if not self.check(wall, sim):
            return ZERO
        if pair == ZERO:
            return self.stop('zero') if self.last_command else ZERO
        if not within_limits(pair):
            return self.stop('limit')
        if (not (-.01 <= sim - stamp < .15 and stamp >= self.started[1] and stamp > 0)
                or (self.last_command and stamp < self.last_command[1])):
            return self.stop('stamp')
        if self.last_command and stamp == self.last_command[1]:
            # A second smoother tick may carry the same controller header.
            # Never forward its velocity or use its arrival to keep driving.
            self.duplicates += 1
            return None
        self.last_command = wall + .2 - max(0., sim - stamp), stamp
        return pair
