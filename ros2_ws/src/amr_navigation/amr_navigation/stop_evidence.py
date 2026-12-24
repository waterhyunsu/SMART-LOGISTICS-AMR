"""D's post-terminal stop evidence for one Nav2 goal. Pure logic, no ROS imports.

A's FieldNavigation asks D for ``no_active_goal`` and ``no_pending_dispatch``.
Silence on a topic never proves either. This module keeps the explicit record:

* child action goals (FollowPath, behaviors, docking) seen per parent goal,
* upstream commands on ``/cmd_vel_nav`` from controller, behavior and docking,
* downstream commands after ``velocity_smoother`` (and ``collision_monitor``).

Jazzy's velocity_smoother in OPEN_LOOP ramps from its own last output toward
the new target through ``max_decel``. With ``stamp_smoothed_velocity_with_
smoothing_time=false`` every ramp tick reuses the header stamp of the last
input. A cancel therefore produces a short, decreasing, same-stamp tail of
non-zero outputs. This class classifies that tail separately from a genuinely
new command. This observer does not forward, filter or block any commands.
"""
from dataclasses import dataclass, field
import math

# action_msgs/GoalStatus
TERMINAL = frozenset({4, 5, 6})  # SUCCEEDED, CANCELED, ABORTED
EPS = 1e-9


def expected_tail_ticks(v, w, decel_lin, decel_ang, frequency):
    """Non-zero smoother outputs before reaching exactly zero from (v, w)."""
    if not all(math.isfinite(x) and x > 0 for x in (decel_lin, decel_ang, frequency)):
        raise ValueError('positive limits required')
    ticks = 0
    for value, decel in ((abs(v), decel_lin), (abs(w), decel_ang)):
        step = decel / frequency
        # Drop the floating error of exact multiples before taking the ceiling.
        ticks = max(ticks, max(0, math.ceil(round(value / step, 9)) - 1))
    return ticks


def _valid_gid(gid):
    return isinstance(gid, bytes) and len(gid) in (16, 24) and any(gid)


def _valid_goal(goal):
    return isinstance(goal, bytes) and len(goal) == 16 and any(goal)


class ChildGoals:
    """Every child action goal must be terminal and none may start after the parent ends."""

    def __init__(self, actions):
        self._pinned = {name: None for name in actions}
        self.states = {}
        self.observed_active = set()
        self.terminal_at = None
        self.violations = []

    def record(self, action, publisher_gid, goals):
        """goals: iterable of (16-byte goal id, status). One status array message."""
        if action not in self._pinned:
            self.violations.append(f'unknown action {action}')
            return
        if not _valid_gid(publisher_gid):
            self.violations.append(f'invalid status publisher on {action}')
            return
        if self._pinned[action] is None:
            self._pinned[action] = publisher_gid
        elif self._pinned[action] != publisher_gid:
            self.violations.append(f'status publisher changed on {action}')
            return
        for goal, status in goals:
            if not _valid_goal(goal) or type(status) is not int or status not in range(1, 7):
                self.violations.append(f'invalid goal on {action}')
                continue
            key = (action, goal)
            previous = self.states.get(key)
            if self.terminal_at is None and status not in TERMINAL:
                self.observed_active.add(action)
            if previous is None and self.terminal_at is not None and status not in TERMINAL:
                self.violations.append(f'child goal started after terminal on {action}')
            if previous in TERMINAL and status != previous:
                self.violations.append(f'terminal child goal changed on {action}')
            self.states[key] = status

    def parent_terminal(self, received):
        if self.terminal_at is None:
            self.terminal_at = received

    def active(self):
        return sorted(k for k, s in self.states.items() if s not in TERMINAL)


@dataclass
class _Last:
    stamp: int
    v: float
    w: float
    received: float


@dataclass
class CommandTail:
    """Classify commands seen after the parent terminal result.

    Upstream (controller/behavior/docking) may send only zeros after terminal.
    Downstream may send a decreasing same-stamp ramp toward zero, then must
    stay at zero. A stamp newer than every upstream stamp is a new command.
    """
    decel_lin: float
    decel_ang: float
    frequency: float
    slack: float = .25
    diagnostic_only: bool = False
    terminal_at: float | None = None
    upstream_stamps: set = field(default_factory=set)
    _last_upstream_stamp: int = 0
    violations: list = field(default_factory=list)
    tail: int = 0
    done_at: float | None = None
    last_nonzero_at: float | None = None
    _down: _Last | None = None
    _tail_start: _Last | None = None
    _last_received: float | None = None
    _ramp_stamp: int | None = None

    def __post_init__(self):
        expected_tail_ticks(0., 0., self.decel_lin, self.decel_ang, self.frequency)
        if not math.isfinite(self.slack) or self.slack < 0:
            raise ValueError('non-negative timing slack required')

    def _observe_time(self, received):
        if (not self._finite(received) or
                (self._last_received is not None and received < self._last_received)):
            self.violations.append('invalid or regressing receipt time')
            return False
        self._last_received = received
        return True

    def _finite(self, *values):
        return all(type(x) in (int, float) and math.isfinite(x) for x in values)

    def upstream(self, stamp_ns, v, w, received):
        if type(stamp_ns) is not int or stamp_ns <= 0 or not self._finite(v, w, received):
            self.violations.append('invalid upstream command')
            return
        if not self._observe_time(received):
            return
        if stamp_ns < self._last_upstream_stamp:
            self.violations.append('upstream stamp regressed')
            return
        self._last_upstream_stamp = stamp_ns
        self.upstream_stamps.add(stamp_ns)
        if self.terminal_at is not None and received >= self.terminal_at and (v or w):
            self.violations.append('upstream non-zero after terminal')
            self.last_nonzero_at = received

    def parent_terminal(self, received):
        if self.terminal_at is None and self._observe_time(received):
            self.terminal_at = received
            self._tail_start = self._down
            if self._down is None or (not self.diagnostic_only and
                                      self._down.stamp not in self.upstream_stamps):
                self.violations.append('missing pre-terminal command evidence')

    def downstream(self, stamp_ns, v, w, received):
        if type(stamp_ns) is not int or stamp_ns <= 0 or not self._finite(v, w, received):
            self.violations.append('invalid downstream command')
            return
        if not self._observe_time(received):
            return
        if self._down is not None and stamp_ns < self._down.stamp:
            self.violations.append('downstream stamp regressed')
            return
        current = _Last(stamp_ns, float(v), float(w), received)
        if self.terminal_at is None:
            self._down = current
            return
        previous = self._down
        self._down = current
        start = self._tail_start
        if start is None:
            return
        limit = expected_tail_ticks(start.v, start.w, self.decel_lin, self.decel_ang,
                                    self.frequency)
        # One in-flight command plus the ticks through the first exact zero.
        if self.done_at is None and received - self.terminal_at > (
                self.slack + (limit + 2) / self.frequency):
            self.violations.append('tail exceeded time limit')
        if v == 0 and w == 0:
            if self.done_at is None:
                self.done_at = received
            return
        self.last_nonzero_at = received
        if self.done_at is not None:
            self.violations.append('non-zero after the tail reached zero')
            return
        if not self.diagnostic_only and stamp_ns not in self.upstream_stamps:
            self.violations.append('downstream stamp newer than any upstream command')
            return
        reduced = False
        for now, old in ((v, previous.v), (w, previous.w)):
            if abs(now) > abs(old) + EPS:
                self.violations.append('tail magnitude increased')
                return
            if now and old and (now > 0) != (old > 0):
                self.violations.append('tail changed direction')
                return
            reduced |= abs(now) + EPS < abs(old)
        if not reduced and self.tail:
            self.violations.append('tail did not decay')
            return
        if reduced and self._ramp_stamp is None:
            self._ramp_stamp = stamp_ns
        if self._ramp_stamp is not None and stamp_ns != self._ramp_stamp:
            self.violations.append('stamp changed during ramp')
            return
        self.tail += 1
        if self.tail > limit + 1:
            self.violations.append('tail longer than the deceleration limits allow')

    def settled(self, now, quiet):
        """Exactly zero reached, no violation and no non-zero for ``quiet`` seconds."""
        return (not self.diagnostic_only and self.terminal_at is not None
                and self.done_at is not None and not self.violations
                and self._finite(now, quiet) and quiet >= 0 and now >= self._last_received
                and (self.last_nonzero_at is None or now - self.last_nonzero_at >= quiet)
                and now - self.done_at >= quiet)


class StopEvidence:
    """Bundle child goals and command tails for one bound parent goal."""

    CHILD_ACTIONS = ('follow_path', 'spin', 'backup', 'drive_on_heading',
                     'assisted_teleop', 'wait', 'dock_robot', 'undock_robot')

    def __init__(self, goal_id, *, decel_lin, decel_ang, frequency, downstream=('smoothed',),
                 actions=CHILD_ACTIONS):
        if (not isinstance(goal_id, str) or len(goal_id) != 32
                or not _valid_goal(bytes.fromhex(goal_id))):
            raise ValueError('nonzero 32-digit hex goal id required')
        if (not downstream or len(set(downstream)) != len(downstream)
                or set(downstream) & {'upstream', 'parent'}):
            raise ValueError('distinct downstream topics required')
        self.publishers = {}
        self.publisher_errors = set()
        self.goal_id = goal_id
        self.children = ChildGoals(actions)
        self.tails = {name: CommandTail(decel_lin, decel_ang, frequency) for name in downstream}
        self.period = 1. / frequency
        self.terminal_at = None

    def _publisher(self, topic, gid):
        if not _valid_gid(gid) or self.publishers.setdefault(topic, gid) != gid:
            self.publisher_errors.add(f'invalid or changed publisher on {topic}')
            return False
        return True

    def upstream(self, stamp_ns, v, w, received, *, publisher_gid=None):
        if self._publisher('upstream', publisher_gid):
            for tail in self.tails.values():
                tail.upstream(stamp_ns, v, w, received)

    def downstream(self, name, stamp_ns, v, w, received, *, publisher_gid=None):
        if name not in self.tails:
            raise KeyError(name)
        if self._publisher(name, publisher_gid):
            self.tails[name].downstream(stamp_ns, v, w, received)

    def parent_terminal(self, received, *, publisher_gid=None):
        if self._publisher('parent', publisher_gid) and self.terminal_at is None:
            self.terminal_at = received
            self.children.parent_terminal(received)
            for tail in self.tails.values():
                tail.parent_terminal(received)

    def report(self, now, *, local_queue_empty):
        """Values for A's Observation. False unless every part is positively shown."""
        reasons = list(self.children.violations) + sorted(self.publisher_errors)
        # A latched array of old terminal goals is not a live FollowPath observation.
        if 'follow_path' not in self.children.observed_active:
            reasons.append('no active FollowPath observed before terminal')
        for name, tail in self.tails.items():
            reasons.extend(f'{name}: {v}' for v in tail.violations)
        if self.terminal_at is None:
            reasons.append('parent goal not terminal')
        active = self.children.active()
        if active:
            reasons.append(f'{len(active)} child goal(s) active')
        quiet = 2 * self.period
        unsettled = [n for n, t in self.tails.items() if not t.settled(now, quiet)]
        if unsettled:
            reasons.append('command tail not settled: ' + ', '.join(unsettled))
        if local_queue_empty is not True:
            reasons.append('local dispatch queue not empty')
        no_active = (self.terminal_at is not None and not active and not self.children.violations
                     and 'follow_path' in self.children.observed_active
                     and not self.publisher_errors
                     and not any(t.violations for t in self.tails.values()))
        no_pending = no_active and not unsettled and local_queue_empty is True
        return dict(goal_id=self.goal_id, no_active_goal=no_active,
                    no_pending_dispatch=no_pending,
                    tail_counts={n: t.tail for n, t in self.tails.items()}, reasons=reasons)


def classify_rows(rows, *, decel_lin, decel_ang, frequency, window=1.0):
    """Offline check of a recorded run, one result per terminal goal.

    Input order is receipt order. Without upstream, only the shape of an
    in-flight tick and a same-stamp ramp can be described. Never invent
    publisher identities, upstream messages or time after the last sample.
    Even a settled command trace is not child-action or physical stop proof.
    """
    if not math.isfinite(window) or window <= 0:
        raise ValueError('positive window required')
    rows = list(rows)
    times = [float(r['received']) for r in rows]
    if not all(map(math.isfinite, times)) or any(a > b for a, b in zip(times, times[1:])):
        raise ValueError('invalid or regressing receipt time')
    names = sorted({r['topic'] for r in rows} - {'upstream', 'terminal'}) or ['checked']
    ends = [i for i, r in enumerate(rows) if r['topic'] == 'terminal']
    results, begin = [], 0
    for leg, end in enumerate(ends):
        nxt = ends[leg + 1] if leg + 1 < len(ends) else len(rows)
        observed = any(r['topic'] == 'upstream' for r in rows[begin:end])
        tails = {n: CommandTail(decel_lin, decel_ang, frequency, diagnostic_only=not observed)
                 for n in names}
        late = 0
        publishers = {}
        missing = changed = False
        start, begin = begin, nxt
        for i in range(start, nxt):
            row, received = rows[i], times[i]
            topic = row['topic']
            if i == end:
                for tail in tails.values():
                    tail.parent_terminal(received)
                continue
            stamp, v, w = int(row['stamp_ns']), float(row['v']), float(row['w'])
            if i > end and received - times[end] > window:
                if v or w:
                    late += 1
                    if nxt < len(rows):
                        begin = i
                        break  # first non-zero candidate for the next leg
                continue
            try:
                gid = bytes.fromhex(row.get('publisher', ''))
            except (ValueError, TypeError):
                gid = b''
            if not _valid_gid(gid):
                missing = True
            else:
                changed |= publishers.setdefault(topic, gid) != gid
            if topic == 'upstream':
                for tail in tails.values():
                    tail.upstream(stamp, v, w, received)
            else:
                tails[topic].downstream(stamp, v, w, received)
        # A later leg's first command can be ambiguous. Keep the count and
        # withhold a positive when the leg boundary cannot be demonstrated.
        status = rows[end].get('status', '')
        trusted = str(status) in ('4', '5', '6') and not (missing or changed or late)
        results.append(dict(leg=leg + 1, status=status, tails={
            n: dict(tail_nonzero=t.tail, reached_zero=t.done_at is not None,
                    settled=trusted and t._down is not None and
                    t.settled(t._down.received, 2. / frequency), violations=t.violations)
            for n, t in tails.items()}, late_after_window=late,
            upstream_observed=observed, publisher_missing=missing,
            publishers=len(publishers), publisher_changed=changed))
    return results


def main():
    import argparse
    import csv
    import json
    parser = argparse.ArgumentParser(description='Classify post-terminal commands in a CSV log.')
    parser.add_argument('csv', help='columns: topic,received,stamp_ns,v,w,status,publisher')
    parser.add_argument('--decel-lin', type=float, required=True)
    parser.add_argument('--decel-ang', type=float, required=True)
    parser.add_argument('--frequency', type=float, required=True)
    parser.add_argument('--window', type=float, default=1.0)
    args = parser.parse_args()
    with open(args.csv, newline='') as source:
        rows = list(csv.DictReader(source))
    print(json.dumps(classify_rows(rows, decel_lin=args.decel_lin, decel_ang=args.decel_ang,
                                   frequency=args.frequency, window=args.window),
                     ensure_ascii=False, indent=1))


if __name__ == '__main__':
    main()
