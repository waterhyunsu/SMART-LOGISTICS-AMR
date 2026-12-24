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
new command. Neither is ever forwarded to the wheels after the terminal result.
"""
from dataclasses import dataclass, field
import math

# action_msgs/GoalStatus
TERMINAL = frozenset({4, 5, 6})  # SUCCEEDED, CANCELED, ABORTED
EPS = 1e-9


def expected_tail_ticks(v, w, decel_lin, decel_ang, frequency):
    """Non-zero smoother outputs before reaching exactly zero from (v, w)."""
    if decel_lin <= 0 or decel_ang <= 0 or frequency <= 0:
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
            if not _valid_goal(goal) or type(status) is not int:
                self.violations.append(f'invalid goal on {action}')
                continue
            key = (action, goal)
            previous = self.states.get(key)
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
    terminal_at: float | None = None
    upstream_stamps: set = field(default_factory=set)
    newest_upstream: int = 0
    violations: list = field(default_factory=list)
    tail: int = 0
    done_at: float | None = None
    last_nonzero_at: float | None = None
    _down: _Last | None = None
    _tail_start: _Last | None = None
    _ever_nonzero: bool = False

    def _finite(self, *values):
        return all(isinstance(x, (int, float)) and math.isfinite(x) for x in values)

    def upstream(self, stamp_ns, v, w, received):
        if type(stamp_ns) is not int or stamp_ns <= 0 or not self._finite(v, w, received):
            self.violations.append('invalid upstream command')
            return
        self.upstream_stamps.add(stamp_ns)
        self.newest_upstream = max(self.newest_upstream, stamp_ns)
        if self.terminal_at is not None and received >= self.terminal_at and (v or w):
            self.violations.append('upstream non-zero after terminal')
            self.last_nonzero_at = received

    def parent_terminal(self, received):
        if self.terminal_at is None:
            self.terminal_at = received
            self._tail_start = self._down

    def downstream(self, stamp_ns, v, w, received):
        if type(stamp_ns) is not int or stamp_ns <= 0 or not self._finite(v, w, received):
            self.violations.append('invalid downstream command')
            return
        current = _Last(stamp_ns, float(v), float(w), received)
        before = self.terminal_at is None or received < self.terminal_at
        if before:
            self._down = current
            return
        previous = self._down
        self._down = current
        if v == 0 and w == 0:
            if self.done_at is None:
                self.done_at = received
            return
        self.last_nonzero_at = received
        if self.done_at is not None:
            self.violations.append('non-zero after the tail reached zero')
            return
        if stamp_ns > self.newest_upstream or stamp_ns not in self.upstream_stamps:
            self.violations.append('downstream stamp newer than any upstream command')
            return
        if previous is not None:
            for now, old in ((v, previous.v), (w, previous.w)):
                if abs(now) > abs(old) + EPS:
                    self.violations.append('tail magnitude increased')
                    return
                if now and old and (now > 0) != (old > 0):
                    self.violations.append('tail changed direction')
                    return
        self.tail += 1
        start = self._tail_start or previous or current
        limit = expected_tail_ticks(start.v, start.w, self.decel_lin, self.decel_ang,
                                    self.frequency)
        if self.tail > limit + 1:
            self.violations.append('tail longer than the deceleration limits allow')

    def settled(self, now, quiet):
        """Exactly zero reached, no violation and no non-zero for ``quiet`` seconds."""
        return (self.terminal_at is not None and self.done_at is not None and not self.violations
                and (self.last_nonzero_at is None or now - self.last_nonzero_at >= quiet)
                and now - self.done_at >= quiet)


class StopEvidence:
    """Bundle child goals and command tails for one bound parent goal."""

    CHILD_ACTIONS = ('follow_path', 'spin', 'backup', 'drive_on_heading',
                     'assisted_teleop', 'wait', 'dock_robot', 'undock_robot')

    def __init__(self, goal_id, *, decel_lin, decel_ang, frequency, downstream=('smoothed',),
                 actions=CHILD_ACTIONS):
        if not isinstance(goal_id, str) or len(goal_id) != 32:
            raise ValueError('32-digit hex goal id required')
        self.goal_id = goal_id
        self.children = ChildGoals(actions)
        self.tails = {name: CommandTail(decel_lin, decel_ang, frequency) for name in downstream}
        self.period = 1. / frequency
        self.terminal_at = None

    def upstream(self, stamp_ns, v, w, received):
        for tail in self.tails.values():
            tail.upstream(stamp_ns, v, w, received)

    def downstream(self, name, stamp_ns, v, w, received):
        if name not in self.tails:
            raise KeyError(name)
        self.tails[name].downstream(stamp_ns, v, w, received)

    def parent_terminal(self, received):
        if self.terminal_at is None:
            self.terminal_at = received
            self.children.parent_terminal(received)
            for tail in self.tails.values():
                tail.parent_terminal(received)

    def report(self, now, *, local_queue_empty):
        """Values for A's Observation. False unless every part is positively shown."""
        reasons = list(self.children.violations)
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
        no_active = self.terminal_at is not None and not active and not self.children.violations
        no_pending = (no_active and not unsettled and local_queue_empty is True
                      and not any(t.violations for t in self.tails.values()))
        return dict(goal_id=self.goal_id, no_active_goal=no_active,
                    no_pending_dispatch=no_pending,
                    tail_counts={n: t.tail for n, t in self.tails.items()}, reasons=reasons)


def classify_rows(rows, *, decel_lin, decel_ang, frequency, window=1.0):
    """Offline check of a recorded run, one result per terminal goal.

    rows: dicts with topic, received, stamp_ns, v, w. topic is 'upstream'
    (/cmd_vel_nav), 'terminal' (parent result) or a downstream name such as
    'checked'. Without upstream rows, downstream stamps seen before the
    terminal plus at most one new stamp after it (the controller's zero on
    cancel) stand in for upstream. Commands within ``window`` seconds after a
    terminal belong to its tail; later non-zero rows before the next leg's
    first command are reported as ``late_after_window``.
    """
    rows = sorted(rows, key=lambda r: float(r['received']))
    names = sorted({r['topic'] for r in rows} - {'upstream', 'terminal'}) or ['checked']
    infer = not any(r['topic'] == 'upstream' for r in rows)
    ends = [i for i, r in enumerate(rows) if r['topic'] == 'terminal']
    results, begin = [], 0
    for leg, end in enumerate(ends):
        t_end = float(rows[end]['received'])
        nxt = ends[leg + 1] if leg + 1 < len(ends) else len(rows)
        tails = {n: CommandTail(decel_lin, decel_ang, frequency) for n in names}
        late = 0
        publishers = set()
        for i in range(begin, nxt):
            row = rows[i]
            received = float(row['received'])
            if row['topic'] == 'terminal':
                if i == end:
                    for tail in tails.values():
                        tail.parent_terminal(received)
                continue
            stamp, v, w = int(row['stamp_ns']), float(row['v']), float(row['w'])
            if row['topic'] != 'upstream' and row.get('publisher'):
                publishers.add((row['topic'], row['publisher']))
            if i > end and received - t_end > window:
                if v or w:
                    late += 1
                    if leg + 1 < len(ends):
                        break  # the next leg has started
                continue
            for name, tail in tails.items():
                if row['topic'] == 'upstream':
                    tail.upstream(stamp, v, w, received)
                elif row['topic'] == name:
                    if infer and i < end:
                        tail.upstream(stamp, v, w, received)
                    elif infer and stamp not in tail.upstream_stamps:
                        # Without /cmd_vel_nav, a new stamp after the terminal is either
                        # an in-flight last command or the controller's zero starting
                        # the ramp. Accept it only when no axis grows; growth stays a
                        # violation (a genuinely new command).
                        prev = tail._down
                        if prev is None or all(abs(a) <= abs(b) + EPS
                                               for a, b in ((v, prev.v), (w, prev.w))):
                            tail.upstream(stamp, 0., 0., t_end - 1e-9)
                    tail.downstream(stamp, v, w, received)
        last = t_end + window
        results.append(dict(leg=leg + 1, status=rows[end].get('status', ''), tails={
            n: dict(tail_nonzero=t.tail, reached_zero=t.done_at is not None,
                    settled=t.settled(last, 2. / frequency), violations=t.violations)
            for n, t in tails.items()}, late_after_window=late,
            publishers=len(publishers),
            publisher_changed=len({p for p in publishers}) > len({t for t, _ in publishers})))
        begin = end + 1
    return results


def main():
    import argparse
    import csv
    import json
    parser = argparse.ArgumentParser(description='Classify post-terminal commands in a CSV log.')
    parser.add_argument('csv', help='columns: topic,received,stamp_ns,v,w')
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
