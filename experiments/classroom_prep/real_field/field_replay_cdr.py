"""Offline diagnostics for trusted, private stationary JSONL captures. No ROS graph."""
import argparse
import base64
from collections import Counter
from dataclasses import dataclass
import gzip
import json
from pathlib import Path
from statistics import median

from experiments.imu_drift.yaw import stamp_ns

from . import clock_report
from .field_replay import DEADLINE_NS, PAIRED, REQUIRED, SensorWindow, _timestamp
from .field_sensors import NEAR, sensor_value


@dataclass(frozen=True)
class Event:
    topic: str
    stamp: int
    wall: int
    steady: int
    near: int = 0
    problem: str | None = None


def _event(row, message):
    topic = row['topic']
    stamp = stamp_ns(message)
    wall, steady = row['pc_ns'], row['monotonic_ns']
    if not all(map(_timestamp, (stamp, wall, steady))):
        raise ValueError('invalid times')
    near, problem = 0, None
    try:
        value = sensor_value(topic, message)
        if topic == '/scan':
            near = value
        elif topic == '/joint_states' and any(message.velocity):
            problem = 'nonzero_stationary_wheels'
    except ValueError:
        problem = 'invalid_' + topic[1:].replace('/', '_')
        if topic == '/scan':
            # Keep even the nearest rays of an incomplete startup scan.
            near = sum(0 < r <= NEAR for r in message.ranges)
    return Event(topic, stamp, wall, steady, near, problem)


def read_capture(path):
    """Only deserialize locally collected, trusted ROS messages. Never publish."""
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import BatteryState, Imu, JointState, LaserScan

    types = {'/scan': LaserScan, '/battery_state': BatteryState, '/joint_states': JointState,
             '/moveit/imu_corrected': Imu, '/odom': Odometry}
    counts = Counter()
    events = []
    footer = None
    with gzip.open(path, 'rt', encoding='utf-8') as stream:
        for line in stream:
            row = json.loads(line)
            if not isinstance(row, dict) or footer is not None:
                raise ValueError('malformed or trailing record')
            if 'finish' in row:
                footer = row
                continue
            topic = row['topic']
            counts[topic] += 1
            if topic in types:
                data = base64.b64decode(row['cdr'], validate=True)
                events.append(_event(row, deserialize_message(data, types[topic])))
    if (not footer or footer['finish'] is not True or footer['counts'] != dict(counts)
            or footer['no_clock_or_cmd_publisher'] is not True
            or not REQUIRED.issubset(footer['constant_sources'])):
        raise ValueError('missing stationary capture evidence')
    return events


def owner_ticks(history, period_ms):
    """Replay PC callbacks as held samples at phases spaced 1 ms apart.

    FieldNavigation also checks the previous observation on the next tick.
    The additional 10 ms case tests each interval independently, not a
    request to keep driving after the first failure. No clock packets invented.
    """
    period, ms = period_ms * 1_000_000, 1_000_000
    samples = expired = delayed = with_delay = worst = 0
    for offset in range(0, period, ms):
        index = 0
        for tick in range(history[0][0] + offset, history[-1][0] - period + 1, period):
            while index + 1 < len(history) and history[index + 1][0] <= tick:
                index += 1
            age = tick + period - history[index][1]
            worst = max(worst, age)
            samples += 1
            expired += age >= DEADLINE_NS
            if tick + period + 10*ms <= history[-1][0]:
                with_delay += 1
                delayed += age + 10*ms >= DEADLINE_NS
    if samples:
        return {'intervals': samples, 'max_previous_ms': worst / ms,
                'expired': expired, 'delayed_intervals': with_delay, 'expired_with_10ms_delay': delayed}


def pair_schedule(events, completions):
    """Exact tuple arrivals. A periodic age check alone misses skipped frames."""
    if len(completions) < 2:
        return None
    first = {}
    for e in events:
        if e.topic in PAIRED:
            first.setdefault(e.stamp, e.steady)
    arrivals = [e.steady for e, _ in completions]
    spans = [e.steady - first[e.stamp] for e, _ in completions]
    gaps = [b - a for a, b in zip(arrivals, arrivals[1:])]
    # Compare a *single* delayed owner callback against both limits. This is
    # a sensitivity test, not board ACK evidence. Never interpolate frames.
    intervals = [(gap, when - source) for gap, when, (_, source)
                 in zip(gaps, arrivals[1:], completions) if source is not None]
    if min(gaps) <= 0 or not intervals:
        return None
    held = [age for _, age in intervals]

    def delay_case(ms):
        delay = ms * 1_000_000
        expired = [age + delay >= DEADLINE_NS for _, age in intervals]
        over_gap = [gap + delay >= 100_000_000 for gap, _ in intervals]
        return dict(previous_expired=sum(expired), gap_at_least_100ms=sum(over_gap),
                    either=sum(a or b for a, b in zip(expired, over_gap)))

    def phases(period):
        # One release per timer slot for *every* consecutive pair. Ignore
        # startup phase choice and begin at the first recorded completion.
        return sum(all((at - arrivals[0] + shift) // period == i for i, at in enumerate(arrivals))
                   for shift in range(0, period, 1_000_000))

    return dict(completed=len(arrivals), ready_hz=round(len(gaps)*1e9/sum(gaps), 3),
                median_staging_ms=median(spans)/1e6, max_staging_ms=max(spans)/1e6,
                last_topic=dict(Counter(e.topic for e, _ in completions)),
                overlaps=sum(span >= gap for span, gap in zip(spans[1:], gaps)),
                max_completion_gap_ms=max(gap for gap, _ in intervals)/1e6,
                compared_intervals=len(intervals),
                single_delay_ms={str(ms): delay_case(ms) for ms in (0, 5, 10, 25, 50)},
                max_previous_ms=max(held)/1e6, expired=sum(v >= DEADLINE_NS for v in held),
                clean_20hz_phases=phases(50_000_000), clean_40hz_phases=phases(25_000_000))


def held_sources(snapshots):
    """Attribute prior age at the next completion. A refresh cannot undo expiry."""
    if len(snapshots) < 2 or any(a[0] >= b[0] for a, b in zip(snapshots, snapshots[1:])):
        return None
    report = {}
    for topic in snapshots[0][1]:
        rows = [(when - prev[topic], cur[topic] > prev[topic])
                for (_, prev), (when, cur) in zip(snapshots, snapshots[1:])]
        cases = {}
        for ms in (0, 5, 10, 25, 50):
            hits = [advanced for age, advanced in rows if age + ms*1_000_000 >= DEADLINE_NS]
            cases[str(ms)] = dict(expired=len(hits), newer_reference=sum(hits))
        report[topic] = dict(max_previous_ms=max(age for age, _ in rows)/1e6,
                             single_delay_ms=cases)
    return report


def summarize(events):
    """Separate a strict complete run from a post-startup timing comparison."""
    streams = {t: [e for e in events if e.topic == t] for t in sorted(REQUIRED)}
    if not all(streams.values()):
        raise ValueError('missing inputs')
    common = set.intersection(*({e.stamp for e in streams[t]} for t in PAIRED))
    first = min(common, default=None)
    first_group = [e.steady for e in events if e.topic in PAIRED and e.stamp == first]
    start = min(first_group, default=None)
    synced = max(first_group, default=None)
    strict, comparison = SensorWindow(), SensorWindow()
    issues = Counter()
    stats = {}
    for topic, group in streams.items():
        ages = [e.wall - e.stamp for e in group]
        gaps = [b.steady - a.steady for a, b in zip(group, group[1:])]
        stats[topic] = {
            'samples': len(group),
            'future': sum(a < 0 for a in ages),
            'expired_at_receipt': sum(a >= DEADLINE_NS for a in ages),
            'max_age_ms': max(ages) / 1e6,
            'max_gap_ms': max(gaps) / 1e6 if gaps else None,
        }
    max_held = None
    history, completions, snapshots = [], [], []
    for e in events:
        args = e.topic, e.stamp, e.wall, e.steady
        if e.problem:
            issues[e.problem] += 1
        strict.observe(*args)
        if start is not None and e.steady >= start:
            # Measure the held age just BEFORE a refresh, not the new age.
            oldest = comparison.oldest_ns(e.wall, e.steady)
            if oldest is not None:
                max_held = max(max_held or 0, e.steady - oldest)
            comparison.observe(*args)
            refs = comparison.references_ns(e.wall, e.steady)
            refreshed = min(refs.values()) if refs else None
            if e.topic in PAIRED and comparison.matched_ns(e.stamp) is not None:
                completions.append((e, refreshed))
                if refreshed is not None:
                    snapshots.append((e.steady, refs))
            if refreshed is not None:
                history.append((e.steady, refreshed))
    near = sum(e.near for e in events)
    if strict.reason:
        issues[strict.reason] += 1
    if near:
        issues['near_scan'] = sum(e.near > 0 for e in events)
    if not common:
        issues['no_matched_feedback'] += 1
    return {
        'streams': stats,
        'matched_stamps': len(common),
        'near_returns': near,
        'first_tuple_ms': None if synced is None else (synced - events[0].steady) / 1e6,
        'strict_first_fault': strict.reason,
        'post_startup_first_fault': comparison.reason,
        'post_startup_max_held_ms': None if max_held is None else max_held / 1e6,
        'held_sources': held_sources(snapshots) if not comparison.reason else None,
        'pair_schedule': pair_schedule(events, completions) if not comparison.reason else None,
        'simulated_post_startup': {f'{hz}hz': owner_ticks(history, 1000 // hz) for hz in (20, 40)}
        if history and not comparison.reason else None,
        'issues': dict(issues),
        'unverified': ['publisher_gid', 'source_sequences', 'board_read_and_ack',
                       'concurrent_clock_probes', 'clearance', 'braking'],
        'motion_authorized': False,
    }


def links(directories):
    """Historical summary pairs have no per-message times. Never feed ClockWindow."""
    total = Counter()
    problems = Counter()
    for directory in directories:
        source, echo = (json.loads((directory / name).read_text(encoding='utf-8'))
                        for name in ('source.json', 'echo.json'))
        report = clock_report.assess(source, echo)
        reasons = clock_report.anomalies(source, echo)
        total.update(runs=1, sent=report['sent'], received=report['echo_got'],
                     future=report['future'], flagged_runs=bool(reasons))
        problems.update(reasons)
    return {'totals': dict(total), 'flagged_runs_by_reason': dict(problems),
            'unverified': ['per_message_clock', 'sensor_alignment'], 'motion_authorized': False}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('captures', type=Path, nargs='+')
    parser.add_argument('--link', action='append', type=Path, default=[])
    args = parser.parse_args()
    try:
        results = [summarize(read_capture(p)) for p in args.captures]
        network = links(args.link) if args.link else None
    except (ValueError, OSError, RuntimeError, KeyError, TypeError, EOFError, OverflowError):
        parser.error('invalid or incomplete private evidence')
    print(json.dumps({'stationary': results, 'clock_history': network}, allow_nan=False))
    return int(any(r['issues'] for r in results) or bool(network and network['flagged_runs_by_reason']))


if __name__ == '__main__':
    raise SystemExit(main())
