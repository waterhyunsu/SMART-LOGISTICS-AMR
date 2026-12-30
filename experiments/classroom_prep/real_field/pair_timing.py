"""Compare simultaneous PC traces from peer_nav and peer_clock source (different domains).

No ROS, sensor data, map or clock changes. Bounds assume approximately constant
Pi-minus-PC offset for a short interval. They never replace a source timestamp.
"""
import argparse
from bisect import bisect_left, bisect_right
from collections import Counter
from contextlib import contextmanager
import json
import os
from pathlib import Path

from .field_replay import CLOCK_STEP_NS, DEADLINE_NS

_RADIUS_NS = 150_000_000


@contextmanager
def capture_trace(path, kind):
    """Reserve a new private file before the trial. Avoid disk I/O in callbacks."""
    if path is None:
        yield None
        return
    path = Path(path)
    parent = path.parent.stat()
    if not path.is_absolute() or parent.st_uid != os.geteuid() or parent.st_mode & 0o077:
        raise ValueError('use a new absolute file path inside your own private directory (0700)')
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW, 0o600)
    with os.fdopen(fd, 'w', encoding='utf-8') as stream:
        data = dict(kind=kind, rows=[], complete=False, diagnostic_only=True, motion_authorized=False)
        # Both PC processes must use this boot and separate test domains.
        domain = os.environ.get('ROS_DOMAIN_ID', '')
        try:
            boot_id = Path('/proc/sys/kernel/random/boot_id').read_text().strip()
        except OSError:
            boot_id = None
        data.update(boot_id=boot_id,
                    domain=int(domain) if domain.isdecimal() and len(domain) <= 3 else None,
                    peer=os.environ.get('ROS_STATIC_PEERS'))
        try:
            yield data
            data['complete'] = True
        finally:
            json.dump(data, stream, allow_nan=False)


def _valid(value):
    return type(value) is int and 0 < value < 2**63


def sensor_row(topic, stamp, now, mono, info):
    """Topic, header, PC wall and steady time, DDS source and receive time in ns."""
    source = info.get('source_timestamp') if isinstance(info, dict) else None
    receive = info.get('received_timestamp') if isinstance(info, dict) else None
    return (topic, stamp, now, mono, source if _valid(source) else None,
            receive if _valid(receive) else None)


class _Probes:
    def __init__(self, clock):
        from .peer_clock import report
        self.rows = clock['rows']
        sent = clock['sent']
        if type(sent) is not int or not 0 <= sent <= 4000:
            raise ValueError('invalid probe count')
        self.report = report(sent, self.rows)
        faults = self.report['faults']
        self.usable = (not clock['unmatched'] and
                       not any(faults[key] for key in ('duplicate', 'reversed', 'invalid')))
        self.times = [r[6] for r in self.rows] if self.usable else []
        if any(b <= a for a, b in zip(self.times, self.times[1:])):
            self.usable = False

    def bounds(self, wall, mono):
        from .peer_clock import report
        if not self.usable:
            return None
        start = bisect_left(self.times, mono-_RADIUS_NS)
        end = bisect_right(self.times, mono+_RADIUS_NS)
        rows = self.rows[start:end]
        # Require a complete exchange before and after the event, with no
        # missing probe inside this interval. Compare only PC monotonic times.
        if (len(rows) < 3 or rows[0][6] >= mono or rows[-1][5] <= mono or
                rows[-1][0]-rows[0][0]+1 != len(rows) or
                any(abs((r[4]-wall)-(r[6]-mono)) >= CLOCK_STEP_NS for r in rows)):
            return None
        block = [(i, *row[1:]) for i, row in enumerate(rows, 1)]
        result = report(len(block), block)
        if result['faults']['excluded_from_bounds']:
            return None
        return result['common_offset_ms']


def analyze(sensors, clock, *, coverage=False):
    """Find raw timing exceptions. Missing local clock evidence stays unknown."""
    for trace, kind in ((sensors, 'sensors'), (clock, 'clock')):
        if trace.get('kind') != kind or trace.get('complete') is not True:
            raise ValueError('expected completed sensors and clock traces')
    probes = _Probes(clock)
    events, last, counts, faults = [], {}, Counter(), Counter()
    held = {}
    previous_wall = previous_mono = unpaired = 0
    for topic, stamp, wall, mono, source, receive in sensors['rows']:
        if topic not in ('/scan', '/odom') or not _valid(wall) or not _valid(mono):
            raise ValueError('bad sensor trace')
        counts[topic] += 1
        issues = []
        if wall < previous_wall or mono < previous_mono:
            issues.append('callback_regression')
        previous_wall, previous_mono = wall, mono
        # Match SensorWindow._advance: check all held inputs *before*
        # replacing the current topic. Count a silent stream's expiry once.
        expired = [name for name, (header, received) in held.items()
                   if max(wall - header, mono - received) >= DEADLINE_NS]
        if expired:
            issues.append('held_expired')
            for name in expired:
                del held[name]
        # Compare consecutive raw receipts, never a filtered subsequence.
        # A future stamp remains a fault even though the callback occurred.
        held.pop(topic, None)
        age = None
        if not _valid(stamp):
            issues.append('invalid')
        else:
            age = wall-stamp
            if age < 0:
                issues.append('future')
            if age >= DEADLINE_NS:
                issues.append('expired')
            if topic in last:
                if stamp <= last[topic]:
                    issues.append('regression')
                if stamp-last[topic] >= DEADLINE_NS:
                    issues.append('gap')
            if age < DEADLINE_NS:
                held[topic] = stamp, mono
            last[topic] = max(stamp, last.get(topic, 0))
        if not issues and not coverage:
            continue
        bounds = probes.bounds(wall, mono)
        unpaired += bounds is None
        if not issues:
            continue
        faults.update(issues)
        event = dict(topic=topic, sample=counts[topic], issues=issues,
                     age_ms=age/1e6 if age is not None else None,
                     pi_minus_pc_ms=bounds)
        if expired:
            event['expired_topics'] = expired
        if all(_valid(v) for v in (stamp, source, receive)):
            event.update(header_to_publish_ms=(source-stamp)/1e6,
                         publish_to_receive_ms=(receive-source)/1e6,
                         receive_to_callback_ms=(wall-receive)/1e6)
        events.append(event)
    extra = dict(clock_report=probes.report, unpaired=unpaired) if coverage else {}
    return dict(diagnostic_only=True, motion_authorized=False, counts=dict(counts), **extra,
                synthetic_transport_only=any(
                    t.get('synthetic_transport_only') is True for t in (sensors, clock)),
                faults=dict(faults), exceptions=len(events),
                bounded=sum(e['pi_minus_pc_ms'] is not None for e in events), events=events)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('sensors', type=Path, help='peer_nav --timing-file')
    parser.add_argument('clock', type=Path, help='peer_clock source --timing-file on same PC')
    parser.add_argument('--details', action='store_true', help='include every timing exception')
    args = parser.parse_args()
    result = analyze(json.loads(args.sensors.read_text()), json.loads(args.clock.read_text()))
    if not args.details:
        del result['events']
    print(json.dumps(result, allow_nan=False))


if __name__ == '__main__':
    main()
