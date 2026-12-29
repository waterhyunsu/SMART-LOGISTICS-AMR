"""Print a chrony trial proposal or compare new stationary records. Never apply it."""
import argparse
import json
import subprocess
from ipaddress import IPv4Address, IPv4Network
from pathlib import Path

from .pair_timing import _valid, analyze


def _address(value):
    try:
        ip = IPv4Address(value)
    except ValueError:
        return False
    return isinstance(value, str) and any(ip in IPv4Network(net) for net in (
        '10.0.0.0/8', '172.16.0.0/12', '192.168.0.0/16'))


def configuration(role, pc, pi):
    """Return text only. PC requires a separate clock-read-only (-x) instance."""
    if role not in ('pc', 'pi') or not _address(pc) or not _address(pi) or pc == pi:
        raise ValueError('expected a role and two different private IPv4 addresses')
    if role == 'pc':
        return ('# Review only. PC requires -x. Local reference, no UTC guarantee.\n'
                f'bindaddress {pc}\nallow {pi}/32\nlocal stratum 10\ncmdport 0\n')
    return ('# Review only. One source, no clock steps.\n'
            f'server {pc} iburst minpoll 0 maxpoll 0 maxdelay 0.020\n'
            'maxslewrate 500\nport 0\ncmdport 0\n')


def selected(sources, peer):
    rows = [row.split() for row in map(str.lstrip, sources.splitlines())
            if row.startswith(('^', '=', '#')) and not row.startswith('==')]
    return _address(peer) and len(rows) == 1 and rows[0][:2] == ['^*', peer]


def source_selected(peer, *, chrony_port=None):
    """Read local chrony state only. Missing client/socket is no evidence."""
    command = ['chronyc', '-n']
    if chrony_port is not None:
        if type(chrony_port) is not int or not 1 <= chrony_port <= 65535:
            return False
        # Query only this host's explicit command socket. Never fall back to
        # the system daemon when a separate temporary instance was requested.
        command.extend(['-h', '127.0.0.1', '-p', str(chrony_port)])
    try:
        result = subprocess.run([*command, 'sources'], capture_output=True,
                                text=True, timeout=3, check=True)
    except (OSError, subprocess.SubprocessError):
        return False
    return selected(result.stdout, peer)


def review(clock, sensors, echo):
    """Keep raw failures even when the prior session or source evidence is missing."""
    data = analyze(sensors, clock, coverage=True)
    raw = data['clock_report']
    issues = list(raw['issues'])
    if (echo.get('kind') != 'echo' or echo.get('complete') is not True
            or not _valid(clock.get('session')) or clock.get('session') != echo.get('session')
            or echo.get('received') != clock['sent'] or echo.get('unmatched') != 0
            or clock.get('unmatched') != 0):
        issues.append('unmatched_session')
    if (not clock.get('boot_id') or clock['boot_id'] != sensors.get('boot_id')
            or not echo.get('boot_id') or echo['boot_id'] == clock.get('boot_id')):
        issues.append('boot_mismatch')
    if (not _address(clock.get('peer')) or not _address(echo.get('peer'))
            or sensors.get('peer') != clock.get('peer') or echo.get('peer') == clock.get('peer')
            or not all(_valid(t.get('domain')) and t['domain'] <= 232 for t in (clock, sensors, echo))
            or clock.get('domain') != echo.get('domain') or clock.get('domain') == sensors.get('domain')):
        issues.append('peer_or_domain_mismatch')
    if any(echo.get(k) is not True for k in ('selected_before', 'selected_after')):
        issues.append('pc_reference_unconfirmed')
    if any(t.get('synthetic_transport_only') or t.get('replay')
           or t.get('source') == 'OFFLINE_REPLAY' or t.get('diagnostic_only') is not True
           or t.get('motion_authorized') is not False for t in (clock, sensors, echo)):
        issues.append('unsuitable_record')
    if any(data['counts'].get(topic, 0) < 2 for topic in ('/scan', '/odom')):
        issues.append('missing_sensor_samples')
    if data['faults']:
        issues.append('raw_sensor_faults')
    if data['unpaired']:
        issues.append('incomplete_clock_coverage')
    return dict(diagnostic_only=True, motion_authorized=False, issues=issues,
                clock_faults=raw['faults'], sensor_faults=data['faults'],
                sensor_counts=data['counts'], unpaired=data['unpaired'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    actions = parser.add_subparsers(dest='action', required=True)
    plan = actions.add_parser('plan')
    plan.add_argument('role', choices=['pc', 'pi'])
    plan.add_argument('pc')
    plan.add_argument('pi')
    check = actions.add_parser('review')
    for name in ('clock', 'sensors', 'echo'):
        check.add_argument(name, type=Path)
    args = parser.parse_args()
    if args.action == 'plan':
        print(configuration(args.role, args.pc, args.pi), end='')
        return
    try:
        records = [json.loads(p.read_text()) for p in (args.clock, args.sensors, args.echo)]
        result = review(*records)
    except (AttributeError, KeyError, OSError, TypeError, ValueError):
        parser.error('expected complete clock, sensors and echo files from one stationary trial')
    print(json.dumps(result, allow_nan=False))
    if result['issues']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
