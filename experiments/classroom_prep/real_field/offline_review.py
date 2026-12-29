"""Collect independent diagnostics from local records. No ROS, network, port or approval."""
import argparse
import json
import re
from pathlib import Path

from . import clock_restart


def _board(text):
    if 'torque off;' in text:
        yield 'torque_off'
        if 'independent stop input unavailable' in text:
            yield 'inhibited'
        return
    line, = [s for s in text.splitlines() if s.startswith('streams=')]
    fields = line.split()
    data = dict(item.split('=') for item in fields)
    if len(fields) != len(data) or data.pop('authorized') != 'false':
        raise ValueError
    match = re.fullmatch(r'([0-9]+)/([0-9]+)', data.pop('lock_reports'))
    locked, total = map(int, match.groups())
    if not all(re.fullmatch('[0-9]+', v) for v in data.values()):
        raise ValueError
    nums = {key: int(value) for key, value in data.items()}
    if nums['streams'] != 6 or not min(nums['groups'], nums['scans'], total):
        yield 'incomplete_streams'
    if not total or locked != total:
        yield 'lock_report'
    if nums['inhibited_reports']:
        yield 'inhibited'
    if nums['blocked'] or any(nums[key] for key in ('other', 'boundary_points', 'unknown_points')):
        yield 'blocked'
    if nums['post_only']:
        yield 'post_returns'
    if not 0 < nums['peak_ms'] < 100:
        yield 'sample_gap'
    if not 1120 <= nums['min_cv'] <= 1300:
        yield 'voltage'


def _view(data):
    if data['motion_authorized'] is not False or data['real_evidence'] is not False:
        raise ValueError
    counts = data['raw_near']
    second = data['second_raw_near']
    if (not isinstance(counts, list) or not counts
            or any(type(v) is not int or v < 0 for v in counts)
            or (second is not None and (type(second) is not int or second < 0))):
        raise ValueError
    if any(counts) or second:
        yield 'near'
    if data['second_parallax'] is None or data['second_raw_near'] is None:
        yield 'missing_second_view'
    elif data['second_parallax']['consistent'] is not True:
        yield 'parallax'
    for direction in ('forward', 'reverse'):
        if data[direction]['second_unresolved_deg'] != []:
            yield direction + '_shadow'


def _trip(data):
    if data['motion_authorized'] is not False or not isinstance(data['issues'], list):
        raise ValueError
    if data['source'] == 'OFFLINE_REPLAY':
        yield 'replay'
    elif data['source'] != 'ARCHIVE':
        raise ValueError
    if 'timing' in data['issues']:
        yield 'timing'
    if set(data['issues']) - {'timing'}:
        yield 'localization_or_corridor'
    for leg in ('out', 'back'):
        if data['alternatives']['face_home'][leg]['within_nominal_limits'] is not True:
            yield leg + '_budget'


def summarize(*, board=None, timing=None, view=None, trip=None):
    findings, missing = {}, []
    for key, source, check in (
            ('board', board, _board),
            ('timing', timing, lambda traces: clock_restart.review(*traces)['issues']),
            ('view', view, _view),
            ('trip', trip, _trip)):
        if source is None:
            missing.append(key)
            continue
        try:
            findings[key] = list(check(source))
        except (AttributeError, KeyError, TypeError, IndexError, ValueError, OverflowError):
            findings[key] = ['invalid_record']
    return dict(diagnostic_only=True, motion_authorized=False, missing=missing, findings=findings,
                requires_field_test=['independent_stop', 'braking', 'link_loss', 'restart_lock',
                                     'current_pose_and_clearance'])


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--board', type=Path, help='one field_owner inspection log')
    parser.add_argument('--timing', type=Path, nargs=3, metavar=('CLOCK', 'SENSORS', 'ECHO'))
    parser.add_argument('--view', type=Path, help='translated_view report')
    parser.add_argument('--trip', type=Path, help='near_trip report')
    args = parser.parse_args(argv)
    try:
        result = summarize(board=args.board.read_text() if args.board else None,
                           timing=[json.loads(p.read_text()) for p in args.timing] if args.timing else None,
                           view=json.loads(args.view.read_text()) if args.view else None,
                           trip=json.loads(args.trip.read_text()) if args.trip else None)
    except (OSError, ValueError):
        parser.error('cannot read a supplied diagnostic file')
    print(json.dumps(result, allow_nan=False, indent=2))


if __name__ == '__main__':
    main()
