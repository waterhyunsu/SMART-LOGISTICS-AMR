"""Review the last three consecutive entries per target and approach, offline.

Use a chronological, private copy of D's stop_error_sheet.template.csv with
actual floor readings. A sheet cannot prove provenance, permission, or staff
comfort. The numerical trigger suggests discussion only, never installation.
"""
import argparse
import csv
import json
import math
from datetime import date
from uuid import UUID


def _group(target, approach, rows):
    window = rows[-3:]
    issues = []
    if len(window) < 3:
        issues.append('insufficient_runs')
    if any(row['result'] != 'SUCCEEDED' for row in window):
        issues.append('unsuccessful_arrival')
    if any(row[k] is None for row in window
           for k in ('tape_forward_m', 'tape_left_m', 'tape_dyaw_deg')):
        issues.append('missing_floor_measurement')
    bearings = {r['approach_bearing_deg'] % 360 for r in window
                if r['approach_bearing_deg'] is not None}
    if len(bearings) > 1:
        issues.append('inconsistent_approach')
    decision, exceeded = 'hold', None
    if not issues:
        # Compare in the recorded units. A double conversion at exactly
        # 0.10 rad can otherwise round up to an apparent exceedance.
        exceeded = sum(math.hypot(r['tape_forward_m'], r['tape_left_m']) > .08
                       or abs(r['tape_dyaw_deg']) > math.degrees(.10) for r in window)
        decision = 'review_aruco' if exceeded >= 2 else 'below_threshold'
    return dict(target=target, approach=approach, runs=len(window), exceeded=exceeded,
                decision=decision, issues=issues)


def review(path=None):
    """Preserve failures in the window and reject mixed or duplicate evidence."""
    out = dict(diagnostic_only=True, motion_authorized=False, decision='hold',
               groups=[], issues=[])
    if path is None:
        out['issues'].append('no_measurements')
        return out

    from amr_navigation import stop_error

    try:
        # D's loader strips unrecognized columns. Refuse extra declarations
        # of authority and duplicate columns before that information is lost.
        with open(path, encoding='utf-8-sig', newline='') as stream:
            header = next(csv.reader(stream, strict=True), [])
        fields = set(stop_error.REQUIRED + stop_error.NUMERIC + ('start_label', 'notes'))
        if len(set(header)) != len(header) or set(header) != fields:
            raise ValueError
        rows = stop_error.load(path)
        goals, runs, groups = set(), set(), {}
        last_date = date.min
        for row in rows:
            goal, run = UUID(row['goal_uuid']), row['run_id']
            day = date.fromisoformat(row['date'])
            if not goal.int or goal in goals or run in runs or day < last_date:
                raise ValueError
            goals.add(goal)
            runs.add(run)
            last_date = day
            groups.setdefault((row['target'], row['approach']), []).append(row)
    except (AttributeError, OSError, ValueError, csv.Error):
        out['issues'].append('invalid_sheet')
        return out
    if not groups:
        out['issues'].append('no_measurements')
        return out
    out['groups'] = [_group(*key, items) for key, items in groups.items()]
    decisions = {item['decision'] for item in out['groups']}
    if 'hold' not in decisions:
        out['decision'] = 'review_aruco' if 'review_aruco' in decisions else 'below_threshold'
    return out


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('sheet', nargs='?', help='private stop_error_sheet CSV in arrival order')
    print(json.dumps(review(parser.parse_args(argv).sheet), ensure_ascii=False, allow_nan=False))


if __name__ == '__main__':
    main()
