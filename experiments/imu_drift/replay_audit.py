"""Read saved five-stream diagnostic captures. Never connects to ROS."""
import argparse
import json
from math import degrees, isfinite, pi, remainder
from pathlib import Path

from .audit import MAX_NS, TOPICS, compare


def _stream(key, records):
    if not isinstance(records, list) or not records:
        raise ValueError(f'{key}: missing stream')
    samples = {}
    previous = 0
    for row in records:
        if (not isinstance(row, list) or len(row) != (6 if key == 'wheel' else 5)
                or not all(type(v) in (int, float) and isfinite(v) for v in row)):
            raise ValueError(f'{key}: invalid record')
        t = row[1]
        if type(t) is not int or t <= previous:
            raise ValueError(f'{key}: invalid, duplicate or reordered stamp')
        samples[t] = row[2] if key in ('imu', 'corrected') else row[2:]
        previous = t
    return samples


def replay(capture, *, driver_start=False, turns=False):
    """Preserve the recorded timestamps. Only startup captures have a known origin."""
    if not isinstance(capture, dict) or not isinstance(capture.get('data'), dict):
        raise ValueError('missing capture data')
    rows = {key: _stream(key, capture['data'].get(key)) for key in TOPICS}
    metadata = dict(recorded_samples={k: len(v) for k, v in rows.items()},
                    publisher_check='offline_unverified')
    if driver_start:
        # The driver initializes its heading at the second corrected sample.
        # Allow earlier raw input, never discard unmatched output or interior gaps.
        stamps = list(rows['corrected'])
        if (len(stamps) < 2 or stamps[1]-stamps[0] > MAX_NS
                or any(list(rows[k]) != stamps for k in ('odom', 'tf'))
                or any([t for t in rows[k] if t >= stamps[0]] != stamps
                       for k in ('imu', 'wheel'))):
            raise ValueError('incomplete driver startup capture')
        first, second = stamps[:2]
        if any(abs(v) > 1e-6 for k in ('tf', 'odom') for v in rows[k][first]):
            raise ValueError('expected zero initial odometry and TF')
        imu_delta = rows['corrected'][second] - rows['corrected'][first]
        odom_delta = rows['odom'][second][0] - rows['odom'][first][0]
        error = remainder(odom_delta-imu_delta, 2*pi)
        metadata['startup_tracking_error_deg'] = abs(degrees(error))
        rows = {k: {t: stream[t] for t in stamps[1:]} for k, stream in rows.items()}
    result = {**metadata, **compare(rows)}
    if turns:
        from .turn_replay import analyze
        result['turn_report'] = analyze(capture, rows, result['intervals'])
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', type=Path)
    parser.add_argument('--driver-start', action='store_true',
                        help='report the first interval separately for a known cold start')
    parser.add_argument('--turns', action='store_true',
                        help='separate guarded wheel motion from settled wall comparisons')
    args = parser.parse_args()
    try:
        result = replay(json.loads(args.capture.read_text()),
                        driver_start=args.driver_start, turns=args.turns)
        print(json.dumps(result, allow_nan=False))
        return 0 if result['status'] == 'correction_observed' else 2
    except (ValueError, OverflowError, OSError) as error:
        print(json.dumps({'status': 'mismatch', 'reason': str(error)}))
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
