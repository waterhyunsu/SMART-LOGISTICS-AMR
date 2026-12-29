"""Offline cross-check of a rolling clock offset estimate. No clock or stamp writes."""
import argparse
from bisect import bisect_left
import json
from pathlib import Path

from .field_replay import CLOCK_STEP_NS, DEADLINE_NS
from .peer_clock import report


def _bounds(prior, mono):
    lo = max(r[3]-r[4] for r in prior)
    hi = min(r[2]-r[1] for r in prior)
    if (lo > hi or mono-prior[-1][6] >= DEADLINE_NS or
            any(b[6]-a[6] >= DEADLINE_NS for a, b in zip(prior, prior[1:]))):
        return None
    return lo, hi


def _sensor_ages(sensors, clock, times, samples):
    """Use only replies completed before each callback. Keep raw failures."""
    from .pair_timing import analyze
    raw = analyze(sensors, clock)
    rows = clock['rows']
    midpoint, lower, upper = [], [], []
    for _, stamp, wall, mono, _, _ in sensors['rows']:
        end = bisect_left(times, mono)
        if end < samples or type(stamp) is not int or not 0 < stamp < 2**63:
            continue
        prior = rows[end-samples:end]
        bounds = _bounds(prior, mono)
        if not bounds or abs((wall-prior[-1][4])-(mono-prior[-1][6])) >= CLOCK_STEP_NS:
            continue
        lo, hi = bounds
        age = wall-stamp
        lower.append(age+lo)
        upper.append(age+hi)
        midpoint.append(2*age+lo+hi)  # Double nanoseconds to avoid rounding at zero.
    return dict(
        synthetic_transport_only=raw['synthetic_transport_only'], raw_faults=raw['faults'],
        compared=len(midpoint), unavailable=len(sensors['rows'])-len(midpoint),
        midpoint_future=sum(t < 0 for t in midpoint),
        midpoint_expired=sum(t >= 2*DEADLINE_NS for t in midpoint),
        possible_future=sum(t < 0 for t in lower),
        possible_expired=sum(t >= DEADLINE_NS for t in upper),
        minimum_lower_ms=min(lower)/1e6 if lower else None,
        minimum_midpoint_ms=min(midpoint)/2e6 if midpoint else None,
        maximum_midpoint_ms=max(midpoint)/2e6 if midpoint else None)


def evaluate(trace, samples=80, *, sensors=None):
    """Only previous complete exchanges are available when the next probe leaves."""
    if type(samples) is not int or not 3 <= samples <= 4000:
        raise ValueError('expected 3..4000 previous replies')
    if trace.get('kind') != 'clock' or trace.get('complete') is not True:
        raise ValueError('expected a completed peer_clock source trace')
    rows, sent = trace['rows'], trace['sent']
    if type(sent) is not int or not 0 < sent <= 4000:
        raise ValueError('invalid sent count')
    raw = report(sent, rows)
    faults = raw['faults']
    times = [r[6] for r in rows if isinstance(r, (list, tuple)) and len(r) == 9]
    if (trace['unmatched'] or any(faults[key] for key in (
            'missing', 'duplicate', 'reversed', 'invalid', 'pc_clock_jump', 'pi_clock_jump',
            'excluded_from_bounds')) or any(b <= a for a, b in zip(times, times[1:])) or
            any(b[5] <= a[5] or b[7] <= a[7] for a, b in zip(rows, rows[1:]))):
        raise ValueError('expected complete, ordered, continuous clock probes')
    warmup = unavailable = outside = compared = 0
    smallest = None
    for i, row in enumerate(rows):
        # A previous reply can arrive after our current request left the PC.
        end = bisect_left(times, row[5], 0, i)
        if end < samples:
            warmup += 1
            continue
        bounds = _bounds(rows[end-samples:end], row[5])
        if not bounds:
            unavailable += 1
            continue
        lo, hi = bounds
        # Compare twice the midpoint against the newly observed bounds.
        # The estimate is a hypothesis, never used to adjust the original data.
        margin = min(lo+hi-2*(row[3]-row[4]), 2*(row[2]-row[1])-lo-hi)
        compared += 1
        outside += margin < 0
        smallest = margin if smallest is None else min(smallest, margin)
    result = dict(samples=samples, raw_faults=faults, sent=sent, warmup=warmup,
                  unavailable=unavailable, compared=compared, outside=outside,
                  minimum_margin_ms=None if smallest is None else smallest/2e6,
                  diagnostic_only=True, motion_authorized=False)
    if sensors is not None:
        result['sensor_estimates'] = _sensor_ages(sensors, trace, times, samples)
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('clock', type=Path)
    parser.add_argument('--samples', type=int, default=80)
    parser.add_argument('--sensors', type=Path, help='simultaneous peer_nav trace on the same PC')
    args = parser.parse_args()
    sensor_data = json.loads(args.sensors.read_text()) if args.sensors else None
    result = evaluate(json.loads(args.clock.read_text()), args.samples, sensors=sensor_data)
    print(json.dumps(result, allow_nan=False))
