"""Offline cross-check of a rolling clock offset estimate. No clock or stamp writes."""
import argparse
from bisect import bisect_left
import json
from pathlib import Path

from .field_replay import DEADLINE_NS
from .peer_clock import report


def evaluate(trace, samples=80):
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
        prior = rows[end-samples:end]
        lo = max(r[3]-r[4] for r in prior)
        hi = min(r[2]-r[1] for r in prior)
        if (lo > hi or row[5]-prior[-1][6] >= DEADLINE_NS or
                any(b[6]-a[6] >= DEADLINE_NS for a, b in zip(prior, prior[1:]))):
            unavailable += 1
            continue
        # Compare twice the midpoint against the newly observed bounds.
        # The estimate is a hypothesis, never used to adjust the original data.
        margin = min(lo+hi-2*(row[3]-row[4]), 2*(row[2]-row[1])-lo-hi)
        compared += 1
        outside += margin < 0
        smallest = margin if smallest is None else min(smallest, margin)
    return dict(samples=samples, raw_faults=faults, sent=sent, warmup=warmup,
                unavailable=unavailable, compared=compared, outside=outside,
                minimum_margin_ms=None if smallest is None else smallest/2e6,
                diagnostic_only=True, motion_authorized=False)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('clock', type=Path)
    parser.add_argument('--samples', type=int, default=80)
    args = parser.parse_args()
    print(json.dumps(evaluate(json.loads(args.clock.read_text()), args.samples), allow_nan=False))
