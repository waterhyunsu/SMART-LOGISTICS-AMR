"""Offline cross-check of a rolling clock offset estimate. No clock or stamp writes."""
import argparse
from bisect import bisect_left, bisect_right
import json
from pathlib import Path

from .field_replay import CLOCK_STEP_NS, DEADLINE_NS
from .peer_clock import report


def _expired(previous, wall, mono):
    return max(wall-previous[1], mono-previous[5]) >= DEADLINE_NS


def _bounds(prior, wall, mono):
    lo = max(r[3]-r[4] for r in prior)
    hi = min(r[2]-r[1] for r in prior)
    # ClockWindow holds a probe from its request, not from its reply.
    if (lo > hi or _expired(prior[-1], wall, mono) or
            any(_expired(a, b[4], b[6]) for a, b in zip(prior, prior[1:]))):
        return None
    return lo, hi


def _ages(ages, limit):
    """Each entry is (original age, hypothetical lower, hypothetical upper)."""
    return dict(compared=len(ages),
                raw_future=sum(age < 0 for age, _, _ in ages),
                raw_expired=sum(age >= limit for age, _, _ in ages),
                possible_future=sum(low < 0 for _, low, _ in ages),
                possible_expired=sum(high >= limit for _, _, high in ages),
                minimum_ms=min(low for _, low, _ in ages)/1e6 if ages else None,
                maximum_ms=max(high for _, _, high in ages)/1e6 if ages else None)


class _Slew:
    """Counterfactual only. No timestamp, OS clock, or owner input is changed.

    A positive adjustment would slow the Pi. At most once a second, target the
    midpoint from completed exchanges. Move continuously at up to 500 ppm
    (1 ns per 2000 ns). These are the rate limits of the field experiment,
    not a model of chrony's own estimator.
    """
    def __init__(self):
        self.ticks = []
        self.segments = []

    @staticmethod
    def reserve(interval_ns):
        return (interval_ns+1999)//2000  # 500 ppm rounded outwards

    def at(self, mono):
        index = bisect_right(self.ticks, mono)-1
        if index < 0 or self.segments[index] is None:
            return None
        start, target = self.segments[index]
        cap = (mono-self.ticks[index])//2000
        return min(start+cap, max(start-cap, target))

    def update(self, mono, bounds):
        if self.segments and self.segments[-1] is None:
            return
        if not bounds:
            # End this model run. Do not step back to zero on reacquisition.
            segment = None
        elif self.ticks and mono-self.ticks[-1] < 1_000_000_000:
            return
        else:
            segment = (self.at(mono) or 0, sum(bounds)//2)
        self.ticks.append(mono)
        self.segments.append(segment)


def _sensor_ages(sensors, clock, times, samples, slew):
    """Use only replies completed before each callback. Keep raw failures."""
    from .pair_timing import analyze
    raw = analyze(sensors, clock)
    rows = clock['rows']
    midpoint, lower, upper, modeled = [], [], [], []
    for _, stamp, wall, mono, _, _ in sensors['rows']:
        end = bisect_left(times, mono)
        if end < samples or type(stamp) is not int or not 0 < stamp < 2**63:
            continue
        prior = rows[end-samples:end]
        bounds = _bounds(prior, wall, mono)
        if not bounds or abs((wall-prior[-1][4])-(mono-prior[-1][6])) >= CLOCK_STEP_NS:
            continue
        lo, hi = bounds
        age = wall-stamp
        lower.append(age+lo)
        upper.append(age+hi)
        midpoint.append(2*age+lo+hi)  # Double nanoseconds to avoid rounding at zero.
        shift = slew.at(mono)
        # Pi emission is not on the PC monotonic timeline. Only compare if
        # a nonnegative age below the deadline is supported by the probes.
        if shift is not None and 0 <= age+hi < DEADLINE_NS:
            reserve = slew.reserve(DEADLINE_NS)
            modeled.append((age, age+shift-reserve, age+shift+reserve))
    return dict(
        synthetic_transport_only=raw['synthetic_transport_only'], raw_faults=raw['faults'],
        bounded_slew=dict(_ages(modeled, DEADLINE_NS),
                          unavailable=len(sensors['rows'])-len(modeled)),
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
    slew = _Slew()
    to_pi, to_pc = [], []
    for i, row in enumerate(rows):
        # A previous reply can arrive after our current request left the PC.
        end = bisect_left(times, row[5], 0, i)
        if end < samples:
            warmup += 1
            continue
        bounds = _bounds(rows[end-samples:end], row[1], row[5])
        slew.update(row[5], bounds)
        if not bounds:
            unavailable += 1
            continue
        adjustment = slew.at(row[5])
        if adjustment is not None:
            # The two Pi events happen somewhere inside the PC's RTT. Bound
            # drift over the entire trip instead of assuming symmetric links.
            reserve = slew.reserve(row[6]-row[5])
            forward, reverse = row[2]-row[1], row[4]-row[3]
            to_pi.append((forward, forward-adjustment-reserve, forward-adjustment+reserve))
            to_pc.append((reverse, reverse+adjustment-reserve, reverse+adjustment+reserve))
        lo, hi = bounds
        # Compare twice the midpoint against the newly observed bounds.
        # The estimate is a hypothesis, never used to adjust the original data.
        margin = min(lo+hi-2*(row[3]-row[4]), 2*(row[2]-row[1])-lo-hi)
        compared += 1
        outside += margin < 0
        smallest = margin if smallest is None else min(smallest, margin)
    result = dict(samples=samples, raw_faults=faults, raw_issues=raw['issues'],
                  held_expired=sum(_expired(a, b[4], b[6]) for a, b in zip(rows, rows[1:])),
                  sent=sent, warmup=warmup,
                  unavailable=unavailable, compared=compared, outside=outside,
                  minimum_margin_ms=None if smallest is None else smallest/2e6,
                  diagnostic_only=True, motion_authorized=False)
    result['bounded_slew'] = dict(
        warmup=warmup, compared=len(to_pi), unavailable=sent-warmup-len(to_pi),
        to_pi=_ages(to_pi, 150_000_000), to_pc=_ages(to_pc, DEADLINE_NS))
    if sensors is not None:
        result['sensor_estimates'] = _sensor_ages(sensors, trace, times, samples, slew)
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
