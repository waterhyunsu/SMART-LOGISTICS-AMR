"""Compare a completed SIM trace against a frozen budget at every recorded plan.

Checks geometry only. World samples cannot prove issued commands, hardware
latency, registration, mapping, or field approval. Each leg is independent.
"""
import argparse
import json
import math
from pathlib import Path

from .budget_bench import LegBudget, ROUTE, estimate


def compare(trace):
    state = trace['state']
    if (state['mode'] != 'SIM' or state['status'] != 'DONE'
            or tuple(state['route']) != ROUTE or state['index'] != len(ROUTE)-1):
        raise ValueError('requires complete five-leg SIM')
    rows = trace['track']
    start, report = 0, {}
    for i, name in enumerate(ROUTE[1:]):
        leg = trace['legs'][name]
        end = leg['end_sample']
        plans = [(n, path) for index, path, n in trace['plans'] if index == i]
        if leg['status'] != 4 or not plans or not start < end <= len(rows):
            raise ValueError('missing leg evidence')
        used = turn = elapsed = 0.
        first_stop = None
        cursor = start
        for number, (at, path) in enumerate(plans + [(end, None)], 1):
            if not cursor < at <= end:
                raise ValueError('invalid plan order')
            for k in range(cursor+1, at):
                a, b = rows[k-1], rows[k]
                if not b[0] > a[0] or not all(map(math.isfinite, (*a, *b))):
                    raise ValueError('bad world samples')
                step = math.dist(a[1:3], b[1:3])
                angle = abs(math.remainder(b[3]-a[3], math.tau))
                used += step
                turn += angle
                elapsed += max(step/.03, angle/.10)
            cursor = at-1
            if path is not None and (len(path) < 2 or any(
                    len(p) != 2 or not all(map(math.isfinite, p)) for p in path)):
                raise ValueError('bad path')
            # The path is in the AMCL map frame. Do not attach a Gazebo
            # ground-truth pose as though it were the synchronized map pose.
            remaining = (sum(math.dist(a, b) for a, b in zip(path, path[1:]))
                         if path is not None else 0.)
            if number == 1:
                budget = LegBudget('SIM', 'SIM', 'SIM', remaining, *estimate(remaining), 0.)
            if first_stop is None and not budget.fits(used, turn, elapsed, remaining):
                first_stop = number if path is not None else 'finish'
        report[name] = dict(distance_m=round(budget.distance_m, 4),
                            duration_s=budget.duration_s, plans=len(plans),
                            optimistic_s=round(elapsed, 2), first_stop=first_stop)
        start = end-1
    return dict(mode='SIM', motion_authorized=False, legs=report)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('result', type=Path)
    print(json.dumps(compare(json.loads(parser.parse_args().result.read_text())),
                     indent=2, allow_nan=False))
