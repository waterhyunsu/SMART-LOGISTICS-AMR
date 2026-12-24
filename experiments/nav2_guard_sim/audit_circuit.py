"""Read a private Gazebo trace and report sizing only. No command or approval path."""
import argparse
import json
import math
from pathlib import Path

from .circuit import ROUTE


def measure(rows, obstacle=None):
    if len(rows) < 2:
        raise ValueError('missing samples')
    previous = None
    length = turn = seconds = 0.
    gap = None
    for stamp, x, y, yaw, speed in rows:
        if not all(map(math.isfinite, (stamp, x, y, yaw, speed))):
            raise ValueError('bad sample')
        if previous:
            t, px, py, a = previous
            if stamp <= t:
                raise ValueError('non-monotonic track')
            step = math.hypot(x-px, y-py)
            angle = abs(math.remainder(yaw-a, math.tau))
            length += step
            turn += angle
            # Optimistic time to reproduce the sampled geometry at field caps.
            # Rotation and forward travel can overlap. No acceleration model.
            seconds += max(step/.03, angle/.10)
        if obstacle:
            cx, cy, w, h = obstacle
            distance = math.hypot(max(0., abs(x-cx)-w/2), max(0., abs(y-cy)-h/2))
            gap = distance if gap is None else min(distance, gap)
        previous = stamp, x, y, yaw
    exceeded = [name for name, value, cap in (
        ('distance', length, .90), ('turn', turn, 6.65), ('duration', seconds, 105.)
    ) if value >= cap]
    return dict(world_m=round(length, 4), total_turn_rad=round(turn, 4),
                optimistic_s=round(seconds, 2), exceeded=exceeded, center_to_box_m=gap)


def audit(data):
    state = data['state']
    if (state['mode'] != 'SIM' or state['status'] != 'DONE'
            or tuple(state['route']) != ROUTE or state['index'] != len(ROUTE)-1):
        raise ValueError('requires completed SIM circuit')
    result = {}
    first = 0
    for idx, name in enumerate(ROUTE[1:]):
        leg = data['legs'][name]
        end = leg['end_sample']
        if leg['status'] != 4 or not first < end <= len(data['track']):
            raise ValueError('incomplete leg')
        report = measure(data['track'][first:end], state['obstacle'])
        plans = [path for i, path, n in data['plans'] if i == idx and first <= n <= end]
        if not plans:
            raise ValueError('no plan')
        planned = sum(math.dist(a, b) for a, b in zip(plans[0], plans[0][1:]))
        report['initial_plan_m'] = round(planned, 4)
        if .16 < planned <= 5.:
            # Mirror route_budget_test.cpp for offline comparison only.
            limit = max(.90, planned*1.10)
            duration = 105 + math.ceil((limit-.90)/.03)
            report['study_distance_margin_m'] = round(limit-report['world_m'], 3)
            report['study_time_margin_s'] = round(duration-report['optimistic_s'], 2)
        report['plan_count'] = len(plans)
        result[name] = report
        first = end-1
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('result', type=Path)
    print(json.dumps(audit(json.loads(parser.parse_args().result.read_text())),
                     allow_nan=False, indent=2))
