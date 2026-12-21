"""Replay static Gazebo views without ROS, Nav2 or any command output."""
import json
import math
from pathlib import Path

from .occlusion import Scan, Sector, choose_turn, detect_fixed, observe, post


# Deliberately synthetic: the two remaining supports lie outside this ±9° window.
POSTS = (post(0, .1, .0055), post(-4, .14, .0055),
         post(45, .18, .0055), post(-135, .18, .0055))
LIMIT_M = 1.5  # separates the 1 m leg from the 2 m wall in this fixture only


def load():
    records = json.loads(Path(__file__).with_name('scans_mm.json').read_text(encoding='utf-8'))
    data = {}
    for name, record in records.items():
        if len(record['mm']) != 181 or record['equal_frames'] != 5:
            raise ValueError(f'incomplete fixture: {name}')
        ranges = tuple(math.nan if mm is None else mm / 1000 for mm in record['mm'])
        frame = Scan(record['heading_deg'], -9, .1, ranges)
        # The recorder checked five distinct timestamps with identical beam vectors.
        data[name] = (frame,) * record['equal_frames']
    return data


def trial(frames, count, followups):
    initial = frames[0]
    fixed = detect_fixed(frames)
    masks = fixed + POSTS[:count]
    # Inspect the entire blind sector containing forward, not just its centre.
    forward = next((s for s in fixed if s.overlaps(Sector(0, 0))), Sector(0, 0))
    target = Sector(initial.yaw + forward.center, forward.half)
    before = observe(initial, target, masks, LIMIT_M)
    delta = choose_turn(initial, target, masks, LIMIT_M, sim_turn_clear=True)
    # View selection never reads future scans. A prediction alone is not evidence.
    after = before
    for view in followups:
        if delta is not None and view.yaw == initial.yaw + delta:
            after = observe(view, target, masks, LIMIT_M)
            break
    return {
        'shadows_deg': [[round(s.center, 3), round(2 * s.half, 3)] for s in fixed],
        'initial': before.state, 'turn_deg': delta,
        'final': after.state, 'nearest_m': after.nearest_m,
    }


def run(data):
    report = {'mode': 'SIM', 'motion_authorized': False}
    for obj in ('wall', 'leg'):
        report[f'0_{obj}'] = trial(data[f'reference_{obj}'], 0, [])
        one_view = [fs[0] for name, fs in data.items() if name == f'shifted_{obj}']
        report[f'1_{obj}'] = trial(data[f'masked_{obj}'], 1, one_view)
        views = [frames[0] for name, frames in data.items()
                 if name.startswith('four_posts_') and name.endswith('_' + obj)]
        report[f'4_{obj}'] = trial(data[f'four_posts_zero_{obj}'], 4, views)
    fixed = detect_fixed(data['four_posts_zero_leg'])
    front = next(s for s in fixed if s.overlaps(Sector(0, 0)))
    for key, name in [('four_fixed_plus4', 'four_posts_shifted_leg'),
                      ('four_minus3_wall', 'four_posts_minus3_wall'),
                      ('four_minus3_leg', 'four_posts_minus3_leg')]:
        report[key] = (observe(data[name][0], front, fixed + POSTS, LIMIT_M).state
                       if name in data else 'unknown')
    return report


if __name__ == '__main__':
    print(json.dumps(run(load()), indent=2, allow_nan=False))
