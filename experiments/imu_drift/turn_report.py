"""Compare yaw changes between synchronized stops using one fixed wall."""
from collections.abc import Mapping, Sequence
from itertools import pairwise
from math import isfinite, remainder
from statistics import fmean


SOURCES = ('raw', 'corrected', 'odom')


def _angles(row, index):
    result = {}
    for key in (*SOURCES, 'wall'):
        value = row.get(key) if isinstance(row, Mapping) else None
        if type(value) not in (float, int) or not -360 <= value <= 360 or not isfinite(value):
            raise ValueError(f'invalid wrapped yaw at stop {index} for {key}')
        result[key] = value
    return result


def turn_report(snapshots: Sequence[Mapping[str, float]]) -> dict:
    """Use wrapped headings in degrees and a common positive turn direction.

    Each interval must span less than 180 degrees. The wall estimate must use
    the same consistently oriented normal at every stop. Wall fit uncertainty,
    changed surfaces and drift during settling all affect these relative
    residuals. They cannot isolate in-motion error or certify absolute accuracy.
    """
    if len(snapshots) < 2:
        raise ValueError('need a baseline and at least one subsequent stop')
    rows = [_angles(row, i) for i, row in enumerate(snapshots)]
    turns = []
    cumulative = dict.fromkeys(SOURCES, 0.)
    for before, after in pairwise(rows):
        delta = {k: remainder(after[k] - before[k], 360.) for k in before}
        if any(abs(angle) == 180. for angle in delta.values()):
            raise ValueError('ambiguous half-turn between stops')
        error = {k: delta[k] - delta['wall'] for k in SOURCES}
        cumulative = {k: cumulative[k] + error[k] for k in SOURCES}
        turns.append(dict(delta_deg=delta, error_deg=error, cumulative_error_deg=cumulative))
    return {
        'turns': turns,
        'mae_deg': {k: fmean(abs(t['error_deg'][k]) for t in turns) for k in SOURCES},
        'final_error_deg': cumulative.copy(),
        'max_abs_cumulative_error_deg': {
            k: max(abs(t['cumulative_error_deg'][k]) for t in turns) for k in SOURCES
        },
    }
