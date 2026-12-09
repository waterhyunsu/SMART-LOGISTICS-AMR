import math

import pytest

from verify_slot_stop import stationary_window


def stationary():
    return [(i * 100_000_000, (1.0, 2.0)) for i in range(21)]


def test_stationary_window_records_the_observation_coverage():
    result = stationary_window(stationary())
    assert result == dict(samples=21, duration_s=2, max_gap_s=0.1, max_drift_m=0)


@pytest.mark.parametrize("problem", ["gap", "repeated_stamp", "short", "motion", "invalid_position"])
def test_stationary_window_rejects_inconclusive_evidence(problem):
    points = stationary()
    if problem == "gap":
        # Same endpoints, same duration and still more than ten samples.
        del points[4:12]
    elif problem == "repeated_stamp":
        points[4] = points[3]
    elif problem == "short":
        points.pop()
    elif problem == "motion":
        points[4] = (points[4][0], (1.04, 2.0))
    else:
        points[4] = (points[4][0], (math.nan, 2.0))
    with pytest.raises(RuntimeError):
        stationary_window(points)
