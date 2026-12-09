import math

import pytest

from report_runs import stationary_window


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
    with pytest.raises(ValueError):
        stationary_window(points)


def test_stationary_heading_wraps_at_pi_and_rejects_motion():
    points = [(t, (*p, math.pi - .001 if i % 2 else -math.pi + .001))
              for i, (t, p) in enumerate(stationary())]
    assert stationary_window(points)["max_yaw_drift_rad"] == pytest.approx(.002)
    points[8] = points[8][0], (1., 2., math.pi - .05)
    with pytest.raises(ValueError, match="rotated"):
        stationary_window(points)


@pytest.mark.parametrize("orientation", [(0., 0.), (math.nan, 1.), (0., 5.)])
def test_invalid_quaternion_cannot_certify_heading(orientation):
    from types import SimpleNamespace
    from report_runs import planar_pose

    q = SimpleNamespace(x=0., y=0., z=orientation[0], w=orientation[1])
    pose = SimpleNamespace(position=SimpleNamespace(x=1., y=2.), orientation=q)
    with pytest.raises(ValueError, match="heading"):
        stationary_window([(t, planar_pose(pose)) for t, _ in stationary()])
