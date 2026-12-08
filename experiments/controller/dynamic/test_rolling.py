import math

import numpy as np

from rolling import detect, detour


def test_sensed_cylinder():
    a = np.linspace(-math.pi, math.pi, 360, endpoint=False)
    r = np.where(
        np.cos(a) > 0.99,
        2 * np.cos(a) - np.sqrt(np.maximum(0.04 - 4 * np.sin(a) ** 2, 0)),
        np.inf,
    )
    r[np.abs(a) > 0.10] = np.inf
    assert np.allclose(detect((0, 0, 0), a, r), (2, 0), atol=0.02)
    assert detect((0, 0, 0), a, np.full(360, np.inf)) is None
    assert detect((0, 0, 0), a, 2 / np.cos(a)) is None


def test_start_at_current_pose_and_bypass():
    for state in [(0.8, 0.03, 0.09), (0.7, -0.02, -0.15), (0, 0, 0)]:
        route = detour(state, (2, 0.07), -1)
        assert np.allclose(route[0], state)
        assert np.allclose(route[-1], (4, 0, 0))
        assert min(math.dist(p[:2], (2, 0.07)) for p in route) > 0.75
        assert min(p[1] for p in route) < -0.68
        assert max(math.dist(p[:2], q[:2]) for p, q in zip(route, route[1:])) < 0.06


def test_refuse_bad_geometry():
    for state in [(2.3, 0, 0), (1.91, 0, 0), (1, 0, 2), (0, 0, math.nan)]:
        assert detour(state, (2, 0), 1) is None


def test_hold_direction_and_release():
    from rolling import Rolling

    policy = Rolling()
    assert policy.update((0.2, 0, 0), None) is None
    path = policy.update((0.75, 0, 0), (2, 0.06))
    assert path
    assert policy.update(path[40], None)
    assert policy.update((2.7, 0, 0), None) is None
    assert policy.update((1.1, 1.2, 0), None) is None


def test_paired_schedule():
    from rolling_batch import schedule

    jobs = list(schedule(401, 12, (8, 2)))
    assert len(set(jobs)) == len(jobs) == 72
    for scene in (2, 8):
        runs = [a for s, k, a in jobs if s == scene]
        for i in range(3):
            assert [runs[i::3].count(a) for a in ("MPPI", "RPP", "FOT")] == [4] * 3
