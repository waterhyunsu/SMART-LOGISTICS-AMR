import numpy as np
import pytest
from study import scene, grid, step, gap, ttc


def test_scene_replay():
    for s in range(1, 8):
        assert scene(s, 301, 5) == scene(s, 301, 5)
    assert scene(3,301,2) != scene(3,301,4)
    assert scene(3,301,2) != scene(3,302,2)
    assert scene(2,301,2) == scene(2,301,6)


def test_motion_and_geometry():
    assert step((0,0,0,0,0), (.5,0))[3] <= .125
    assert gap((0,0), [(1,0,.2,0,0)]) == pytest.approx(.58)
    assert ttc((0,0,0,.5,0), [(1,0,.2,0,0)]) == pytest.approx(1.16)
    assert np.isinf(ttc((0,0,0,0,0), [(1,0,.2,0,0)]))
    assert grid(0,0,[(0,0,.2,0,0)]).max() == 254


def test_guard_latches_and_brakes():
    from study import guard
    assert guard(False,.11)
    assert guard(True,.5)
    assert not guard(False,.25)


def test_unexpected_suitcase_appears_after_departure():
    for seed in range(301,311):
        assert scene(8,seed,1.95) == []
        assert scene(8,seed,2.) == scene(8,seed,24.) == scene(2,seed,0)
