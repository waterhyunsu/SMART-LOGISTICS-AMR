from hybrid import candidate, reference
from study import scene, LINE
import numpy as np


def test_suitcase_moves_aside_and_returns():
    for seed in range(301,311):
        obj = scene(2,seed,0)
        chosen = candidate(obj)
        assert chosen['min_gap'] >= .32
        assert chosen['peak_v'] <= .500001
        assert chosen['peak_w'] <= 1.9
        route = reference(obj)
        assert abs(route[40][1])>=.75
        assert np.allclose(route[0],LINE[0]) and np.allclose(route[-1],LINE[-1])


def test_no_bypass_when_blocked_or_no_need():
    assert candidate(scene(7,301,0)) is None
    assert reference(scene(7,301,0)) is None
    for s in [1,3,4,5,6]:
        assert reference(scene(s,301,0)) == LINE


def test_blockage_stays_held_without_sending_new_path():
    from hybrid import Adapter
    a = Adapter()
    assert a(None,scene(7,301,0),0) is None
    assert a(None,[],3) is None
