import numpy as np

from replan import StopAndPlan, bypass
from study import LINE, scene


def test_stop_first_then_attempt_once():
    obj = scene(8,301,2)
    plan = StopAndPlan()
    assert plan((0,)*5,[],0) == LINE
    assert plan((.96,0,0,.5,0),obj,2) is None
    a = plan((1.,0,0,0,0),obj,2.2)
    assert a and np.allclose(a[0],(1.,0,0)) and np.allclose(a[-1],LINE[-1])
    assert plan((1.,0,0,0,0),obj,2.25) == []


def test_late_or_missing_observation_holds():
    obj = scene(8,301,2)
    assert bypass(1.8,obj[0]) is None
    plan = StopAndPlan()
    plan((0,)*5,[],0)
    assert plan((1.,0,0,.5,0),obj,2) is None
    assert plan((1.,0,0,0,0),[],2.2) is None
    assert plan((1.,0,0,0,0),obj,2.3) is None
