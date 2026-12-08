from analysis import summarize, jerk
import numpy as np


def test_linear_ramp_and_quadratic():
    t = np.arange(150)*.05
    assert jerk(t).max() < 1e-8
    assert np.allclose(jerk(t*t),2)


def test_contact_is_not_an_arrival():
    row = [[i*.05, 0,0,0,0,0,0,0,3,0,20000,i*.001,.01,None,0,0,1,0,0]
           for i in range(10)]
    m = summarize(dict(samples=row,reason='contact',s=3,seed=300,profile='fake',sha='test'))
    assert m['contact'] == 1 and not m['goal'] and m['guard'] == 1
