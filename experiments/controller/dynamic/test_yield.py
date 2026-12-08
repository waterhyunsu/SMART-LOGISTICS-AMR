from crossing import wait_for_crossing


def test_both_directions_and_clear():
    for sign in (1,-1):
        assert wait_for_crossing(0,[(1,-1*sign,.27,0.,.48*sign)])
        assert not wait_for_crossing(0,[(1,1*sign,.27,0.,.48*sign)])
    assert not wait_for_crossing(0,[(1,0,.2,0.,0.)])
