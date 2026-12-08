import pytest
from metrics import errors, distance


def test_segment_interior_end_and_repeated_waypoint():
    route = [[0, 0], [2, 0], [2, 0], [2, 1]]
    assert errors([[1, 0], [1, .3], [2, 2]], route) == pytest.approx([0, .3, 1])
    assert distance(route) == pytest.approx(3)


def test_stop_and_clock():
    from metrics import pauses
    assert pauses([0, .5, 1, 1.5, 2], [True, True, True, False, True]) == 1
    assert pauses([0, .5, 1], [True, False, True]) == 0


def test_static_clearance_and_reference():
    from frenet import map_gap
    assert map_gap([[3.5, -.3]])[0] == pytest.approx(.28)
