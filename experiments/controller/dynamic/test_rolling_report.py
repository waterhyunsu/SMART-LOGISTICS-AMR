import pytest
from rolling_report import interval, decision


def test_paired_and_stage_limit():
    assert interval([2.0] * 12) == (2.0, 0.0)
    assert interval([-2, 2] * 6)[1] > 1
    assert decision(2, 12, 0, 0.5, 0.049) == "precise"
    assert decision(8, 12, 0, 0.5, 0.049) == "continue"
    assert decision(8, 24, 0, 0.5, 0.051) == "continue"
    assert decision(8, 24, 1, 0.5, 0.049) == "continue"
    assert decision(8, 36, 1, 0.5, 0.049) == "cap"
    assert decision(8, 24, 0, 0.5, 0.049) == "precise"
    with pytest.raises(ValueError):
        decision(8, 23, 0, 0.5, 0.04)


def test_observation_is_separate_from_path_selection():
    from rolling_figures import classify

    assert classify(None, None, False) == "unseen"
    assert classify(3.2, 2.1, False) == "later"
    assert classify(2.1, 2.1, False) == "rejected"
    assert classify(2.1, 2.1, True) == "early"
