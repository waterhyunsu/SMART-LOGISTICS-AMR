from frenet import evaluate, select


def test_centreline_and_speed_constraint():
    assert select("clear")["offset"] == 0
    assert evaluate("clear", 13, 0)["reason"] == "motion"
    assert select("clear")["duration"] == 15


def test_static_and_moving_cases():
    for scene in ("bag", "crossing"):
        assert evaluate(scene, 15, 0)["reason"] == "obstacle"
        choice = select(scene)
        assert choice["gap"] >= (0.18 if scene == "bag" else 0.28)
        assert choice["speed"] <= .500001
    assert abs(select("bag")["offset"]) > 0
    assert select("crossing")["duration"] > 15


def test_no_valid_candidate_or_observation():
    assert select("blocked") is None
    assert select("unknown") is None


def test_crossing_prediction_one_second_late():
    choice = select("crossing")
    delayed = evaluate("crossing", choice["duration"], choice["offset"], lag=1)
    assert delayed["gap"] < .28
    assert delayed["reason"] == "obstacle"
