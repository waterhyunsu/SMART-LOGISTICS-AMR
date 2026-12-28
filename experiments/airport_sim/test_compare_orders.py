"""Pin loaded/empty distance accounting and the separate HOME leg."""

from itertools import product

import compare_orders
from compare_orders import planned_distances


def test_home_and_empty_legs_are_counted_separately():
    steps = {"P1": "S1", "D1": "G1", "P2": "S2", "D2": "G2"}
    costs = {("HOME", "S1"): 1, ("S1", "G1"): 2, ("G1", "S2"): 3,
             ("S2", "G2"): 4, ("G2", "HOME"): 5}
    summary = planned_distances(tuple(steps), steps, costs, start="HOME")
    assert summary == {"to_last_task_m": 10, "return_home_m": 5,
                       "with_home_m": 15, "empty_with_home_m": 9,
                       "max_simultaneous_virtual_bags": 1}

def test_both_orders_avoid_a_one_way_dead_end(monkeypatch):
    # Ending at G1 is cheapest if the solver ignores the separate HOME leg.
    points = {"HOME"}
    for pair in (*compare_orders.INITIAL_ORDERS, compare_orders.EXTRA_ORDER):
        points.update(pair)
    costs = {(a, b): 0 if a == b else 50 if a == "G1" else 1
             for a, b in product(points, repeat=2)}
    del costs["G1", "HOME"]
    monkeypatch.setattr(compare_orders, "load_snapshot", lambda _: ("test", points, costs))

    report = compare_orders.comparison(None)
    initial = report["initial_from_home"]["optimized"]
    dynamic = report["dynamic_from_first_delivery_handoff"]["replan"]
    for result in (initial, dynamic):
        assert "D2" in result["order"] and result["order"][-1] != "D2"
        assert result["return_home_m"] == 1
        assert result["with_home_m"] == result["to_last_task_m"] + 1
