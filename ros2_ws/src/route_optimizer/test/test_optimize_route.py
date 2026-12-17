"""C's service callback with the generated OptimizeRoute messages."""
import pytest

from logistics_msgs.msg import TaskStep
from logistics_msgs.srv import OptimizeRoute
from route_optimizer.mock_costs import COST_REVISION
from route_optimizer.node import optimize_route


def request_for_pair():
    load = TaskStep(job_id="bag", step_id="pick", waypoint_id="B", kind=TaskStep.PICKUP)
    unload = TaskStep(job_id="bag", step_id="drop", waypoint_id="A", kind=TaskStep.DROPOFF,
                      prerequisite_ids=["pick"])
    return OptimizeRoute.Request(
        request_id=7, mission_id="mission", base_version=2, cost_revision=COST_REVISION,
        start_waypoint_id="HOME", pending_steps=[load, unload],
    )


@pytest.mark.parametrize("limit", [0, 1])
def test_missing_pickup_prerequisite_is_not_a_cheaper_route(limit):
    request = request_for_pair()
    request.pending_steps[1].prerequisite_ids.clear()
    result = optimize_route(request, OptimizeRoute.Response(), max_payload_bags=limit)
    assert not result.success and result.failure_reason
    assert not result.ordered_step_ids


@pytest.mark.parametrize("limit", [0, 1])
@pytest.mark.parametrize("current", [False, True])
def test_replan_from_protected_or_completed_pickup(limit, current):
    request = request_for_pair()
    request.pending_steps = request.pending_steps[1:]
    request.start_waypoint_id = "B"
    if current:
        request.current_step_id = "pick"
    else:
        request.completed_step_ids = ["pick"]
    result = optimize_route(request, OptimizeRoute.Response(), max_payload_bags=limit)
    assert result.success and result.ordered_step_ids == ["drop"]
    assert result.estimated_distance_m == 3.0


@pytest.mark.parametrize("distance", [1e308, 10**308, 10**309, True],
                         ids=["float", "integer", "oversized", "boolean"])
def test_nonfinite_total_is_not_a_successful_route(distance):
    costs = {("HOME", "B"): distance, ("B", "A"): distance}
    result = optimize_route(request_for_pair(), OptimizeRoute.Response(), costs=costs)
    assert not result.success and result.failure_reason
    assert not result.ordered_step_ids


@pytest.mark.parametrize("limit", [0, 1])
def test_pickup_without_remaining_dropoff_is_not_a_complete_mission(limit):
    request = request_for_pair()
    request.pending_steps = request.pending_steps[:1]
    result = optimize_route(request, OptimizeRoute.Response(), max_payload_bags=limit)
    assert not result.success and result.failure_reason
    assert not result.ordered_step_ids
