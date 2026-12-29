"""OptimizeRoute server backed by a saved cost snapshot or the MOCK table."""

from functools import partial

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from logistics_msgs.msg import TaskStep
from logistics_msgs.srv import OptimizeRoute

from route_optimizer.cost_snapshot import load_snapshot
from route_optimizer.mock_costs import COST, COST_REVISION, WAYPOINTS
from route_optimizer.planner import RouteUnavailable, find_best_order


def make_capacity_check(pending_steps, satisfied, limit):
    """Build a candidate check starting just after the current handoff."""
    steps = {step.step_id: step for step in pending_steps}
    pickups = {
        step.job_id: step.step_id
        for step in pending_steps
        if step.kind == TaskStep.PICKUP
    }
    onboard = set()

    for step in pending_steps:
        if step.kind == TaskStep.PICKUP:
            continue
        if step.kind != TaskStep.DROPOFF:
            raise RouteUnavailable(f"Invalid task kind: {step.step_id}")

        pickup_id = pickups.get(step.job_id)
        if pickup_id is not None:
            if pickup_id not in step.prerequisite_ids:
                raise RouteUnavailable(
                    f"Missing pickup prerequisite: {step.step_id}"
                )
        elif satisfied.intersection(step.prerequisite_ids):
            onboard.add(step.job_id)
        else:
            raise RouteUnavailable(f"Cannot confirm pickup for job: {step.job_id}")

    def fits(order):
        loaded = onboard.copy()
        if limit and len(loaded) > limit:
            return False

        for step_id in order:
            step = steps[step_id]
            job = step.job_id

            if step.kind == TaskStep.PICKUP:
                if job in loaded or (limit and len(loaded) >= limit):
                    return False
                loaded.add(job)
            else:
                if job not in loaded:
                    return False
                loaded.remove(job)

        return not loaded

    return fits


def optimize_route(
    request,
    response,
    *,
    costs=COST,
    cost_revision=COST_REVISION,
    waypoint_ids=WAYPOINTS,
    max_payload_bags=0,
    return_to=None,
):
    response.request_id = request.request_id
    response.mission_id = request.mission_id
    response.base_version = request.base_version
    response.cost_revision = cost_revision
    response.method = "exhaustive"

    if request.cost_revision != cost_revision:
        response.failure_reason = f"Cost revision mismatch: expected {cost_revision}"
        return response

    satisfied = set(request.completed_step_ids)
    if request.current_step_id:
        satisfied.add(request.current_step_id)

    waypoints = {step.step_id: step.waypoint_id for step in request.pending_steps}
    if (
        len(waypoints) != len(request.pending_steps)
        or "" in waypoints
        or satisfied.intersection(waypoints)
    ):
        response.failure_reason = "Invalid, duplicate, or already satisfied pending step"
        return response

    if request.start_waypoint_id not in waypoint_ids:
        response.failure_reason = "No reachable route: unknown start waypoint"
        return response

    # Factorial search is intended for small missions.
    if len(waypoints) > 8:
        response.failure_reason = "Exhaustive search supports at most eight pending steps"
        return response

    prerequisites = {
        step.step_id: step.prerequisite_ids for step in request.pending_steps
    }

    try:
        # Pickup and delivery still apply when the capacity limit is disabled.
        order_allowed = make_capacity_check(
            request.pending_steps, satisfied, max_payload_bags
        )

        order, distance = find_best_order(
            waypoints,
            prerequisites,
            costs,
            request.start_waypoint_id,
            satisfied=satisfied,
            order_allowed=order_allowed,
            return_to=return_to,
        )
    except RouteUnavailable as error:
        response.failure_reason = str(error)
        return response

    response.ordered_step_ids = list(order)
    response.estimated_distance_m = float(distance)
    response.success = True
    return response


def bind_service(path, max_payload_bags):
    """Bind the same HOME policy as MissionManager for a saved snapshot."""
    revision, waypoint_ids, costs = (
        load_snapshot(path) if path else (COST_REVISION, WAYPOINTS, COST)
    )
    return revision, partial(
        optimize_route,
        costs=costs,
        cost_revision=revision,
        waypoint_ids=waypoint_ids,
        max_payload_bags=max_payload_bags,
        return_to="HOME" if path else None,
    )


class RouteOptimizer(Node):
    def __init__(self):
        super().__init__("route_optimizer")

        path = self.declare_parameter("cost_snapshot_path", "").value
        max_payload_bags = self.declare_parameter(
            "max_payload_bags",
            0,
            ParameterDescriptor(read_only=True),
        ).value
        if max_payload_bags < 0:
            raise ValueError("max_payload_bags must be nonnegative")

        revision, callback = bind_service(path, max_payload_bags)
        self.service = self.create_service(OptimizeRoute, "optimize_route", callback)
        self.get_logger().info(f"Using cost revision: {revision}")


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = RouteOptimizer()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
