"""Pure Python planning over a directed cost snapshot."""

from itertools import pairwise, permutations
from math import isfinite
from sys import float_info


class RouteUnavailable(ValueError):
    """No feasible route exists for the requested steps."""


def segment_cost(costs, start, end):
    distance = costs.get((start, end))
    if type(distance) not in (int, float) or not 0 <= distance <= float_info.max:
        raise RouteUnavailable(f"Missing cost: {start} -> {end}")
    return distance


def total_distance(order, waypoints, costs, start, end=None):
    route = [start, *(waypoints[step] for step in order)]
    if end is not None:
        route.append(end)
    distance = sum((segment_cost(costs, a, b) for a, b in pairwise(route)), 0.0)
    if not isfinite(distance):
        raise RouteUnavailable("Non-finite route distance")
    return distance


def valid_orders(waypoints, prerequisites, satisfied=()):
    # The completed history is common to all permutations and can be large.
    completed = set(satisfied)
    remaining = {step: set(prerequisites.get(step, ())) - completed for step in waypoints}
    for order in permutations(remaining):
        seen = set()
        for step in order:
            if not seen.issuperset(remaining[step]):
                break
            seen.add(step)
        else:
            yield order


def build_order(waypoints, prerequisites, costs, start, *, greedy, satisfied=()):
    pending = list(waypoints)
    seen = set(satisfied)
    order = []

    while pending:
        candidates = []
        for step in pending:
            if not seen.issuperset(prerequisites.get(step, ())):
                continue
            try:
                distance = segment_cost(costs, start, waypoints[step])
            except RouteUnavailable:
                continue
            candidates.append((step, distance))

        if not candidates:
            raise RouteUnavailable("No reachable route")

        if greedy:
            chosen = min(candidates, key=lambda candidate: candidate[1])
        else:
            chosen = candidates[0]

        step = chosen[0]
        order.append(step)
        pending.remove(step)
        seen.add(step)
        start = waypoints[step]

    return tuple(order)


def find_best_order(
    waypoints,
    prerequisites,
    costs,
    start,
    *,
    satisfied=(),
    end=None,
    order_allowed=None,
    return_to=None,
):
    """Minimize through end, checking any separate return only for feasibility."""
    best = None
    admissible = False
    blocked_return = False
    for order in valid_orders(waypoints, prerequisites, satisfied):
        if order_allowed is not None and not order_allowed(order):
            continue

        admissible = True
        try:
            distance = total_distance(order, waypoints, costs, start, end)
        except RouteUnavailable:
            continue

        if return_to is not None:
            last = end if end is not None else (waypoints[order[-1]] if order else start)
            if last != return_to:
                try:
                    segment_cost(costs, last, return_to)
                except RouteUnavailable:
                    blocked_return = True
                    continue

        if best is None or distance < best[1]:
            best = order, distance

    if best is None:
        if blocked_return:
            raise RouteUnavailable(f"No reachable route with a separate return to {return_to}")
        if order_allowed is not None and not admissible:
            raise RouteUnavailable("No reachable route satisfying payload capacity")
        raise RouteUnavailable("No reachable route")

    return best
