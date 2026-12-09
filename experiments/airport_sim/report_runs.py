"""Reconcile both five-order SIM runs with the planner snapshot and Gazebo traces."""

import argparse
import csv
import json
import math
import re
from collections import Counter
from pathlib import Path

from compare_orders import EXTRA_ORDER, INITIAL_ORDERS, comparison
from route_optimizer.cost_snapshot import load_snapshot
from route_optimizer.planner import segment_cost


def require(condition, message):
    if not condition:
        raise ValueError(message)


def full_step(short):
    kind = "pickup" if short[0] == "P" else "drop"
    return f"job-{short[1:]}-{kind}"


def audit(summary, trace, snapshot, dispatch_log, expected_steps=None, *,
          orders=(*INITIAL_ORDERS, EXTRA_ORDER), limit=4):
    revision, _, costs = load_snapshot(snapshot)
    cost_document = json.loads(snapshot.read_text())
    require(cost_document["cost_revision"] == revision, "Cost snapshot changed during audit")
    waypoints = cost_document["metadata"]["waypoints"]
    run = json.loads(summary.read_text())
    goals = run["goals"]
    require(run["mission_status"] == "completed" and revision == run["cost_revision"],
            "Mission or cost revision mismatch")
    require(run["dynamic_order_injected"] and run["final_plan_version"] == 2, "Missing replan")
    steps = [g["step"] for g in goals]
    required_steps = [full_step(f"{kind}{n}") for n in range(1, len(orders) + 1)
                      for kind in ("P", "D")]
    require(steps[-1:] == [None] and Counter(steps[:-1]) == Counter(required_steps),
            "Expected each job step and one final HOME goal")
    if expected_steps is not None:
        require(steps[:-1] == expected_steps, "Executed steps differ from expected route")
    ids = [g["uuid"] for g in goals]
    log = dispatch_log.read_text()
    sent = re.findall(r"\[SEND\] ([0-9a-f]{32}) → waypoint (\S+)", log)
    require(len(set(ids)) == len(goals) and sent == [(g["uuid"], g["waypoint"]) for g in goals],
            "D dispatch order, UUID or waypoint differs from mission")
    successes = re.findall(r"\[(?:LATE-)?RESULT\] ([0-9a-f]{32}) → (\w+)", log)
    require(successes == [(uid, "SUCCEEDED") for uid in ids], "D terminal results differ from mission")
    positions = {}
    max_gap_ns = 0
    with trace.open() as stream:
        for row in csv.DictReader(stream):
            stamp = int(row["stamp_ns"])
            if positions:
                gap_ns = stamp - previous_stamp
                require(0 < gap_ns <= 250_000_000, "World trace gap")
                max_gap_ns = max(max_gap_ns, gap_ns)
            previous_stamp = stamp
            positions[stamp] = (float(row["x_m"]), float(row["y_m"]))
    require(len(positions) == run["world_samples"], "World sample count mismatch")
    max_gap_s = max_gap_ns / 1e9
    require(math.isclose(run["max_sample_gap_s"], max_gap_s, abs_tol=1e-9), "World sample interval mismatch")
    stamps = list(positions)
    by_stamp = {stamp: index for index, stamp in enumerate(stamps)}
    previous, onboard = "HOME", set()
    peak = 0
    values = {k: 0.0 for k in ("planned_m", "planned_empty_m", "sim_driven_m", "sim_empty_m")}
    first_delivery = next(i for i, g in enumerate(goals) if g["step"].endswith("-drop"))
    injection = run["injection"]
    g = goals[first_delivery]
    require(injection["candidate_after_handoff"] == steps[first_delivery + 1:-1],
            "Executed suffix differs from the candidate pending at first delivery")
    stamp = injection["sim_stamp_ns"]
    require(stamp in positions and g["start_ns"] in positions and g["start_ns"] < stamp < g["end_ns"]
            and (injection["uuid"], injection["step"], injection["waypoint"]) ==
                (g["uuid"], g["step"], g["waypoint"]), "Injection leg or timestamp differs from trace")
    displacement = math.dist(positions[g["start_ns"]], positions[stamp])
    require(displacement >= 0.50 and math.dist(injection["at_xy"], positions[stamp]) <= 1e-8
            and math.isclose(displacement, injection["displacement_m"], abs_tol=1e-8),
            "Order injection position or displacement differs from trace")
    for i, g in enumerate(goals):
        step = g["step"]
        require(g["plan_version_at_dispatch"] == (1 if i <= first_delivery else 2), "Version changed early")
        require(g["start_ns"] in positions and g["end_ns"] in positions and g["end_ns"] >= g["start_ns"],
                "Goal interval missing or out of order in trace")
        endpoint = positions[g["end_ns"]]
        target = waypoints[g["waypoint"]]
        error = math.dist(endpoint, (target["x"], target["y"]))
        require(g["nav2"] == "SUCCEEDED" and error <= 0.40
                and math.dist(endpoint, g["world_xy"]) <= 1e-8
                and math.isclose(error, g["world_error_m"], abs_tol=1e-8),
                "Arrival position or error differs from Gazebo trace and cost snapshot")
        require(set(g["bags_at_departure"]) == onboard and previous == g["from"], "Leg start mismatch")
        if i:
            require(g["start_ns"] == goals[i-1]["end_ns"], "Non-contiguous trace")
        start, end = by_stamp[g["start_ns"]], by_stamp[g["end_ns"]]
        distance = sum(math.dist(positions[stamps[n-1]], positions[stamps[n]]) for n in range(start+1,end+1))
        planned = segment_cost(costs, previous, g["waypoint"])
        require(math.isclose(distance, g["sim_driven_m"], abs_tol=1e-8)
                and math.isclose(planned, g["planned_m"], abs_tol=1e-8), "Leg distance mismatch")
        values["planned_m"] += planned
        values["sim_driven_m"] += distance
        if not onboard:
            values["planned_empty_m"] += planned
            values["sim_empty_m"] += distance
        if step:
            _, number, kind = step.split("-")
            job = f"job-{number}"
            wp = orders[int(number)-1][0 if kind == "pickup" else 1]
            require(g["waypoint"] == wp and g["handoff"] == "accepted", "Wrong bag or handoff")
            if kind == "pickup":
                require(job not in onboard and len(onboard) < limit, "Capacity or duplicate pickup")
                onboard.add(job)
            else:
                onboard.remove(job)
            peak = max(peak, len(onboard))
        else:
            require(g["waypoint"] == "HOME" and not onboard, "HOME with outstanding baggage")
        previous = g["waypoint"]
    for key, value in values.items():
        require(math.isclose(run[key], value, abs_tol=1e-8), f"Total mismatch in {key}")
    require(peak == run["max_simultaneous_virtual_bags"], "Peak load mismatch")
    return {**values, "peak_bags": peak, "goals": len(goals), "accepted_handoffs": len(goals)-1,
            "world_samples": len(stamps), "max_pose_gap_s": max_gap_s,
            "home_error_m": goals[-1]["world_error_m"], "injected_on": injection["waypoint"],
            "visited": ["HOME"] + [g["waypoint"] for g in goals]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    root = parser.parse_args().directory
    snapshot = root / "cost_snapshot.json"
    result = comparison(snapshot)
    optimized = result["dynamic_from_first_delivery_handoff"]
    sequences = {"optimized": [*optimized["completed"], *optimized["replan"]["order"]],
                 "fifo": [kind+str(i) for i in range(1,6) for kind in ("P","D")]}
    results = {"cost_revision": result["cost_revision"]}
    for name, short_steps in sequences.items():
        results[name] = audit(root/f"{name}.json", root/f"{name}.trajectory.csv", snapshot,
                              root/("opt.d.log" if name == "optimized" else "fifo.d.log"),
                              [full_step(s) for s in short_steps])
    print(json.dumps(results, indent=2))


if __name__ == "__main__":
    main()
