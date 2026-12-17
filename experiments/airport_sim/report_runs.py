"""Reconcile airport mission evidence against D events, planner costs and Gazebo traces."""

import argparse
import csv
import json
import math
import re
from collections import Counter
from pathlib import Path

from compare_orders import EXTRA_ORDER, INITIAL_ORDERS, SCENARIOS, comparison
from route_optimizer.cost_snapshot import load_snapshot
from route_optimizer.planner import segment_cost


def require(condition, message):
    if not condition:
        raise ValueError(message)


def full_step(short):
    kind = "pickup" if short[0] == "P" else "drop"
    return f"job-{short[1:]}-{kind}"


def dispatch_events(path):
    events = []
    for kind, payload in re.findall(r"\[(SEND|CANCEL|(?:LATE-)?RESULT)\] ([^\n]*)", path.read_text()):
        if kind == "CANCEL":
            match = re.fullmatch(r"([0-9a-f]{32}) (취소 요청)", payload)
        elif kind == "SEND":
            match = re.fullmatch(r"([0-9a-f]{32}) → (waypoint \S+)(?: .*)?", payload)
        else:
            if payload.endswith(" → CANCELED controller stop unconfirmed"):
                payload = payload.removesuffix(" controller stop unconfirmed")
            match = re.fullmatch(r"([0-9a-f]{32}) → (\w+)", payload)
        require(match, f"Unrecognized D {kind} event: {payload}")
        events.append((kind.removeprefix("LATE-"), *match.groups()))
    return events


def audit(summary, trace, snapshot, dispatch_log, expected_steps=None, *,
          orders=(*INITIAL_ORDERS, EXTRA_ORDER), limit=4, require_handoff_versions=False, require_slots=False,
          expected_initial=None):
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
    expected_events = []
    for g in goals:
        expected_events.extend((("SEND", g["uuid"], "waypoint " + g["waypoint"]),
                                ("RESULT", g["uuid"], "SUCCEEDED")))
    require(len(set(ids)) == len(goals) and dispatch_events(dispatch_log) == expected_events,
            "D sends and terminal results do not match the sequential mission")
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
    home = waypoints["HOME"]
    start = goals[0]["start_ns"]
    require(start in positions and math.dist(positions[start], (home["x"], home["y"])) <= 0.25,
            "First measured leg must start at HOME")
    require(stamps[-1] == goals[-1]["end_ns"], "World trace extends beyond the final HOME goal")
    previous, onboard = "HOME", set()
    peak = 0
    values = {k: 0.0 for k in ("planned_m", "planned_empty_m", "sim_driven_m", "sim_empty_m")}
    first_delivery = next(i for i, g in enumerate(goals) if g["step"].endswith("-drop"))
    initial = run["initial_order"]
    require(Counter(initial) == Counter(required_steps[:-2]), "Initial plan does not cover initial orders")
    # Also check the suffix that was replaced at the first delivery.
    initial_load = set()
    for step in initial:
        job, kind = step.rsplit("-", 1)
        if kind == "pickup":
            require(len(initial_load) < limit, "Initial plan exceeds bag capacity")
            initial_load.add(job)
        else:
            require(job in initial_load, "Initial plan delivers before pickup")
            initial_load.remove(job)
    if expected_initial is not None:
        require(initial == expected_initial, "Initial plan differs from the cost-table comparison")
    require(initial[:first_delivery + 1] == steps[:first_delivery + 1],
            "Executed prefix differs from initial plan")
    version_fields = ("plan_version_before_handoff", "plan_version_after_handoff")
    check_versions = require_handoff_versions or any(key in g for g in goals for key in version_fields)
    has_slots = require_slots or any("slot" in g or "slots_after" in g for g in goals)
    slots = [None, None]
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
        require(Counter(g["bags_at_departure"]) == Counter(onboard) and previous == g["from"], "Leg start mismatch")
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
            if check_versions:
                expected_before = g["plan_version_at_dispatch"]
                expected_after = expected_before + int(i == first_delivery)
                require((g.get(version_fields[0]), g.get(version_fields[1])) == (expected_before, expected_after),
                        "Plan versions at handoff do not match the deferred replan")
            _, number, kind = step.split("-")
            job = f"job-{number}"
            wp = orders[int(number)-1][0 if kind == "pickup" else 1]
            require(g["waypoint"] == wp and g["handoff"] == "accepted", "Wrong bag or handoff")
            if kind == "pickup":
                require(job not in onboard and len(onboard) < limit, "Capacity or duplicate pickup")
                onboard.add(job)
            else:
                require(job in onboard, "Delivery before pickup")
                onboard.remove(job)
            if has_slots:
                occupant = None if kind == "pickup" else job
                require(occupant in slots, "No matching slot for handoff")
                target_slot = slots.index(occupant)
                slots[target_slot] = job if kind == "pickup" else None
                require(type(g.get("slot")) is int and g["slot"] == target_slot + 1
                        and g.get("slots_after") == slots, "Recorded slot handoff differs from bag placement")
            peak = max(peak, len(onboard))
        else:
            require(g["waypoint"] == "HOME" and not onboard, "HOME with outstanding baggage")
            require(not any(key in g for key in ("handoff", "slot", "slots_after", *version_fields)),
                    "Unexpected baggage handoff on the final HOME return")
        previous = g["waypoint"]
    for key, value in values.items():
        require(math.isclose(run[key], value, abs_tol=1e-8), f"Total mismatch in {key}")
    require(peak == run["max_simultaneous_virtual_bags"], "Peak load mismatch")
    if check_versions:
        delivery = goals[first_delivery]
        values["replan_handoff"] = {"step": delivery["step"], "waypoint": delivery["waypoint"],
                                    "before": delivery[version_fields[0]], "after": delivery[version_fields[1]]}
    return {**values, "peak_bags": peak, "goals": len(goals), "accepted_handoffs": len(goals)-1,
            "world_samples": len(stamps), "max_pose_gap_s": max_gap_s,
            "home_error_m": goals[-1]["world_error_m"], "injected_on": injection["waypoint"],
            "visited": ["HOME"] + [g["waypoint"] for g in goals]}


def audit_multi_trial(root, name, plan, *, require_handoff_versions=False):
    initial = plan["initial_from_home"][name]["order"]
    if name == "optimized":
        replanned = plan["dynamic_from_first_delivery_handoff"]
        order = [*replanned["completed"], *replanned["replan"]["order"]]
        log = "opt.d.log"
    else:
        order = [*initial, "P5", "D5"]
        log = "fifo.d.log"
    return audit(root / f"{name}.json", root / f"{name}.trajectory.csv", root / "cost_snapshot.json",
                 root / log, [full_step(s) for s in order], expected_initial=[full_step(s) for s in initial],
                 require_handoff_versions=require_handoff_versions)


def planar_pose(pose):
    """Gazebo ground-truth x, y and heading. Invalid orientations cannot establish a stop."""
    q = pose.orientation
    norm = math.hypot(q.x, q.y, q.z, q.w)
    yaw = math.nan
    if math.isclose(norm, 1., abs_tol=.001):
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         norm * norm - 2 * (q.y * q.y + q.z * q.z))
    return pose.position.x, pose.position.y, yaw


def stationary_window(points):
    require(len(points) >= 10, 'Missing stationary odometry')
    duration_ns = points[-1][0] - points[0][0]
    gaps = [b[0] - a[0] for a, b in zip(points, points[1:])]
    require(duration_ns >= 2_000_000_000 and min(gaps) > 0 and max(gaps) <= 250_000_000,
            'Stationary odometry is incomplete or out of order')
    offsets = [math.dist(p[:2], points[0][1][:2]) for _, p in points]
    require(all(d < .02 for d in offsets), 'Robot moved or odometry is invalid')
    result = dict(samples=len(points), duration_s=duration_ns / 1e9, max_gap_s=max(gaps) / 1e9,
                  max_drift_m=max(offsets))
    if any(len(p) != 2 for _, p in points):
        require(all(len(p) == 3 and math.isfinite(p[2]) for _, p in points),
                "Incomplete stationary heading")
        yaw0 = points[0][1][2]
        yaw_delta = max(abs(math.remainder(p[2] - yaw0, math.tau)) for _, p in points)
        require(yaw_delta < math.radians(1.), "Robot rotated during stationary window")
        result["max_yaw_drift_rad"] = yaw_delta
    return result


def world_samples(path):
    with path.open() as stream:
        rows = csv.DictReader(stream)
        require(rows.fieldnames and {"stamp_ns", "x_m", "y_m"} <= set(rows.fieldnames),
                "Missing world pose columns")
        columns = ("x_m", "y_m", "yaw_rad") if "yaw_rad" in rows.fieldnames else ("x_m", "y_m")
        return [(int(row["stamp_ns"]), tuple(float(row[name]) for name in columns)) for row in rows]


def bag_loss_motion(root, evidence, stationary, trace):
    require(trace.is_file(), "Missing bag loss trajectory")
    snapshot = root / "cost_snapshot.json"
    revision, _, _ = load_snapshot(snapshot)
    require(evidence.get("cost_revision") == revision, "Bag loss cost revision mismatch")
    waypoints = json.loads(snapshot.read_text())["metadata"]["waypoints"]
    samples = world_samples(trace)
    require(samples and all(math.isfinite(coord) for _, xy in samples for coord in xy),
            "Invalid bag loss trajectory coordinates")
    require(all(0 < b[0] - a[0] <= 250_000_000 for a, b in zip(samples, samples[1:])),
            "Bag loss trajectory gap or timestamps out of order")

    arrivals = evidence.get("arrival_stamps_ns", {})
    require(isinstance(arrivals, dict) and set(arrivals) == {"S4", "G8", "HOME"},
            "Missing arrival timestamps")
    loss = evidence.get("loss_stamp_ns")
    positions = dict(samples)
    require(all(type(s) is int and s in positions for s in (*arrivals.values(), loss)),
            "Missing bag loss or arrival sample")
    # Current recordings mark the exact post-handoff sample used to trigger loss.
    if "departure_stamp_ns" in evidence:
        departure = evidence["departure_stamp_ns"]
        require(type(departure) is int and departure in positions and arrivals["S4"] <= departure < loss,
                "Invalid G8 departure sample")
        require(math.dist(positions[departure][:2], positions[loss][:2]) >= .5,
                "Insufficient displacement before bag loss")
    begin, end = stationary[0][0], stationary[-1][0]
    require(samples[0][0] == arrivals["S4"] < loss and begin - loss >= 2_000_000_000
            and end < arrivals["G8"] < arrivals["HOME"] == samples[-1][0],
            "Bag loss and arrival timestamps out of sequence")
    require([point for point in samples if begin <= point[0] <= end] == stationary,
            "Stationary samples differ from full trajectory")
    for target, stamp in arrivals.items():
        wp = waypoints[target]
        error = math.dist(positions[stamp][:2], (wp["x"], wp["y"]))
        require(error <= .40 and math.isclose(error, evidence["world_errors_m"][target], abs_tol=1e-8),
                f"Bag loss arrival differs from world trajectory at {target}")
    approach = [xy[:2] for stamp, xy in samples if loss <= stamp <= begin]
    return {"arrival_check": "world_trajectory", "loss_to_window_start_s": (begin - loss) / 1e9,
            "loss_to_window_start_m": sum(math.dist(a, b) for a, b in zip(approach, approach[1:]))}


def audit_owned_stop(root, evidence, trajectory, policy="slot-stop"):
    from motion_ownership import MOTION_KEY, reserved_motion, split_motion_key

    parent, replacement = evidence["ids"][1:3]
    ledger = root / "follow-ownership"
    directory = ledger / parent
    require((directory / "closed").is_file(), "Canceled parent not sealed")
    record = json.loads((ledger / replacement / "release.json").read_text())
    require(record["replacement"] == replacement and set(record["parents"]) == {parent},
            "Stop release belongs to another attempt")
    proof = record["parents"][parent]
    reserved = reserved_motion(directory)
    launch = (root / f"{policy}.launch.log").read_text()
    issued = re.findall(rf"MOVEIT_BT_SEND {parent} ({MOTION_KEY})\b", launch)
    require(reserved and set(issued) == reserved == set(proof["children"])
            and len(issued) == len(reserved), "Controller goal ownership differs from sender")
    checked = record["checked_steady"]
    seen = {}
    replacement_seen = None
    last_change_sim_ns = 0
    with (root / f"{policy}.actions.csv").open() as stream:
        for row in csv.DictReader(stream):
            received = float(row["received_steady"])
            key = row["action"], row["uuid"]
            if key == ("navigate_to_pose", replacement) and replacement_seen is None:
                replacement_seen = received
            if received <= checked:
                seen[key] = int(row["status"])
                last_change_sim_ns = max(last_change_sim_ns, int(row["observed_sim_ns"]))
    require(seen.get(("navigate_to_pose", parent)) == 5 and replacement_seen is not None and
            checked < replacement_seen, "Parent cancellation and replacement do not bracket release")
    require(all(seen.get(split_motion_key(child)) == state for child, state in proof["children"].items())
            and all(state in (4, 5, 6) for state in seen.values()),
            "Controller terminal state not corroborated by observer")
    points = [(stamp, tuple(pose)) for stamp, pose in proof["positions"]]
    measured = stationary_window(points)
    if "not_before_sim_ns" in proof:
        require(0 < proof["not_before_sim_ns"] <= points[0][0],
                "Stop observation predates the dispatcher's terminal observation")
    require("max_yaw_drift_rad" in measured and
            0 <= checked - proof["last_received"] <= .25 and
            0 <= record["checked_sim_ns"] - points[-1][0] <= 250_000_000,
            "Missing or stale stop observation at release")
    require(points[0][0] > evidence["loss_stamp_ns"] and
            record["checked_sim_ns"] < evidence["arrival_stamps_ns"]["G8"],
            "Stop observation outside recovery interval")
    # Both observers must support two seconds after the last action transition.
    world = world_samples(trajectory)
    begin = max(last_change_sim_ns, points[0][0])
    corroborated = stationary_window([p for p in world if begin <= p[0] <= points[-1][0]])
    independent = dict(world)
    require(all(independent.get(stamp) == pose for stamp, pose in points),
            "Release poses differ from independent Gazebo observations")
    return dict(parent=parent, replacement=replacement, children=len(issued), stationary=measured,
                corroborated_stationary_s=corroborated["duration_s"])


def audit_bag_loss(root, require_trace, policy="slot-stop"):
    evidence = json.loads((root / f"{policy}.json").read_text())
    if policy == "one-bag-stop":
        require_trace = True  # No legacy one-bag trials predate trajectory and ownership verification.
        require(type(evidence.get("limit")) is int and evidence["limit"] == 1
                and evidence.get("owned_follow") is True,
                "Expected one-bag capacity and owned stop evidence")
    errors = evidence.get("world_errors_m")
    require(isinstance(errors, dict) and set(errors) == {"S4", "G8", "HOME"}
            and all(type(value) in (int, float) and 0 <= value <= .40 for value in errors.values()),
            "Missing or invalid bag loss arrival error")
    ids = evidence["ids"]
    require(len(ids) == len(set(ids)) == 4 and evidence["canceled"] == ids[1]
            and evidence["home"] == "home" and evidence["handoffs"] == 2, "Incomplete bag loss recovery")
    expected = []
    for i, (uid, waypoint) in enumerate(zip(ids, ("S4", "G8", "G8", "HOME"))):
        expected.append(("SEND", uid, "waypoint " + waypoint))
        if i == 1:
            expected.append(("CANCEL", uid, "취소 요청"))
        expected.append(("RESULT", uid, "CANCELED" if i == 1 else "SUCCEEDED"))
    require(dispatch_events(root / f"{policy}.d.log") == expected,
            "Missing or out-of-order D cancellation, retry or terminal result")
    trace = root / f"{policy}.stationary.csv"
    require(trace.is_file(), "Missing stationary odometry CSV")
    points = world_samples(trace)
    window = stationary_window(points)
    require(window == evidence["stationary_window"] and window["max_drift_m"] == evidence["max_drift_m"],
            "Stationary window summary differs from Gazebo odometry")
    trace = root / f"{policy}.trajectory.csv"
    markers = ("arrival_stamps_ns", "loss_stamp_ns", "cost_revision")
    if require_trace or trace.exists() or any(key in evidence for key in markers):
        result = {**evidence, **bag_loss_motion(root, evidence, points, trace)}
        if evidence.get("owned_follow") or (root / f"{policy}.actions.csv").exists():
            result["stop_release"] = audit_owned_stop(root, evidence, trace, policy)
        return result
    return {**evidence, "arrival_check": "summary_only"}


def audit_current_trial(root, policy, *, require_bag_loss_trace=False):
    if policy in ("slot-stop", "one-bag-stop"):
        return audit_bag_loss(root, require_bag_loss_trace, policy)
    snapshot = root / "cost_snapshot.json"
    if policy in ("fifo", "optimized"):
        return audit_multi_trial(root, policy, comparison(snapshot), require_handoff_versions=True)
    initial, extra = SCENARIOS[policy]
    two_slots = policy == "two-slots"
    evidence = audit(root / f"{policy}.json", root / f"{policy}.trajectory.csv", snapshot,
                     root / f"{policy}.d.log", orders=(*initial, extra), limit=2 if two_slots else 1,
                     require_handoff_versions=True, require_slots=two_slots)
    require(not two_slots or evidence["peak_bags"] == 2, "Both slots must be occupied together during this trial")
    return evidence


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--policy", choices=("one-bag", "two-slots", "fifo", "optimized", "slot-stop", "one-bag-stop"),
                        help="Recheck one current trial against its recorded evidence")
    args = parser.parse_args()
    root = args.directory
    if args.policy:
        print(json.dumps(audit_current_trial(root, args.policy), indent=2))
        return
    plan = comparison(root / "cost_snapshot.json")
    results = {"cost_revision": plan["cost_revision"]}
    for name in ("optimized", "fifo"):
        results[name] = audit_multi_trial(root, name, plan)
    print(json.dumps(results, indent=2))


if __name__ == "__main__":
    main()
