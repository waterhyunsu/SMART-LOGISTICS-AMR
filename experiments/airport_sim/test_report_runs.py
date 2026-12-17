"""Cross-check the published airport trip against independent evidence."""
import csv
import json
from pathlib import Path
from zipfile import ZipFile

import pytest

from report_runs import audit

ARCHIVE = Path(__file__).parent / "results" / "measurement_inputs.zip"


@pytest.fixture
def files(tmp_path):
    names = ["optimized.json", "optimized.trajectory.csv", "cost_snapshot.json", "opt.d.log"]
    with ZipFile(ARCHIVE) as archive:
        for name in names:
            (tmp_path / name).write_bytes(archive.read(name))
    return [tmp_path / name for name in names]


def test_saved_route_reconciles(files):
    assert audit(*files)["visited"][-1] == "HOME"


@pytest.mark.parametrize("mismatch", ["shifted_trace", "wrong_destination", "arrival_error",
                                      "injection_location", "injection_displacement", "swapped_sends", "sample_gap"])
def test_inconsistent_trip_records_fail(files, mismatch):
    summary, trace, _, log = files
    doc = json.loads(summary.read_text())
    if mismatch == "shifted_trace":
        # Translating the whole trip preserves each segment length.
        with trace.open() as source:
            rows = list(csv.DictReader(source))
        with trace.open("w", newline="") as out:
            writer = csv.DictWriter(out, fieldnames=rows[0])
            writer.writeheader()
            for row in rows:
                writer.writerow({**row, "x_m": float(row["x_m"]) + 1.0})
    elif mismatch == "wrong_destination":
        log.write_text(log.read_text().replace("→ waypoint S3 ", "→ waypoint G8 ", 1))
    elif mismatch == "swapped_sends":
        lines = log.read_text().splitlines()
        first, second = [i for i, line in enumerate(lines) if "[SEND]" in line][:2]
        lines[first], lines[second] = lines[second], lines[first]
        log.write_text("\n".join(lines))
    elif mismatch == "sample_gap":
        doc["max_sample_gap_s"] = 0.0
    elif mismatch == "arrival_error":
        doc["goals"][-1]["world_error_m"] = 0.0
    elif mismatch == "injection_location":
        doc["injection"]["at_xy"][0] += 1.0
    elif mismatch == "injection_displacement":
        doc["injection"]["displacement_m"] += 1.0
    summary.write_text(json.dumps(doc))
    with pytest.raises(ValueError):
        audit(*files)


@pytest.mark.parametrize("change", ["swapped_initial_pickups", "missing_initial_step",
                                    "extra_bag_on_departure", "applied_at_arrival", "applied_after_next_dispatch"])
def test_handoff_and_plan_evidence_matches_execution(files, change):
    summary = files[0]
    doc = json.loads(summary.read_text())
    goals = doc["goals"]
    for goal, following in zip(goals, goals[1:]):
        goal["plan_version_before_handoff"] = goal["plan_version_at_dispatch"]
        goal["plan_version_after_handoff"] = following["plan_version_at_dispatch"]
    delivery = next(goal for goal in goals if goal["step"].endswith("-drop"))
    if change == "swapped_initial_pickups":
        order = doc["initial_order"]
        order[0], order[1] = order[1], order[0]
    elif change == "missing_initial_step":
        doc["initial_order"].pop()
    elif change == "extra_bag_on_departure":
        delivery["bags_at_departure"].append(delivery["bags_at_departure"][0])
    elif change == "applied_at_arrival":
        delivery["plan_version_before_handoff"] = 2
    else:
        delivery["plan_version_after_handoff"] = 1
    summary.write_text(json.dumps(doc))
    with pytest.raises(ValueError):
        audit(*files)


@pytest.mark.parametrize("bad_slot", ["wrong_slot", "other_bag", "missing", "home_handoff"])
def test_audit_checks_recorded_slot_assignments(tmp_path, bad_slot):
    names = ["fifo.json", "fifo.trajectory.csv", "cost_snapshot.json", "fifo.d.log"]
    with ZipFile(ARCHIVE) as archive:
        for name in names:
            (tmp_path / name).write_bytes(archive.read(name))
    paths = [tmp_path / name for name in names]
    doc = json.loads(paths[0].read_text())
    for goal in doc["goals"][:-1]:
        job, kind = goal["step"].rsplit("-", 1)
        goal.update(slot=1, slots_after=[job if kind == "pickup" else None, None])
    paths[0].write_text(json.dumps(doc))
    assert audit(*paths)["peak_bags"] == 1
    handoff = doc["goals"][1]
    if bad_slot == "wrong_slot":
        handoff["slot"] = 2
    elif bad_slot == "other_bag":
        handoff["slots_after"][1] = "job-1"
    elif bad_slot == "missing":
        del handoff["slots_after"]
    else:
        doc["goals"][-1]["handoff"] = "accepted"
    paths[0].write_text(json.dumps(doc))
    with pytest.raises(ValueError):
        audit(*paths)


def test_next_send_cannot_precede_previous_nav2_result(files):
    log = files[-1]
    lines = log.read_text().splitlines()
    first_result = next(i for i, line in enumerate(lines) if "[RESULT]" in line)
    second_send = [i for i, line in enumerate(lines) if "[SEND]" in line][1]
    lines[first_result], lines[second_send] = lines[second_send], lines[first_result]
    log.write_text("\n".join(lines))
    with pytest.raises(ValueError):
        audit(*files)


def test_new_runs_require_both_versions_for_every_handoff(files):
    with pytest.raises(ValueError, match="handoff"):
        audit(*files, require_handoff_versions=True)


def test_single_policy_replay_requires_current_evidence(files, monkeypatch, capsys):
    import sys
    from report_runs import main

    summary = files[0]
    monkeypatch.setattr(sys, "argv", ["report_runs.py", str(summary.parent), "--policy", "optimized"])
    with pytest.raises(ValueError, match="handoff"):
        main()
    doc = json.loads(summary.read_text())
    for goal, following in zip(doc["goals"], doc["goals"][1:]):
        goal["plan_version_before_handoff"] = goal["plan_version_at_dispatch"]
        goal["plan_version_after_handoff"] = following["plan_version_at_dispatch"]
    summary.write_text(json.dumps(doc))
    main()
    proof = json.loads(capsys.readouterr().out)
    assert proof["replan_handoff"] == {"step": "job-2-drop", "waypoint": "G1", "before": 1, "after": 2}
    assert proof["visited"][-1] == "HOME"


@pytest.mark.parametrize("change", ["none", "lost_result", "wrong_result", "early_retry", "refused_cancel",
                                    "wrong_canceled_id", "duplicate_uuid", "false_drift", "missing_samples",
                                    "stale_summary", "intermediate_motion", "invalid_home_error", "missing_arrival"])
def test_bag_loss_audit_requires_cancel_completion_before_retry(tmp_path, change):
    from report_runs import audit_current_trial

    ids = [f"{n:032x}" for n in range(4)]
    evidence = {"ids": ids.copy(), "canceled": ids[1], "home": "home", "handoffs": 2}
    evidence["world_errors_m"] = {"S4": .1, "G8": .1, "HOME": .03}
    if change == "invalid_home_error":
        evidence["world_errors_m"]["HOME"] = 9.0
    if change == "missing_arrival":
        del evidence["world_errors_m"]["G8"]
    events = []
    for i, waypoint in enumerate(("S4", "G8", "G8", "HOME")):
        events.append(f"[SEND] {ids[i]} → waypoint {waypoint} (0, 0, 0)")
        if i == 1:
            events.append(f"[CANCEL] {ids[i]} 취소 요청")
        result = "CANCELED" if i == 1 else "SUCCEEDED"
        events.append(f"[RESULT] {ids[i]} → {result}")
    poses = [[i * 100_000_000, 1.0, 2.0] for i in range(21)]
    evidence.update(max_drift_m=0, stationary_window=dict(samples=21, duration_s=2, max_gap_s=.1, max_drift_m=0))
    if change == "false_drift":
        evidence["max_drift_m"] = 0.01
    elif change == "stale_summary":
        evidence["stationary_window"]["samples"] += 1
    elif change == "intermediate_motion":
        poses[3][2] += 0.03
    if change != "missing_samples":
        with (tmp_path / "slot-stop.stationary.csv").open("w", newline="") as stream:
            csv.writer(stream).writerows([("stamp_ns", "x_m", "y_m"), *poses])
    if change == "lost_result":
        events.pop(4)
    elif change == "wrong_result":
        events[4] = events[4].replace("CANCELED", "SUCCEEDED")
    elif change == "early_retry":
        events[4], events[5] = events[5], events[4]
    elif change == "refused_cancel":
        events[3] = events[3].replace("취소 요청", "취소 불가 (state=PENDING)")
    elif change == "wrong_canceled_id":
        evidence["canceled"] = ids[2]
    elif change == "duplicate_uuid":
        evidence["ids"][2] = ids[1]
        events = [line.replace(ids[2], ids[1]) for line in events]
    (tmp_path / "slot-stop.json").write_text(json.dumps(evidence))
    (tmp_path / "slot-stop.d.log").write_text("\n".join(events))
    if change == "none":
        assert audit_current_trial(tmp_path, "slot-stop") == {**evidence, "arrival_check": "summary_only"}
        with pytest.raises(ValueError):
            audit_current_trial(tmp_path, "slot-stop", require_bag_loss_trace=True)
        # Only legacy slot-stop recordings may fall back to a summary.
        for suffix in ("stationary.csv", "d.log"):
            (tmp_path / f"one-bag-stop.{suffix}").write_bytes((tmp_path / f"slot-stop.{suffix}").read_bytes())
        (tmp_path / "one-bag-stop.json").write_text(json.dumps(dict(evidence, limit=1, owned_follow=True)))
        with pytest.raises(ValueError, match="Missing bag loss trajectory"):
            audit_current_trial(tmp_path, "one-bag-stop")
    else:
        with pytest.raises(ValueError):
            audit_current_trial(tmp_path, "slot-stop")


def test_first_leg_cannot_omit_motion_after_leaving_home(files):
    import math

    summary, trace, _, _ = files
    doc = json.loads(summary.read_text())
    first = doc["goals"][0]
    with trace.open() as stream:
        points = [(int(row["stamp_ns"]), (float(row["x_m"]), float(row["y_m"])))
                  for row in csv.DictReader(stream) if int(row["stamp_ns"]) >= first["start_ns"]]
    # A recorder starting its distance counter late would still agree with the
    # shortened trace interval, arrival position and every subsequent handoff.
    cutoff = next(i for i, (_, xy) in enumerate(points) if math.dist(xy, (0, 0)) > 1.0)
    missing = sum(math.dist(a[1], b[1]) for a, b in zip(points[:cutoff], points[1:cutoff + 1]))
    first["start_ns"] = points[cutoff][0]
    first["sim_driven_m"] -= missing
    doc["sim_driven_m"] -= missing
    doc["sim_empty_m"] -= missing
    summary.write_text(json.dumps(doc))
    with pytest.raises(ValueError, match="HOME"):
        audit(*files)


@pytest.mark.parametrize("change", [
    "none", "wrong_home_error", "later_loss", "missing_pose", "other_window", "other_revision",
])
def test_bag_loss_motion_replays_the_observed_trip(files, tmp_path, change):
    from report_runs import bag_loss_motion

    _, _, snapshot, _ = files
    document = json.loads(snapshot.read_text())
    waypoints = document["metadata"]["waypoints"]
    samples = [(i * 100_000_000, (6.4, -.1)) for i in range(61)]
    # Motion following loss at index 5 ends before the stationary window at 25.
    for i in range(6, 50):
        samples[i] = (samples[i][0], (6.5, -.1))
    for i, name in [(0, "S4"), (50, "G8"), (60, "HOME")]:
        wp = waypoints[name]
        samples[i] = (samples[i][0], (wp["x"], wp["y"]))
    stationary = samples[25:46]
    summary = dict(arrival_stamps_ns={n: samples[i][0] for i, n in [(0, "S4"), (50, "G8"), (60, "HOME")]},
                   loss_stamp_ns=samples[5][0], cost_revision=document["cost_revision"],
                   world_errors_m={"S4": 0., "G8": 0., "HOME": 0.})
    if change == "wrong_home_error":
        summary["world_errors_m"]["HOME"] = .01
    elif change == "later_loss":
        summary["loss_stamp_ns"] = samples[30][0]
    elif change == "missing_pose":
        del samples[8:11]
    elif change == "other_window":
        stationary[1] = (stationary[1][0], (6.51, -.1))
    elif change == "other_revision":
        summary["cost_revision"] = "other"
    trace = tmp_path / "slot-stop.trajectory.csv"
    with trace.open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("stamp_ns", "x_m", "y_m"))
        writer.writerows((stamp, *xy) for stamp, xy in samples)
    if change == "none":
        result = bag_loss_motion(tmp_path, summary, stationary, trace)
        assert result["loss_to_window_start_m"] == pytest.approx(.1)
        assert result["loss_to_window_start_s"] == 2
    else:
        with pytest.raises(ValueError):
            bag_loss_motion(tmp_path, summary, stationary, trace)


def test_canceled_result_can_include_stop_uncertainty(tmp_path):
    from report_runs import dispatch_events

    path = tmp_path / 'd.log'
    gid = 'a' * 32
    path.write_text(f'[RESULT] {gid} → CANCELED controller stop unconfirmed\n')
    assert dispatch_events(path) == [('RESULT', gid, 'CANCELED')]
    path.write_text(f'[RESULT] {gid} → SUCCEEDED controller stop unconfirmed\n')
    with pytest.raises(ValueError, match='Unrecognized'):
        dispatch_events(path)


@pytest.mark.parametrize("violation", ["delivery_before_pickup", "over_capacity"])
def test_unexecuted_initial_suffix_still_requires_a_feasible_plan(tmp_path, violation):
    names = ["fifo.json", "fifo.trajectory.csv", "cost_snapshot.json", "fifo.d.log"]
    with ZipFile(ARCHIVE) as archive:
        for name in names:
            (tmp_path / name).write_bytes(archive.read(name))
    paths = [tmp_path / name for name in names]
    assert audit(*paths, limit=1)["peak_bags"] == 1
    doc = json.loads(paths[0].read_text())
    initial = doc["initial_order"]
    # The replacement was applied after the first two steps, so the rest
    # of the original route can be impossible while the executed route is valid.
    index = 2 if violation == "delivery_before_pickup" else 3
    initial[index], initial[index+1] = initial[index+1], initial[index]
    paths[0].write_text(json.dumps(doc))
    with pytest.raises(ValueError, match="Initial plan"):
        audit(*paths, limit=1)


def test_world_trace_cannot_extend_past_the_claimed_home_arrival(files):
    summary, trace, _, _ = files
    doc = json.loads(summary.read_text())
    with trace.open("a", newline="") as stream:
        csv.writer(stream).writerow([doc["goals"][-1]["end_ns"] + 30_000_000, 1.0, 0.0])
    doc["world_samples"] += 1
    summary.write_text(json.dumps(doc))
    with pytest.raises(ValueError, match="HOME"):
        audit(*files)


def test_bag_loss_before_half_meter_of_travel_cannot_pass(tmp_path):
    from report_runs import audit_current_trial

    with ZipFile(ARCHIVE.with_name("slot_stop_inputs.zip")) as archive:
        for name in ("slot-stop.json", "slot-stop.trajectory.csv", "slot-stop.stationary.csv",
                     "cost_snapshot.json", "slot-stop.d.log"):
            (tmp_path / name).write_bytes(archive.read(name))
    summary = tmp_path / "slot-stop.json"
    event = json.loads(summary.read_text())
    assert audit_current_trial(tmp_path, "slot-stop")["arrival_check"] == "world_trajectory"
    event["departure_stamp_ns"] = event["arrival_stamps_ns"]["S4"]
    with (tmp_path / "slot-stop.trajectory.csv").open() as stream:
        event["loss_stamp_ns"] = int(list(csv.DictReader(stream))[1]["stamp_ns"])
    summary.write_text(json.dumps(event))
    with pytest.raises(ValueError, match="displacement"):
        audit_current_trial(tmp_path, "slot-stop")


def test_new_stop_audit_needs_the_departure_sample_but_legacy_replay_remains_readable(tmp_path):
    from report_runs import audit_current_trial
    from run_case import save_trip_audit

    with ZipFile(ARCHIVE.with_name("owned_release_inputs.zip")) as archive:
        archive.extractall(tmp_path)
    assert audit_current_trial(tmp_path, "slot-stop")["arrival_check"] == "world_trajectory"
    with pytest.raises(ValueError, match="departure"):
        save_trip_audit(tmp_path, "slot-stop")
    summary = tmp_path / "slot-stop.json"
    event = json.loads(summary.read_text())
    event["departure_stamp_ns"] = event["arrival_stamps_ns"]["S4"]
    summary.write_text(json.dumps(event))
    save_trip_audit(tmp_path, "slot-stop")
    assert (tmp_path / "slot-stop.audit.json").is_file()
