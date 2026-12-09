"""Replay D's release against independent observations taken by the SIM verifier."""
import csv
import json

import pytest

from report_runs import audit_owned_stop


@pytest.mark.parametrize("fault", [
    None, "unsealed", "missing_sender", "wrong_parent", "foreign_active",
    "child_active", "late_terminal", "replaced_early", "stale_clock", "different_pose", "between_samples",
    "wrong_recovery_server", "preterminal_pose",
])
def test_release_requires_ownership_terminal_status_and_fresh_world_pose(tmp_path, fault):
    parent, child, replacement = ("a" * 32, "b" * 32, "c" * 32)
    ledger = tmp_path / "follow-ownership"
    directory = ledger / parent
    directory.mkdir(parents=True)
    if fault != "unsealed":
        (directory / "closed").touch()
    (directory / child).touch()
    (directory / ("spin." + child)).touch()
    (ledger / replacement).mkdir()
    points = [(i * 100_000_000, (1., 2., 0.)) for i in range(10, 31)]
    evidence = {"ids": ["first", parent, replacement, "home"], "loss_stamp_ns": 1,
                "arrival_stamps_ns": {"G8": 10_000_000_000}}
    proof = {"replacement": replacement, "checked_sim_ns": 3_100_000_000,
             "checked_steady": 4., "parents": {parent: {
                 "last_received": 3.9, "positions": points, "children": {child: 5, "spin." + child: 5}}}}
    if fault == "preterminal_pose":
        proof["parents"][parent]["not_before_sim_ns"] = points[0][0] + 1
    if fault == "wrong_parent":
        proof["parents"]["other"] = proof["parents"].pop(parent)
    if fault == "stale_clock":
        proof["checked_sim_ns"] += 500_000_000
    (ledger / replacement / "release.json").write_text(json.dumps(proof))
    sender = "" if fault == "missing_sender" else f"MOVEIT_BT_SEND {parent} {child}"
    sender += f"\nMOVEIT_BT_SEND {parent} spin.{child}"
    (tmp_path / "slot-stop.launch.log").write_text(sender)
    with (tmp_path / "slot-stop.actions.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("received_steady", "observed_sim_ns", "action", "uuid", "status"))
        writer.writerow((.1, 50_000_000, "navigate_to_pose", parent, 5))
        writer.writerow((.2, 2_900_000_000 if fault == "late_terminal" else 100_000_000, "follow_path", child, 2 if fault == "child_active" else 5))
        writer.writerow((.25, 100_000_000, "backup" if fault == "wrong_recovery_server" else "spin", child, 5))
        if fault == "foreign_active":
            writer.writerow((.3, 200_000_000, "spin", "d" * 32, 2))
        writer.writerow((3.5 if fault == "replaced_early" else 4.1,
                         3_200_000_000, "navigate_to_pose", replacement, 2))
    trajectory = tmp_path / "trajectory.csv"
    with trajectory.open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("stamp_ns", "x_m", "y_m", "yaw_rad"))
        for stamp, (x, y, yaw) in points:
            writer.writerow((stamp, x, y, .1 if fault == "different_pose" else yaw))
            if fault == "between_samples" and stamp == 1_200_000_000:
                writer.writerow((stamp + 50_000_000, x, y, .1))
    if fault:
        with pytest.raises(ValueError):
            audit_owned_stop(tmp_path, evidence, trajectory)
    else:
        audit = audit_owned_stop(tmp_path, evidence, trajectory)
        assert audit["children"] == 2
        assert audit["stationary"]["duration_s"] == 2.
