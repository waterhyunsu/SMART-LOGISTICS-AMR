"""Protect the common cost table used by concurrent airport trials."""
from contextlib import ExitStack, nullcontext
import json
import sys
from zipfile import ZipFile

import pytest

import run_case


@pytest.mark.parametrize("problem", ["revision", "unreachable", "planner", "costmap"])
def test_unverified_snapshot_cannot_start_gazebo(tmp_path, monkeypatch, problem):
    from route_optimizer.cost_snapshot import snapshot_revision
    monkeypatch.setenv("ROS_DOMAIN_ID", "83")
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    monkeypatch.delenv("ROS_STATIC_PEERS", raising=False)
    monkeypatch.setenv("GZ_PARTITION", "airport_bad_cost")
    # Snapshot validation runs before any simulated process needs a host-wide lease.
    monkeypatch.setattr(run_case, "reserve_trial", nullcontext)
    archive = run_case.HERE / "results" / "measurement_inputs.zip"
    with ZipFile(archive) as bundle:
        doc = json.loads(bundle.read("cost_snapshot.json"))
    if problem == "revision":
        doc["segments"][0]["distance_m"] = 999
    else:
        if problem == "unreachable":
            doc["segments"][0].update(reachable=False, distance_m=None, failure_reason="No path")
        elif problem == "planner":
            doc["metadata"]["planner"]["use_astar"] = True
        else:
            doc["metadata"]["global_costmap"]["robot_radius"] = 99.0
        del doc["cost_revision"]
        doc["cost_revision"] = snapshot_revision(doc)
    (tmp_path / "cost_snapshot.json").write_text(json.dumps(doc))
    monkeypatch.setattr(sys, "argv", ["run_case.py", "optimized", str(tmp_path)])
    monkeypatch.setattr(run_case.subprocess, "Popen", lambda *a, **k: pytest.fail("Started Gazebo"))
    with pytest.raises(ValueError, match=problem):
        run_case.main()
    assert not list(tmp_path.glob("*.log"))


def test_shared_result_directory_allows_readers_only_after_cost_writer_finishes(tmp_path):
    snapshot = tmp_path / "cost_snapshot.json"
    with run_case.reserve_costs(snapshot):
        with pytest.raises(ValueError, match="cost snapshot"):
            with run_case.reserve_costs(snapshot):
                pytest.fail("Concurrent writers")
        snapshot.touch()
        with pytest.raises(ValueError, match="cost snapshot"):
            with run_case.reserve_costs(snapshot):
                pytest.fail("Reader could see a partially written snapshot")
    with ExitStack() as readers:
        for _ in range(2):
            readers.enter_context(run_case.reserve_costs(snapshot))
