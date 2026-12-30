"""접수 화면은 E의 최초 요청 기록에만 남기며 미션이나 실행 권한을 바꾸지 않는다."""
import sqlite3

import pytest


ORDER = {"intent_id": "d" * 32, "pickup": "PICKUP_1", "dropoff": "DROP_1"}


@pytest.mark.parametrize("origin", ["phone", "kiosk", "pc", None])
def test_first_origin_survives_duplicate_and_retry(make_client, mock_a, origin):
    http = make_client(mock_a)
    mock_a.drop_next_ack = True
    body = dict(ORDER, origin=origin) if origin else ORDER
    record = http.post("/api/job-requests", json=body).json()
    assert record["status"] == "UNCONFIRMED" and record["origin"] == origin
    duplicate = dict(ORDER, origin="phone" if origin == "pc" else "pc")
    assert http.post("/api/job-requests", json=duplicate).json() == record
    conflict = dict(duplicate, dropoff="HOME")
    assert http.post("/api/job-requests", json=conflict).status_code == 409
    retry = http.post(f"/api/job-requests/{record['request_id']}/retry").json()
    assert retry["status"] == "ACCEPTED" and retry["origin"] == origin
    assert retry["job_id"] == record["job_id"] and mock_a.latest_request_id == 1
    state = http.get("/api/state").json()
    assert state["job_requests"] == http.get("/api/job-requests").json() == [retry]
    assert state["a_state"]["current_goal"] is None and not state["a_state"]["run_authorized"]


def test_invalid_origin_does_not_create_a_job(make_client, mock_a):
    http = make_client(mock_a)
    assert http.post("/api/job-requests", json=dict(ORDER, origin="admin")).status_code == 422
    assert not http.get("/api/job-requests").json() and not mock_a.steps


def test_upgrade_keeps_unknown_origin_and_restart_keeps_phone(make_client, mock_a, db_path):
    with sqlite3.connect(db_path) as old:
        old.execute("""CREATE TABLE job_requests (
            request_id TEXT PRIMARY KEY, pickup TEXT NOT NULL, dropoff TEXT NOT NULL,
            status TEXT NOT NULL, job_id TEXT, mission_id TEXT, reason TEXT,
            attempts INTEGER NOT NULL DEFAULT 0, last_error TEXT,
            created_at TEXT NOT NULL, updated_at TEXT NOT NULL)""")
        old.execute("""INSERT INTO job_requests(request_id, pickup, dropoff, status, created_at, updated_at)
                       VALUES ('old', 'HOME', 'PICKUP_1', 'ACCEPTED', '2026-11-01', '2026-11-01')""")
    old.close()
    http = make_client(mock_a)
    assert http.get("/api/job-requests").json()[0]["origin"] is None
    mock_a.timeout_next = True
    new = http.post("/api/job-requests", json=dict(ORDER, origin="phone")).json()
    assert new["status"] == "UNCONFIRMED"
    http.__exit__(None, None, None)
    reopened = make_client(mock_a)
    rows = {row["request_id"]: row for row in reopened.get("/api/state").json()["job_requests"]}
    assert rows["old"]["origin"] is None
    recovered = rows[new["request_id"]]
    assert recovered["origin"] == "phone" and recovered["status"] == "ACCEPTED"
    assert recovered["job_id"] == new["job_id"]


def test_three_screens_collect_distinct_orders_in_one_mission(make_client, mock_a):
    http = make_client(mock_a)
    origins = {}
    for channel in ("phone", "kiosk", "pc"):
        payload = {"pickup": "PICKUP_1", "dropoff": "DROP_1", "origin": channel}
        row = http.post("/api/job-requests", json=payload).json()
        assert row["status"] == "ACCEPTED"
        origins[row["job_id"]] = channel
    snapshot = http.get("/api/state").json()
    assert len(origins) == 3 and {r["job_id"]: r["origin"] for r in snapshot["job_requests"]} == origins
    state = snapshot["a_state"]
    assert state["mission_id"] == mock_a.mission_id and {j["job_id"] for j in state["jobs"]} == origins.keys()
    assert not state["run_authorized"] and state["current_goal"] is None


@pytest.mark.parametrize("value", ["", "abc", "0", "-1", "NaN", "inf", "-inf"])
def test_mock_next_mission_delay_requires_finite_positive_seconds(monkeypatch, value):
    from app.main import create_app

    monkeypatch.setenv("MOCK_NEXT_MISSION_AFTER_SEC", value)
    with pytest.raises(ValueError, match="MOCK_NEXT_MISSION_AFTER_SEC"):
        create_app(db_path=":memory:", run_mode="MOCK")


def test_mock_next_mission_opt_in_does_not_configure_sim(monkeypatch):
    from app.main import create_app

    monkeypatch.delenv("MOCK_NEXT_MISSION_AFTER_SEC", raising=False)
    app = create_app(db_path=":memory:", run_mode="MOCK")
    try:
        assert app.state.client.next_mission_after is None
    finally:
        app.state.db.close()
    monkeypatch.setenv("MOCK_NEXT_MISSION_AFTER_SEC", "invalid")
    sim = create_app(db_path=":memory:", run_mode="SIM")
    try:
        assert not hasattr(sim.state.client, "next_mission_after")
    finally:
        sim.state.db.close()


def test_mock_next_mission_waits_for_empty_home_and_keeps_run_locked(monkeypatch):
    import asyncio
    from app.main import create_app
    from app.mission_client import job_steps

    monkeypatch.setenv("MOCK_NEXT_MISSION_AFTER_SEC", "2.5")
    monkeypatch.setenv("MOCK_BAG_SLOTS", "1")
    app = create_app(db_path=":memory:", run_mode="MOCK")
    try:
        client = app.state.client
        assert client.next_mission_after == 2.5 and client.sensor_auto
        first = client.mission_id
        asyncio.run(client.register_jobs(job_steps("A", "PICKUP_1", "DROP_1"), "HOME", "mock-table"))
        client.completed = set(client.steps)
        client.home_status = "returning"
        client._maybe_next_mission()
        assert client._done_at is None
        assert client.arrive_home()
        client.set_sensor(1, True)
        client._maybe_next_mission()
        assert client._done_at is None
        client.set_sensor(1, False)
        client._maybe_next_mission()
        assert client.mission_id == first
        client._done_at -= 3.0
        state = asyncio.run(client.snapshot())
        assert state["mission_id"] != first and state["mission_status"] == "idle"
        assert not state["run_authorized"] and not state["jobs"] and client.sensor_auto
        asyncio.run(client.register_jobs(job_steps("B", "PICKUP_1", "DROP_1"), "HOME", "mock-table"))
        assert client.mission_status == "active" and not client.run_authorized
    finally:
        app.state.db.close()
