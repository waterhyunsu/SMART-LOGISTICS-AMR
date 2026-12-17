"""SQLite 원장의 저장 실패와 재시작 경계."""
import csv
import io
import sqlite3
from contextlib import closing

import pytest


def test_repeated_intent_after_failed_commit_is_sent_once(make_client, mock_a, db_path):
    http = make_client(mock_a)
    http.app.state.db.execute("PRAGMA busy_timeout=0")
    payload = {"intent_id": "d" * 32, "pickup": "PICKUP_1", "dropoff": "DROP_1"}
    # A second reader allows INSERT but prevents COMMIT in rollback-journal mode.
    with closing(sqlite3.connect(db_path)) as reader:
        reader.execute("BEGIN")
        reader.execute("SELECT * FROM job_requests").fetchall()
        with pytest.raises(sqlite3.OperationalError, match="locked"):
            http.post("/api/job-requests", json=payload)
    assert http.get("/api/job-requests").json() == []
    assert http.get("/api/state").json()["a_state"]["jobs"] == []
    receipt = http.post("/api/job-requests", json=payload).json()
    assert receipt["status"] == "ACCEPTED"
    assert http.post("/api/job-requests", json=payload).json() == receipt
    assert len(http.get("/api/state").json()["a_state"]["steps"]) == 2


def test_csv_treats_request_identifiers_as_text(make_client, mock_a):
    http = make_client(mock_a)
    data = {"mission_id": "=1+1", "step_id": "  @step,1"}
    http.post("/api/handoffs", json=data).raise_for_status()
    rows = list(csv.reader(io.StringIO(http.get("/api/events.csv").text.lstrip("\ufeff"))))
    assert len(rows) == 2 and len(rows[1]) == 6
    assert rows[1][2] == "'=1+1"
    assert rows[1][4] == "'  @step,1"
    saved = http.get("/api/handoffs").json()[0]
    assert saved["mission_id"] == data["mission_id"] and saved["step_id"] == data["step_id"]
