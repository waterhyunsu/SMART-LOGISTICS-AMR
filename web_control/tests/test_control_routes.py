"""새 주문이 현재 목표를 바꾸지 않고 인계 뒤 운행표에 합류하는지 확인한다."""
import json

import pytest

from .conftest import run_mission

pw = pytest.importorskip("playwright.sync_api")
from .test_handoff_browser import dashboard  # noqa: E402


def test_display_pending_until_handoff(make_client, mock_a, monkeypatch):
    monkeypatch.setenv("MAP_FILE", "")
    http = make_client(mock_a)
    first = http.post("/api/job-requests", json={"pickup": "PICKUP_1", "dropoff": "DROP_1"}).json()
    run_mission(http, mock_a)
    goal = mock_a.claim_next_goal()
    http.post("/api/job-requests", json={"pickup": "DROP_1", "dropoff": "HOME"})
    snap = http.get("/api/state").json()
    assert snap["a_state"]["plan_status"] == "deferred"
    with dashboard(http, "/", snap) as (page, streams, _):
        page.set_default_timeout(3000)
        visits = page.locator("#visit-seq")
        pw.expect(visits).to_contain_text("PICKUP_1 적재")
        pw.expect(visits).not_to_contain_text("DROP_1 적재")
        pw.expect(page.locator("#job-table .jobno").first).to_have_attribute("title", first["job_id"])
        pw.expect(page.locator("#map-summary")).to_contain_text("운행 승인")
        pw.expect(page.locator("#map-gap")).to_contain_text("예상 경로를 표시할 수 없습니다")
        assert page.evaluate("routeSegment([0,0], [1,1])") is None
        assert first["job_id"] in snap["a_state"]["current_goal"]["step_id"]
        streams[0].send(json.dumps(dict(snap, a_connected=False)))
        pw.expect(page.locator("#map-summary")).to_contain_text("상태 확인 중")
        mock_a.arrive(goal["step_id"])
        streams[0].send(json.dumps(http.get("/api/state").json()))
        pw.expect(page.locator("#map-summary")).to_contain_text("운행 승인")
        pw.expect(visits).not_to_contain_text("DROP_1 적재")
        http.post("/api/handoffs", json={"mission_id": mock_a.mission_id, "step_id": goal["step_id"]})
        streams[0].send(json.dumps(http.get("/api/state").json()))
        pw.expect(visits).to_contain_text("DROP_1 적재")
