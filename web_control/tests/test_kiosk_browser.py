"""직원용 화면에서 등록·조회만 수행한다. 외부 게이트웨이와 실차는 연결하지 않는다."""
import json
from urllib.parse import urlsplit

import pytest
from fastapi.testclient import TestClient

from app.main import DEFAULT_WAYPOINTS, create_app, load_waypoints
from app.mock_mission import MockMissionManager

pw = pytest.importorskip("playwright.sync_api")
from .test_handoff_browser import dashboard  # noqa: E402


@pytest.mark.parametrize("mode,pickup,dropoff", [
    ("MOCK", "PICKUP_1", "DROP_1"), ("SIM", "S4", "G8"),
])
def test_kiosk_registration_and_reconnect(db_path, mode, pickup, dropoff):
    points = DEFAULT_WAYPOINTS[mode]
    mock_a = MockMissionManager(load_waypoints(points), auto_run=False, run_id="")
    app = create_app(db_path, mock_a, run_mode=mode, auto_sync=False,
                     waypoints_file=points, map_file="")
    with TestClient(app) as http:
        assert http.get("/kiosk").status_code == 200
        assert http.get("/kiosk.html").status_code == 404
        with dashboard(http, "/kiosk", http.get("/api/state").json()) as (page, streams, _):
            page.set_default_timeout(4000)
            page.set_viewport_size({"width": 1280, "height": 800})
            pw.expect(page.locator("#mode")).to_contain_text(mode)
            sent = []

            def register(route):
                body = route.request.post_data_json
                sent.append(body)
                response = http.post("/api/job-requests", json=body)
                if len(sent) == 1:
                    route.abort()
                else:
                    route.fulfill(status=response.status_code, json=response.json())

            writes = []
            page.route("**/api/job-requests", register)
            page.on("request", lambda req: writes.append(urlsplit(req.url).path)
                    if req.method == "POST" else None)
            page.locator("#to-new").click()
            pw.expect(page.locator('[data-id="HOME"]')).to_have_count(0)
            page.locator(f'#pick [data-id="{pickup}"]').click()
            if mode == "MOCK":
                pw.expect(page.locator(f'#drop [data-id="{pickup}"]')).to_be_disabled()
            else:
                pw.expect(page.locator("#pick button")).to_have_count(4)
                pw.expect(page.locator("#drop button")).to_have_count(8)
            page.locator(f'#drop [data-id="{dropoff}"]').click()
            submit = page.locator("#go")
            pw.expect(submit).to_be_in_viewport(ratio=1)
            submit.click()
            pw.expect(submit).to_have_text("등록됐는지 확인하기")
            page.reload()
            pw.expect(submit).to_have_text("등록됐는지 확인하기")
            submit.click()
            pw.expect(page.locator("#done")).to_be_visible()
            page.locator("#done-list").click()
            pw.expect(page.locator("#jobs")).to_contain_text("관제 승인 대기")
            assert writes == ["/api/job-requests"] * 2
            assert len(sent) == 2 and sent[0] == sent[1] and sent[0]["intent_id"]
            snap = http.get("/api/state").json()
            a = snap["a_state"]
            assert len({s["job_id"] for s in a["steps"]}) == 1
            assert not a["run_authorized"] and not a["current_goal"]

            streams[-1].send(json.dumps({**snap, "a_connected": False, "a_state": None}))
            pw.expect(page.locator("#jobs")).to_contain_text("마지막 확인")
            page.locator("#back").click()
            pw.expect(page.locator("#to-new")).to_be_disabled()
            streams[-1].send(http.get("/api/state").text)
            pw.expect(page.locator("#to-new")).to_be_enabled()


def test_kiosk_adds_same_route_without_confusing_the_active_bag(db_path):
    points = DEFAULT_WAYPOINTS["SIM"]
    a = MockMissionManager(load_waypoints(points), auto_run=False, run_id="")
    a.bag_sensors = a.auto_dispatch = True
    app = create_app(db_path, a, run_mode="SIM", auto_sync=False,
                     waypoints_file=points, map_file="")
    with TestClient(app) as http:
        with dashboard(http, "/kiosk", http.get("/api/state").json()) as (page, streams, _):
            page.set_default_timeout(3000)
            page.set_viewport_size({"width": 800, "height": 600})

            def choose_route():
                page.locator('#pick [data-id="S4"]').tap()
                page.locator('#drop [data-id="G8"]').tap()

            page.locator("#to-new").tap()
            choose_route()
            go = page.locator("#go")
            pw.expect(go).to_be_in_viewport(ratio=1, timeout=1000)
            go.tap()
            first = page.locator("#done-no").inner_text()
            goal = a.claim_next_goal()
            assert goal and goal["waypoint_id"] == "S4"
            streams[0].send(http.get("/api/state").text)
            page.locator("#done-add").tap()
            guide = page.locator("#order-guide")
            pw.expect(guide).to_contain_text(first, timeout=1000)
            pw.expect(guide).to_contain_text("S4")
            pw.expect(guide).to_contain_text("수거")
            pw.expect(go).to_be_disabled()
            choose_route()
            pw.expect(page.locator("#v-new aside")).to_contain_text(first)
            pw.expect(go).to_contain_text("추가")
            pw.expect(go).to_be_in_viewport(ratio=1)
            go.tap()
            pw.expect(page.locator("#done")).to_be_visible()
            page.locator("#done-list").tap()
            assert a.current_goal() == goal
            assert len(http.get("/api/state").json()["job_requests"]) == 2
            rows = page.locator("#jobs .job")
            pw.expect(rows).to_have_count(2)
            pw.expect(rows.first).to_contain_text(first)
            pw.expect(rows.first).to_contain_text("현재")
            pw.expect(rows.last).not_to_contain_text("1번 칸")

            assert a.arrive(goal["step_id"])
            streams[0].send(http.get("/api/state").text)
            pw.expect(rows.first).to_contain_text("적재 확인 대기")
            pw.expect(rows.first).to_contain_text("1번 칸")
            a.set_sensor(1, True)
            result = http.post("/api/handoffs", json={
                "mission_id": a.mission_id, "step_id": goal["step_id"]})
            assert result.json()["status"] == "ACCEPTED"
            assert a.claim_next_goal()["waypoint_id"] == "S4"
            streams[0].send(http.get("/api/state").text)
            pw.expect(rows.first).to_contain_text("2번 칸")
            pw.expect(rows.last).to_contain_text(first)
            pw.expect(rows.last).to_contain_text("1번 칸")
            snap = http.get("/api/state").json()
            streams[0].send(json.dumps({**snap, "a_connected": False, "a_state": None}))
            pw.expect(rows.first).to_contain_text("마지막 확인")
            pw.expect(rows.first).not_to_contain_text("현재")
            pw.expect(rows.first).not_to_contain_text("2번 칸")
            pw.expect(page.locator("#list-add")).to_be_disabled()
            streams[0].send(json.dumps(snap))
            page.locator("#list-add").tap()
            pw.expect(go).to_be_disabled()
