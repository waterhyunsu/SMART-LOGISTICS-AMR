"""실제 기체나 외부 서버 없이 접수 내용과 운반 번호 조회를 확인한다."""
import json

import pytest

from .conftest import run_mission

pw = pytest.importorskip("playwright.sync_api")
from .test_handoff_browser import dashboard  # noqa: E402


def test_route_preview_and_lookup_do_not_dispatch(make_client, mock_a):
    http = make_client(mock_a)
    with dashboard(http, "/kiosk", http.get("/api/state").json()) as (page, _, _):
        page.set_default_timeout(3000)
        page.set_viewport_size({"width": 1280, "height": 800})
        page.locator("#to-new").click()
        page.locator('#pick [data-id="PICKUP_1"]').click()
        assert page.locator("#go").is_disabled()
        page.locator('#drop [data-id="DROP_1"]').click()
        assert page.locator("#route-pick").inner_text() == "PICKUP_1"
        assert page.locator("#route-drop").inner_text() == "DROP_1"
        page.locator("#go").click()
        number = page.locator("#done-no").inner_text()
        pw.expect(page.locator("#done-guide")).to_contain_text("관제 PC")
        assert http.get("/api/state").json()["job_requests"][0]["origin"] == "kiosk"
        page.locator("#done-list").click()
        page.locator("#lookup").fill("NONE")
        pw.expect(page.locator("#jobs .job")).to_have_count(0)
        page.locator("#lookup").fill(number.lower())
        pw.expect(page.locator("#jobs .job")).to_have_count(1)
        assert not http.get("/api/state").json()["a_state"]["run_authorized"]


def test_phone_request_before_and_during_run(make_client, mock_a):
    http = make_client(mock_a)

    def request_phone(pickup, dropoff):
        response = http.post("/api/job-requests", json={"pickup": pickup, "dropoff": dropoff, "origin": "phone"})
        assert response.json()["status"] == "ACCEPTED"

    request_phone("PICKUP_1", "DROP_1")
    with dashboard(http, "/", http.get("/api/state").json()) as (page, streams, _):
        notice = page.locator("#phone-request")
        pw.expect(notice).to_contain_text("휴대폰 요청")
        pw.expect(notice).to_contain_text("PICKUP_1 → DROP_1")
        pw.expect(notice).to_contain_text("출발 승인")
        pw.expect(page.locator("#job-table")).to_contain_text("휴대폰 요청")
        run_mission(http, mock_a)
        mock_a.claim_next_goal()
        request_phone("DROP_1", "HOME")
        current = http.get("/api/state").json()
        streams[0].send(json.dumps(current))
        pw.expect(notice).to_contain_text("DROP_1 → HOME")
        pw.expect(notice).to_contain_text("현재 목표")
        pw.expect(notice).not_to_contain_text("출발 승인")
        streams[0].send(json.dumps(dict(current, a_connected=False)))
        pw.expect(notice).to_be_hidden()
    with dashboard(http, "/kiosk", current) as (page, _, _):
        page.locator("#to-new").click()
        pw.expect(page.locator("#order-guide")).to_contain_text("현재 목표")


def test_pc_registration_is_distinct_from_unknown_origin(make_client, mock_a):
    http = make_client(mock_a)
    http.post("/api/job-requests", json={"pickup": "PICKUP_1", "dropoff": "DROP_1"})
    with dashboard(http, "/", http.get("/api/state").json()) as (page, streams, _):
        pw.expect(page.locator("#job-table")).to_contain_text("미상")
        page.locator('#job-form [name=pickup]').select_option("DROP_1")
        page.locator('#job-form [name=dropoff]').select_option("HOME")
        page.locator('#job-form [type=submit]').click()
        pw.expect(page.locator("#new-job")).to_be_visible()
        current = http.get("/api/state").json()
        assert current["job_requests"][0]["origin"] == "pc"
        assert not current["a_state"]["run_authorized"]
        streams[0].send(json.dumps(current))
        pw.expect(page.locator("#job-table")).to_contain_text("관제 접수")
        pw.expect(page.locator("#phone-request")).to_be_hidden()
