"""Playwright 1.48+와 Chromium 선택 시험. E의 실제 두 화면에 MOCK 상태를 보내며 외부 서버는 사용하지 않는다."""
import json
from urllib.parse import urlsplit

import pytest
from conftest import waiting_step

pw = pytest.importorskip("playwright.sync_api")


@pytest.mark.parametrize("path", ["/", "/handoff"])
def test_reapproval_blocks_new_handoff_but_not_same_event(make_client, mock_a, path):
    mock_a.bag_sensors = True
    http = make_client(mock_a)
    mission, step = waiting_step(http, mock_a)
    mock_a.set_sensor(1, True)
    snap = http.get("/api/state").json()
    state = snap["a_state"]
    assert state["bag_slots"]["handoff_ready"]
    state.update(handoff_requires_run=True, run_authorized=False)
    streams = []

    def serve(route):
        response = http.request(route.request.method, urlsplit(route.request.url).path)
        route.fulfill(status=response.status_code, body=response.content,
                      content_type=response.headers["content-type"])

    def connect(ws):
        streams.append(ws)
        ws.send(json.dumps(snap))

    with pw.sync_playwright() as engine:
        try:
            browser = engine.chromium.launch()
        except pw.Error as exc:
            if "Executable doesn't exist" in str(exc):
                pytest.skip("Playwright Chromium 미설치")
            raise
        pc = path == "/"
        page = browser.new_page(viewport={"width": 1440, "height": 900} if pc
                                else {"width": 780, "height": 360}, has_touch=not pc)
        page.route("**/*", serve)
        page.route_web_socket("**/ws", connect)
        page.goto("http://moveit.test" + path)
        button = page.locator("#now-action button" if pc else "#btn")
        pw.expect(button).to_be_disabled()
        pw.expect(page.locator("#now-action" if pc else "#btn")).to_contain_text("승인")
        if pc:
            pw.expect(page.locator("#run-btn")).to_be_enabled()

        snap["handoffs"] = [{"event_id": "held", "status": "RECOVERY_PENDING",
                             "mission_id": mission, "step_id": step}]
        streams[0].send(json.dumps(snap))
        pw.expect(page.locator("#now-action" if pc else "body")).to_contain_text("승인 후 같은 요청")
        pw.expect(button).to_be_disabled()
        if pc:
            page.locator("#detail-toggle").click()
            detail = page.locator('#handoff-table [data-hretry="held"]')
            pw.expect(detail).to_be_disabled()
            recent = page.locator('#recent [data-hretry="held"]')
            pw.expect(recent).to_be_disabled()
            # 재승인되면 기존 인계 ID로 처리할 수 있어야 한다.
            state.update(handoff_requires_run=False, run_authorized=True)
            streams[0].send(json.dumps(snap))
            pw.expect(recent).to_be_enabled()
            pw.expect(detail).to_be_enabled()
            for changed in ({"a_connected": False},
                            {"a_state": {**state, "recovery_required": True}},
                            {"a_state": {**state, "mission_id": "different"}}):
                streams[0].send(json.dumps({**snap, **changed}))
                pw.expect(recent).to_be_disabled()
                pw.expect(detail).to_be_disabled()
                streams[0].send(json.dumps(snap))
                pw.expect(recent).to_be_enabled()
                pw.expect(detail).to_be_enabled()
            state.update(handoff_requires_run=True, run_authorized=False)
        snap["handoffs"] = []

        slots = state.pop("bag_slots")
        streams[0].send(json.dumps(snap))
        pw.expect(page.locator("#slots")).to_contain_text("센서")
        pw.expect(button).to_be_disabled()  # 센서 미사용 PC도 재승인 필요
        state["bag_slots"] = slots
        state.update(handoff_requires_run=False, run_authorized=True)
        streams[0].send(json.dumps(snap))
        pw.expect(button).to_be_enabled()

        # 인계 후 응답이 유실되고 도착 상태가 계속 표시돼도 동일한 접수 ID만 재전송한다.
        mock_a.drop_next_ack = True
        record = http.post("/api/handoffs", json={"mission_id": mission, "step_id": step}).json()
        assert record["status"] == "UNCONFIRMED"
        state.update(handoff_requires_run=True, run_authorized=False)
        snap["handoffs"] = [record]
        streams[0].send(json.dumps(snap))
        pw.expect(button).to_contain_text("재전송" if pc else "다시 보내기")
        if pc:
            pw.expect(page.locator("#recent [data-hretry]")).to_be_enabled()
            pw.expect(page.locator("#handoff-table [data-hretry]")).to_be_enabled()
        with page.expect_response(f"**/api/handoffs/{record['event_id']}/retry", timeout=3000) as retry:
            button.click()
        assert retry.value.json()["status"] == "ACCEPTED"
        assert mock_a.handoff_accept_count[step] == 1
        browser.close()
