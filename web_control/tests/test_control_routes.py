"""새 주문이 현재 목표를 바꾸지 않고 인계 뒤 운행표에 합류하는지 확인한다."""
import asyncio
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


@pytest.fixture
def desk(db_path, monkeypatch):
    from fastapi.testclient import TestClient
    from app.main import create_app, DEFAULT_MAPS, DEFAULT_WAYPOINTS
    monkeypatch.setenv("MOCK_BAG_SLOTS", "1")
    app = create_app(db_path, run_mode="MOCK", waypoints_file=DEFAULT_WAYPOINTS["SIM"],
                     map_file=DEFAULT_MAPS["SIM"], nav_mode="OFF", auto_sync=False)
    a = app.state.client
    a.auto_run = a.sensor_auto = False
    with TestClient(app) as http:
        yield http, a


def test_operator_sees_only_committed_route_and_stop_errors(desk):
    from .test_dispatch import order
    http, a = desk
    first = order(http, "S4", "G8")
    a.tick()
    second = order(http, "S4", "G8")
    snap = http.get("/api/state").json()
    assert snap["a_state"]["plan_status"] == "deferred"
    with dashboard(http, "/", snap) as (page, streams, _):
        page.set_default_timeout(3000)
        visits = page.locator("#visit-seq")
        pw.expect(visits).to_contain_text("순서 확정")
        pw.expect(visits).not_to_contain_text("G8")
        pw.expect(page.locator("#job-table")).to_contain_text("순서 대기")
        page.route("**/api/mission/hold", lambda route: route.fulfill(status=504, json={}))
        page.locator("#hold-btn").click()
        pw.expect(page.locator("#control-error")).to_be_visible()
        pw.expect(page.locator("#control-error")).to_contain_text("정지")
        pw.expect(page.locator("#release-btn")).to_be_hidden()
        a.arrive(a.current)
        a.set_sensor(1, True)
        assert http.post("/api/handoffs", json={"mission_id": a.mission_id, "step_id": a.current}).json()["status"] == "ACCEPTED"
        a.tick()
        streams[0].send(json.dumps(http.get("/api/state").json()))
        for job in (first, second):
            pw.expect(visits).to_contain_text("#" + job[-4:])
        pw.expect(page.locator("#now-job")).to_contain_text(second[-4:])


def test_auto_handoff_rejects_inconsistent_snapshots(desk):
    from .test_dispatch import order
    http, a = desk
    order(http, "S4", "G8")
    a.tick()
    a.arrive(a.current)
    a.set_sensor(1, True)
    snap = http.get("/api/state").json()
    with dashboard(http, "/handoff", snap) as (page, _, button):
        pw.expect(button).to_be_enabled()
        def can_confirm(change):
            return page.evaluate("""patch => {
                const snap = structuredClone(H.snap);
                Object.assign(snap.a_state, patch.state);
                Object.assign(snap.a_state.bag_slots, patch.beams);
                return judgeHandoff(snap, {wsConnected: true, requireSensors: true}).canConfirm;
            }""", change)
        for change in ({"observed_after_arrival": None}, {"jobs": ["wrong", None]},
                       {"occupied": [False, False]}, {"occupied": [True, True]}, {"target_slot": 2}):
            assert not can_confirm({"beams": change}), change
        for change in ({"ready": False}, {"run_authorized": False}, {"control_hold": {"confirmed": True}}):
            assert not can_confirm({"state": change}), change


def test_hold_freezes_mock_on_the_plotted_corridor(desk):
    from .test_dispatch import order
    http, a = desk
    order(http, "S1", "G5")
    a.tick()
    a.arrive(a.current)
    a.set_sensor(1, True)
    http.post("/api/handoffs", json={"mission_id": a.mission_id, "step_id": a.current})
    a.tick()
    a.move["t0"] -= a.move["dur"] / 2
    a.tick()
    with dashboard(http, "/", http.get("/api/state").json()) as (page, streams, _):
        page.wait_for_function("S.map?.grid && S.snap")
        before = page.locator("#robot-text").inner_text()
        mid = {"mission_id": a.mission_id}
        held = http.post("/api/mission/hold", json=mid).json()
        streams[0].send(json.dumps(http.get("/api/state").json()))
        pw.expect(page.locator("#release-btn")).to_be_enabled()
        assert page.locator("#robot-text").inner_text() == before
        assert http.post("/api/mission/release", json=dict(mid, hold_id=held["hold_id"])).status_code == 200
        streams[0].send(json.dumps(http.get("/api/state").json()))
        pw.expect(page.locator("#hold-btn")).to_be_enabled()
        assert page.locator("#robot-text").inner_text() == before


def test_recovery_retry_waits_for_operator_release(desk):
    from .test_dispatch import order
    http, a = desk
    order(http, "S4", "G8")
    a.tick()
    a.arrive(a.current)
    a.set_sensor(1, True)
    mid = {"mission_id": a.mission_id}
    a.recovery_required = True
    pending = http.post("/api/handoffs", json=dict(mid, step_id=a.current)).json()
    assert pending["status"] == "RECOVERY_PENDING"
    held = http.post("/api/mission/hold", json=mid).json()
    a.recovery_required = False
    svc = http.app.state.svc
    assert asyncio.run(svc.sync_with_a(a._snapshot(), min_interval=0)) == 0
    retry = http.post(f"/api/handoffs/{pending['event_id']}/retry").json()
    assert retry["attempts"] == 1 and retry["status"] == "RECOVERY_PENDING"
    http.post("/api/mission/release", json=dict(mid, hold_id=held["hold_id"])).raise_for_status()
    assert asyncio.run(svc.sync_with_a(a._snapshot(), min_interval=0)) == 1
    assert svc.get_handoff(pending["event_id"])["status"] == "ACCEPTED"


def test_phone_never_promises_an_old_destination_or_manual_confirmation(desk):
    from .test_dispatch import order
    http, a = desk
    order(http, "S4", "G8")
    a.tick()
    a.arrive(a.current)
    a.set_sensor(1, True)
    snap = http.get("/api/state").json()
    state = snap["a_state"]
    state["plan_status"] = "timeout"
    with dashboard(http, "/handoff", snap) as (phone, streams, button):
        pw.expect(button).to_be_enabled()
        pw.expect(phone.locator("#trip-next")).to_contain_text("미확정", timeout=1500)
        pw.expect(phone.locator("#trip-next")).not_to_contain_text("G8")
        state["bag_slots"]["jobs"][0] = "wrong"
        streams[0].send(json.dumps(snap))
        pw.expect(button).to_be_disabled()
        pw.expect(phone.locator("#sub")).to_contain_text("일치하지")
        state.pop("bag_slots")
        streams[0].send(json.dumps(snap))
        pw.expect(button).to_be_disabled()
        pw.expect(phone.locator("#sub")).not_to_contain_text("관제 PC에서")


def test_no_operator_retries_before_live_state_or_in_auto_mode(desk):
    http, _ = desk
    snap = http.get("/api/state").json()
    snap["job_requests"] = [dict(request_id="J", status="UNCONFIRMED", pickup="S4", dropoff="G8")]
    snap["handoffs"] = [dict(event_id="E", status="UNCONFIRMED", step_id="J-PICKUP")]
    with dashboard(http, "/", dict(snap, a_state=None, a_connected=False)) as (page, streams, _):
        page.locator("#detail-toggle").click()
        pw.expect(page.locator("#recent")).to_contain_text("S4")
        for state in (None, snap):
            if state:
                streams[0].send(json.dumps(snap))
                pw.expect(page.locator("#hold-btn")).to_be_enabled()
            assert not page.locator("[data-jretry]:enabled, [data-hretry]:enabled").count()


def test_operator_releases_completed_mission_without_resume_prompt(desk):
    http, _ = desk
    snap = http.get("/api/state").json()
    snap["a_state"].update(mission_status="completed", run_authorized=False,
                           control_hold=dict(confirmed=True, can_release=True, hold_id="last"))
    with dashboard(http, "/", snap) as (page, _, _):
        release = page.locator("#release-btn")
        pw.expect(release).to_have_text("관제 정지만 해제", timeout=1200)
        dialogs = []

        def dismiss(dialog):
            dialogs.append(dialog.message)
            dialog.dismiss()

        page.once("dialog", dismiss)
        release.click()
        assert "복귀가 끝났습니다" in dialogs[0] and "재개" not in dialogs[0]
