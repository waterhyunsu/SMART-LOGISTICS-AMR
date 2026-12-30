"""Playwright 1.48+와 Chromium 선택 시험. E의 실제 두 화면에 MOCK 상태를 보내며 외부 서버는 사용하지 않는다."""
import json
from contextlib import contextmanager
from urllib.parse import urlsplit

import pytest
from .conftest import run_mission, waiting_step

pw = pytest.importorskip("playwright.sync_api")


@contextmanager
def dashboard(http, path, snap, *, clock=False):
    streams = []

    def serve(route):
        response = http.request(route.request.method, urlsplit(route.request.url).path,
                                json=route.request.post_data_json)
        route.fulfill(status=response.status_code, body=response.content,
                      content_type=response.headers["content-type"])

    def connect(ws):
        streams.append(ws)
        if snap is not None:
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
        if clock:
            page.clock.install()
        page.goto("http://127.0.0.1" + path)
        button = page.locator("#now-action button" if pc else "#btn")
        yield page, streams, button
        browser.close()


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
    pc = path == "/"
    with dashboard(http, path, snap) as (page, streams, button):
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


@pytest.mark.parametrize("path", ["/", "/handoff"])
def test_late_handoff_refresh_cannot_replace_newer_recovery(make_client, mock_a, path):
    mock_a.bag_sensors = True
    http = make_client(mock_a)
    waiting_step(http, mock_a)
    mock_a.set_sensor(1, True)
    snap = http.get("/api/state").json()
    mock_a.timeout_next = True
    with dashboard(http, path, snap) as (page, streams, button):
        pending = []
        page.route("**/api/state", lambda route: pending.append(route))
        with page.expect_request("**/api/state"):
            button.click()
        delayed = http.get("/api/state").json()
        assert delayed["handoffs"][0]["status"] == "UNCONFIRMED"
        mock_a.recovery_required = True
        streams[0].send(http.get("/api/state").text)
        status = page.locator("#now-status" if path == "/" else "#where")
        pw.expect(status).to_contain_text("복구")
        pending[0].fulfill(json=delayed)
        page.wait_for_function("() => !S.submitting" if path == "/" else "() => !H.submitting")
        assert "복구" in status.inner_text()
        assert not button.is_visible() or button.is_disabled()


@pytest.mark.parametrize("path", ["/", "/handoff"])
def test_lost_handoff_and_failed_refresh_wait_for_new_state(make_client, mock_a, path):
    mock_a.bag_sensors = True
    http = make_client(mock_a)
    waiting_step(http, mock_a)
    mock_a.set_sensor(1, True)
    snap = http.get("/api/state").json()
    with dashboard(http, path, snap) as (page, streams, button):
        page.route("**/api/handoffs", lambda route: route.abort())
        page.route("**/api/state", lambda route: route.abort())
        with page.expect_request("**/api/state"):
            button.click()
        page.wait_for_function("() => !S.submitting" if path == "/" else "() => !H.submitting")
        assert button.is_disabled()
        streams[0].send(http.get("/api/state").text)
        pw.expect(button).to_be_enabled()


def test_orders_locked_until_first_dashboard_state(make_client, mock_a):
    http = make_client(mock_a)
    with dashboard(http, "/", None) as (page, streams, _):
        submit = page.locator("#job-form [type=submit]")
        page.locator("#job-form option").first.wait_for(state="attached")
        assert submit.is_disabled()
        streams[0].send(http.get("/api/state").text)
        pw.expect(submit).to_be_enabled()


def test_unknown_resume_cannot_reopen_old_attempt_after_new_frame(make_client, mock_a):
    mock_a.bag_sensors = True
    http = make_client(mock_a)
    waiting_step(http, mock_a)
    mock_a.set_sensor(1, True)
    snap = http.get("/api/state").json()
    state = snap["a_state"]
    state.update(source="SIM", recovery_required=True, waiting_confirmation=False,
                 bag_resume={"slots": [1], "ready": True})
    state["current_goal"]["attempt_id"] = "old"
    state["bag_slots"]["jobs"][0] = state["steps"][0]["job_id"]
    with dashboard(http, "/handoff", snap) as (page, streams, button):
        pending = []
        page.route("**/api/mission/resume", lambda route: route.fulfill(status=504, json={}))
        page.route("**/api/state", lambda route: pending.append(route))
        page.route("**/api/state", lambda route: route.fulfill(json=snap), times=1)
        button.click()
        pw.expect(button).to_contain_text("결과 확인 중")

        new = {**state, "recovery_required": False, "bag_resume": None,
               "current_goal": {**state["current_goal"], "attempt_id": "new"}}
        streams[0].send(json.dumps({**snap, "a_state": new}))
        pw.expect(button).to_be_hidden()
        with page.expect_request_finished(lambda req: req.url.endswith("/api/state")):
            pending[0].fulfill(json=snap)
        page.evaluate("() => new Promise(resolve => requestAnimationFrame(() => requestAnimationFrame(resolve)))")
        assert not button.is_visible()


@pytest.mark.parametrize("path", ["/", "/handoff"])
def test_silent_first_frame_and_reconnect_retry_until_live(make_client, mock_a, path):
    mock_a.bag_sensors = True
    http = make_client(mock_a)
    waiting_step(http, mock_a)
    mock_a.set_sensor(1, True)
    snap = http.get("/api/state").text
    pc = path == "/"
    with dashboard(http, path, None, clock=True) as (page, streams, button):
        page.wait_for_function("S.sock?.readyState === 1" if pc else "H.sock?.readyState === 1")
        status = page.locator("#ws-badge" if pc else "#conn")
        page.clock.run_for(8000)
        pw.expect(status).to_contain_text("끊김", timeout=1200)
        assert len(streams) == 2
        assert not button.is_visible() or button.is_disabled()

        streams[-1].send(snap)
        pw.expect(button).to_be_enabled()
        page.clock.run_for(8000)
        pw.expect(status).to_contain_text("끊김", timeout=1200)
        assert not button.is_visible() or button.is_disabled()
        assert len(streams) == 3
        page.clock.run_for(8000)  # 열린 재연결도 첫 상태가 오지 않을 때
        assert len(streams) == 4
        streams[-1].send(snap)
        pw.expect(button).to_be_enabled()


def test_recent_handoff_log_fits_after_portrait_rotation(make_client, mock_a):
    http = make_client(mock_a)
    waiting_step(http, mock_a)
    with dashboard(http, "/handoff", http.get("/api/state").json()) as (page, _, _):
        page.locator("#logbtn").tap()
        for width, height in [(780, 360), (360, 780), (780, 360)]:
            page.set_viewport_size({"width": width, "height": height})
            rows = page.locator("#log-rows")
            pw.expect(rows).to_contain_text("주문 접수")
            assert rows.evaluate("(el) => el.scrollWidth <= el.clientWidth")
            pw.expect(page.locator("#log-close")).to_be_in_viewport()
        page.locator("#log-close").tap()
        pw.expect(page.locator("#log")).to_be_hidden()


@pytest.mark.parametrize("path", ["/", "/handoff"])
@pytest.mark.parametrize("during_refresh", [False, True])
def test_inflight_socket_frame_cannot_reopen_confirmed_handoff(
        make_client, mock_a, path, during_refresh):
    mock_a.bag_sensors = True
    http = make_client(mock_a)
    _, step = waiting_step(http, mock_a)
    mock_a.set_sensor(1, True)
    snap = http.get("/api/state").json()
    with http.websocket_connect("/ws") as other:
        delayed = other.receive_json()
    assert delayed["a_state"]["waiting_confirmation"]
    screen = "S" if path == "/" else "H"
    with dashboard(http, path, snap) as (page, streams, button):
        pending = []
        page.route("**/api/state", lambda route: pending.append(route))
        with page.expect_request("**/api/state"):
            button.click()
        page.wait_for_function(f"{screen}.submitting")
        fresh = http.get("/api/state").json()
        assert not fresh["a_state"]["waiting_confirmation"]
        assert fresh["handoffs"][0]["status"] == "ACCEPTED"

        def deliver_old_frame():
            page.evaluate(f"{screen}.sock.addEventListener('message', () => window.replayed = true)")
            streams[0].send(json.dumps(delayed))
            page.wait_for_function("window.replayed")

        if during_refresh:
            deliver_old_frame()
        pending[0].fulfill(json=fresh)
        page.wait_for_function(f"!{screen}.submitting")
        if not during_refresh:
            deliver_old_frame()
        assert not button.is_visible() or button.is_disabled()
        assert not page.evaluate(f"{screen}.snap.a_state.waiting_confirmation")
        assert mock_a.handoff_accept_count[step] == 1


@pytest.mark.parametrize("late", [False, True])
def test_previous_mission_run_result_cannot_announce_approval_in_new_mission(make_client, mock_a, late):
    http = make_client(mock_a)
    assert http.post("/api/job-requests", json={"pickup": "PICKUP_1", "dropoff": "DROP_1"}).status_code == 201
    snap = http.get("/api/state").json()
    mid = snap["a_state"]["mission_id"]
    with dashboard(http, "/", snap) as (page, streams, _):
        pending = []
        page.route("**/api/mission/run", lambda route: pending.append(route))
        with page.expect_request("**/api/mission/run"):
            page.locator("#run-btn").click()
        old = http.post("/api/mission/run", json={"mission_id": mid}).json()
        assert old["outcome"] == "accepted"
        if not late:
            pending[0].fulfill(json=old)
            pw.expect(page.locator("#form-msg")).to_contain_text("허용됨")
        mock_a.mission_id = "new-mission"
        mock_a.run_authorized = False
        streams[0].send(http.get("/api/state").text)
        page.wait_for_function("S.snap.a_state.mission_id === 'new-mission'")
        if late:
            with page.expect_request_finished(lambda req: req.url.endswith("/api/mission/run")):
                pending[0].fulfill(json=old)
            page.evaluate("() => new Promise(resolve => requestAnimationFrame(() => requestAnimationFrame(resolve)))")
        assert "허용됨" not in page.locator("#form-msg").inner_text()
        assert page.locator("#run-btn").is_enabled()


@pytest.mark.parametrize("path,screen", [("/", "S"), ("/handoff", "H")])
def test_reconnect_delayed_first_frame_cannot_undo_new_socket_refresh(
        make_client, mock_a, path, screen):
    mock_a.bag_sensors = True
    http = make_client(mock_a)
    mission, step = waiting_step(http, mock_a)
    mock_a.set_sensor(1, True)
    old = {**http.get("/api/state").json(), "read_id": 1000}
    with dashboard(http, path, None, clock=True) as (page, streams, button):
        page.wait_for_function(f"{screen}.sock?.readyState === 1")
        streams[0].send(json.dumps(old))
        pending = []
        page.route("**/api/handoffs", lambda route: pending.append(route))
        with page.expect_request("**/api/handoffs"):
            button.click()
        streams[0].close()
        page.wait_for_function(f"!{screen}.ws")
        page.clock.run_for(2200)
        page.wait_for_function(f"{screen}.sock?.readyState === 1")

        # 재시작한 E의 첫 방송이 지연되는 동안 인계와 새 연결의 HTTP 조회가 끝난다.
        with http.websocket_connect("/ws") as other:
            delayed = other.receive_json()
        rec = http.post("/api/handoffs", json={"mission_id": mission, "step_id": step}).json()
        assert rec["status"] == "ACCEPTED"
        pending[0].fulfill(json=rec)
        page.wait_for_function(f"!{screen}.submitting")
        assert not page.evaluate(f"{screen}.snap.a_state.waiting_confirmation")
        assert delayed["read_id"] < page.evaluate(f"{screen}.snap.read_id") < old["read_id"]

        page.evaluate(f"{screen}.sock.addEventListener('message', () => window.replayed = true)")
        streams[-1].send(json.dumps(delayed))
        page.wait_for_function("window.replayed")
        assert not button.is_visible() or button.is_disabled()
        assert not page.evaluate(f"{screen}.snap.a_state.waiting_confirmation")
        streams[-1].send(http.get("/api/state").text)
        page.wait_for_function(f"{screen}.ws")
        assert mock_a.handoff_accept_count[step] == 1


def test_dashboard_distinguishes_registered_order_from_movement(make_client, mock_a):
    http = make_client(mock_a)
    assert http.post("/api/job-requests", json={"pickup": "PICKUP_1", "dropoff": "DROP_1"}).status_code == 201
    snap = http.get("/api/state").json()
    assert snap["a_state"]["mission_status"] == "active"
    with dashboard(http, "/", snap) as (page, streams, _):
        status = page.locator("#mission-status")
        pw.expect(page.locator("#run-btn")).to_be_enabled()
        assert status.inner_text() == "대기"
        assert page.locator("#run-state").inner_text() == "실행 요청 전"
        assert not mock_a.run_authorized

        with page.expect_response("**/api/mission/run"):
            page.locator("#run-btn").click()
        streams[0].send(http.get("/api/state").text)
        pw.expect(page.locator("#run-state")).to_have_text("승인됨")
        assert status.inner_text() == "대기"
        goal = mock_a.claim_next_goal()
        streams[0].send(http.get("/api/state").text)
        pw.expect(status).to_have_text("운행 중")
        assert mock_a.arrive(goal["step_id"])
        streams[0].send(http.get("/api/state").text)
        pw.expect(status).to_have_text("인계 대기")


def test_dashboard_handoff_guidance_follows_sensors(make_client, mock_a):
    mock_a.bag_sensors = False
    http = make_client(mock_a)
    waiting_step(http, mock_a)
    with dashboard(http, "/", http.get("/api/state").json()) as (page, streams, button):
        pw.expect(button).to_be_enabled()
        hint = page.locator("#run-btn + p")
        assert "현장 인계 화면" not in hint.inner_text()
        assert "PC 관제 화면에서만" in hint.inner_text()
        mock_a.bag_sensors = True
        streams[0].send(http.get("/api/state").text)
        pw.expect(hint).to_contain_text("현장 인계 화면")
        pw.expect(button).to_be_disabled()


@pytest.mark.parametrize("path", ["/", "/handoff"])
def test_unapproved_claim_is_not_evidence_of_motion(make_client, mock_a, path):
    mock_a.bag_sensors = True
    http = make_client(mock_a)
    assert http.post("/api/job-requests", json={"pickup": "PICKUP_1", "dropoff": "DROP_1"}).status_code == 201
    run_mission(http, mock_a)
    goal = mock_a.claim_next_goal()
    # A가 목표를 선점한 뒤 UUID 저장에 실패하면 송신 없이 실행 승인이 해제된다.
    mock_a.run_authorized = False
    snap = http.get("/api/state").json()
    assert snap["a_state"]["current_goal"] == goal
    pc = path == "/"
    with dashboard(http, path, snap) as (page, streams, button):
        status = page.locator("#now-status" if pc else "#say")
        pw.expect(status).to_contain_text("주행 상태 확인 필요", timeout=1500)
        assert not button.is_visible() or button.is_disabled()
        if pc:
            assert page.locator("#mission-status").inner_text() == "주행 상태 확인 필요"
            assert page.locator("#run-state").inner_text() == "실행 미승인"
            jobs = page.locator("#job-table tbody")
            assert "이동 중" not in jobs.inner_text() and "운행 중" not in jobs.inner_text()
            assert page.locator("#run-btn").is_enabled()

        # 도착 후에는 재시작 복구로 재승인이 필요한 경우만 새 인계를 막는다.
        assert mock_a.arrive(goal["step_id"])
        mock_a.set_sensor(1, True)
        snap = http.get("/api/state").json()
        state = snap["a_state"]
        assert state["waiting_confirmation"] and not state["run_authorized"]
        state["handoff_requires_run"] = True
        streams[0].send(json.dumps(snap))
        pw.expect(page.locator("#now-action" if pc else "#btn")).to_contain_text("승인")
        pw.expect(button).to_be_disabled()
        if pc:
            pw.expect(page.locator("#mission-status")).to_have_text("인계 대기")
            assert "운행 중" not in jobs.inner_text()
        state["handoff_requires_run"] = False
        streams[0].send(json.dumps(snap))
        pw.expect(button).to_be_enabled()


@pytest.mark.parametrize("dropoff", [False, True])
def test_mobile_handoff_needs_run_approval_to_depart(make_client, mock_a, dropoff):
    mock_a.bag_sensors = True
    http = make_client(mock_a)
    mission, pickup = waiting_step(http, mock_a)
    mock_a.set_sensor(1, True)
    if dropoff:
        http.post("/api/handoffs", json={"mission_id": mission, "step_id": pickup}).raise_for_status()
        assert mock_a.arrive(mock_a.claim_next_goal()["step_id"])
        mock_a.set_sensor(1, False)

    # 도착 후 실행 승인이 풀려도 인계는 가능하다. 출발은 관제 재승인을 기다린다.
    mock_a.run_authorized = False
    with dashboard(http, "/handoff", http.get("/api/state").json()) as (page, streams, button):
        pw.expect(button).to_be_enabled()
        note = page.locator("#note")
        pw.expect(note).to_contain_text("관제 재승인", timeout=1500)
        run_mission(http, mock_a)
        streams[0].send(http.get("/api/state").text)
        pw.expect(note).to_contain_text("HOME으로 복귀" if dropoff else "다음 지점으로 출발")


def test_sim_dashboard_does_not_assume_airport(db_path, mock_a, tmp_path):
    from fastapi.testclient import TestClient
    from app.main import create_app

    points = tmp_path / "waypoints.yaml"
    points.write_text("waypoints:\n  HOME: {x: 0, y: 0}\n  S1: {x: 1, y: 0}\n  G1: {x: 2, y: 0}\n")
    app = create_app(db_path, mock_a, run_mode="SIM", waypoints_file=points, map_file="", auto_sync=False)
    with TestClient(app) as http, dashboard(http, "/", None) as (page, _, _):
        pw.expect(page.locator("#wp-count")).to_have_text("3개 지점")
        assert page.locator("#mode-badge").inner_text() == "SIM"
        assert page.locator(".area-map h2").inner_text().startswith("운행 지도")


@pytest.mark.parametrize("path,screen", [("/", "S"), ("/handoff", "H")])
def test_arrival_waits_for_new_sensor_sample(make_client, mock_a, path, screen):
    mock_a.bag_sensors = True
    http = make_client(mock_a)
    waiting_step(http, mock_a)
    snap = http.get("/api/state").json()
    slots = snap["a_state"]["bag_slots"]
    with dashboard(http, path, None) as (page, streams, button):
        page.wait_for_function(f"{screen}.sock?.readyState === 1")

        def send(**fields):
            slots.update(fields)
            snap["read_id"] += 1
            streams[-1].send(json.dumps(snap))
            page.wait_for_function(f"{screen}.snap?.read_id === {snap['read_id']}")

        send(observed_after_arrival=False, handoff_ready=False)
        pw.expect(button).to_be_disabled()
        hint = page.locator("#now-action" if path == "/" else "#note")
        pw.expect(hint).to_contain_text("가방은 그대로 두세요")
        # 이전 칸 정보가 준비 완료로 남아 있어도 도착 후 표본이 우선이다.
        send(occupied=[True, False], handoff_ready=True)
        pw.expect(button).to_be_disabled()
        send(observed_after_arrival=True, occupied=None)
        pw.expect(button).to_be_disabled()
        send(occupied=[True, False])
        pw.expect(button).to_be_enabled()


def test_phone_order_survives_lost_response_and_reload_without_starting(make_client, mock_a):
    mock_a.bag_sensors = True
    http = make_client(mock_a)
    sent = []
    with dashboard(http, "/handoff", http.get("/api/state").json()) as (page, _, _):
        def register(route):
            sent.append(route.request.post_data_json)
            response = http.post("/api/job-requests", json=sent[-1])
            assert response.json()["status"] == "ACCEPTED"
            if len(sent) == 1:
                route.abort()  # A는 이미 접수했지만 휴대폰은 응답을 받지 못했다.
            else:
                route.fulfill(status=response.status_code, json=response.json())

        page.route("**/api/job-requests", register)
        page.locator("#po-open").click(timeout=5000)
        page.locator("#po-pick [data-id=PICKUP_1]").click()
        page.locator("#po-drop [data-id=DROP_1]").click()
        submit = page.locator("#po-btn")
        pw.expect(submit).to_be_in_viewport(ratio=1)
        submit.click(timeout=5000)
        pw.expect(submit).to_have_text("같은 요청 확인")
        page.reload()
        pw.expect(submit).to_have_text("같은 요청 확인")
        pw.expect(page.locator("#po-pick button").first).to_be_disabled()
        submit.click(timeout=5000)
        pw.expect(page.locator("#po-msg")).to_contain_text("등록됨")
        assert len(sent) == 2 and sent[0] == sent[1] and sent[0]["intent_id"]
        state = http.get("/api/state").json()["a_state"]
        assert len({s["job_id"] for s in state["steps"]}) == 1
        assert not state["run_authorized"] and not state["current_goal"]


def test_control_desk_stops_but_never_dispatches_or_confirms(db_path, monkeypatch):
    from fastapi.testclient import TestClient
    from app.main import create_app, DEFAULT_WAYPOINTS
    from .test_dispatch import order

    monkeypatch.setenv("MOCK_BAG_SLOTS", "1")
    app = create_app(db_path, run_mode="MOCK", waypoints_file=DEFAULT_WAYPOINTS["SIM"],
                     nav_mode="OFF", auto_sync=False)
    robot = app.state.client
    robot.auto_run = robot.sensor_auto = False
    with TestClient(app) as http:
        order(http, "S4", "G8")
        robot.tick()
        with dashboard(http, "/", http.get("/api/state").json()) as (page, streams, action):
            def refresh():
                streams[0].send(json.dumps(http.get("/api/state").json()))

            pw.expect(page.locator("#hold-btn")).to_be_enabled()
            pw.expect(page.locator("#run-btn")).to_be_hidden()
            pw.expect(page.locator("#job-form")).to_be_hidden()
            page.locator("#hold-btn").click()
            pw.expect(page.locator("#mission-status")).to_have_text("관제 정지 중")
            assert robot.hold_id and not robot.run_authorized
            robot.set_sensor(1, None)
            refresh()
            pw.expect(page.locator("#release-btn")).to_be_disabled()
            robot.set_sensor(1, False)
            refresh()
            page.once("dialog", lambda dialog: dialog.accept())
            page.locator("#release-btn").click()
            pw.expect(page.locator("#hold-btn")).to_be_enabled()
            assert robot.run_authorized and not robot.hold_id
            robot.tick()
            robot.move["t0"] -= robot.move["dur"]
            robot.tick()
            robot.set_sensor(1, True)
            refresh()
            pw.expect(page.locator("#now-action")).to_contain_text("휴대폰")
            pw.expect(action).to_have_count(0)
