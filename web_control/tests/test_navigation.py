"""강의실 무적재 이동 (docs/REAL_NAVIGATION_API.md v1) — A 로컬 MOCK 계약과 E 경로. 실차·A 서버 연결 없음."""
import asyncio

import pytest
from fastapi.testclient import TestClient

from app.main import create_app
from app.navigation import examples_v1
from app.navigation_mock import MockNavigationA

MAP = "classroom-example-01"


def cmd(cid, wp="S1", mp=MAP):
    return {"command_id": cid, "waypoint_id": wp, "map_revision": mp}


def run(coro):
    return asyncio.run(coro)


@pytest.fixture
def nav():
    a = MockNavigationA()
    a.fixture_ready(True)
    return a


@pytest.fixture
def web(db_path, mock_a):
    a = MockNavigationA()
    c = TestClient(create_app(db_path=db_path, client=mock_a, run_mode="MOCK", auto_sync=False, nav_client=a))
    c.__enter__()
    yield c, a, mock_a
    c.__exit__(None, None, None)


# ------------------------------------------------------------ A MOCK 계약
def test_context_shapes_follow_openapi(nav):
    st, ctx = run(nav.context())
    assert st == 200 and ctx["ready"] is True and ctx["blocked_reason"] is None and ctx["active_command_id"] is None
    assert ctx["can_cancel"] is False and ctx["current_pose"]["frame_id"] == "map" and "S1" in ctx["waypoints"]
    run(nav.submit(cmd("A03")))
    st, ctx = run(nav.context())
    assert ctx["ready"] is False and ctx["blocked_reason"] == "owner_busy" and ctx["active_command_id"] == "A03" and ctx["can_cancel"]
    nav.fixture_pose(False)
    nav.fixture_result("A03", nav.rows["A03"]["goal_uuid"], "ARRIVED")
    nav.fixture_pose(False)
    st, ctx = run(nav.context())
    assert ctx["current_pose"] is None and ctx["ready"] is False and ctx["blocked_reason"] == "not_ready"


def test_validation_and_http_errors(nav):
    assert run(nav.submit({"command_id": "A1", "waypoint_id": "S1"}))[0] == 422
    assert run(nav.submit({**cmd("A1"), "x_m": 1.0}))[1]["reason"] == "invalid_request"   # 좌표 등 다른 필드 거절
    assert run(nav.submit(cmd("bad id!")))[1] == {"error": "invalid_input", "reason": "invalid_id"}
    assert run(nav.submit(cmd("a" * 65)))[1]["reason"] == "invalid_id"
    assert run(nav.submit(cmd("A2", "s1")))[1] == {"error": "conflict", "reason": "unknown_stop_or_map"}   # 대소문자까지
    assert run(nav.get("nobody"))[0] == 404
    assert run(nav.cancel("nobody"))[1]["reason"] == "unknown_command"


def test_receipt_revision_and_duplicates(nav):
    st, r1 = run(nav.submit(cmd("A03")))
    assert st == 200 and r1["state"] == "ACCEPTED" and r1["revision"] == 1 and len(r1["goal_uuid"]) == 32
    assert run(nav.submit(cmd("A03")))[1] == r1                     # 같은 ID·내용 → 같은 영수증
    assert run(nav.submit(cmd("A03", "HOME")))[1]["reason"] == "command_id_conflict"
    assert run(nav.get("A03"))[1] == r1                             # 충돌이 영수증을 바꾸지 않음
    assert run(nav.submit(cmd("A04", "HOME")))[1]["reason"] == "owner_busy"
    nav.fixture_dispatch()
    assert run(nav.get("A03"))[1]["revision"] == 2
    assert run(nav.get("A03"))[1]["revision"] == 2                  # 같은 상태 재조회는 유지
    assert nav.accepts == 1


def test_stored_refusal_returned_on_lookup_and_late_duplicate_does_not_start(nav):
    run(nav.submit(cmd("A03")))
    assert run(nav.submit(cmd("A04", "HOME")))[1]["reason"] == "owner_busy"
    nav.fixture_result("A03", nav.rows["A03"]["goal_uuid"], "ARRIVED")
    st, b = run(nav.submit(cmd("A04", "HOME")))                     # 바쁜 시간이 끝난 뒤 늦게 온 중복
    assert (st, b["reason"]) == (409, "owner_busy") and nav.accepts == 1
    assert run(nav.get("A04")) == (409, {"error": "conflict", "reason": "owner_busy"})


def test_cancel_rules_and_race_with_arrival(nav):
    run(nav.submit(cmd("A03")))
    nav.fixture_dispatch()
    st, r = run(nav.cancel("A03"))
    assert st == 200 and r["state"] == "CANCELING"
    assert run(nav.cancel("A03"))[1] == r                           # 반복 취소 → 현재 영수증
    _, ctx = run(nav.context())
    assert ctx["can_cancel"] is False                               # 취소 중에는 다시 취소 버튼 없음
    assert nav.fixture_result("A03", r["goal_uuid"], "ARRIVED")     # 취소·도착 경합: 같은 목표의 검증된 결과(도착)
    assert run(nav.get("A03"))[1]["state"] == "ARRIVED"
    assert run(nav.cancel("A03"))[1]["state"] == "ARRIVED"          # 이미 확정 → 기존 결과


def test_cancel_unavailable_and_unconfirmed_stop(nav):
    run(nav.submit(cmd("A03")))
    nav.cancel_enabled = False
    assert run(nav.cancel("A03")) == (409, {"error": "conflict", "reason": "cancel_unavailable"})
    assert run(nav.get("A03"))[1]["state"] == "ACCEPTED"            # 취소 거절은 영수증을 바꾸지 않음
    nav.cancel_enabled = True
    run(nav.cancel("A03"))
    nav.fixture_result("A03", nav.rows["A03"]["goal_uuid"], "CANCELED", stop_confirmed=False)
    assert run(nav.get("A03"))[1]["state"] == "REVIEW"              # 정지 미확인 → REVIEW


def test_canceled_without_cancel_request_is_contradiction(nav):
    run(nav.submit(cmd("A03")))
    nav.fixture_result("A03", nav.rows["A03"]["goal_uuid"], "CANCELED")
    assert run(nav.get("A03"))[1]["state"] == "REVIEW"


def test_failed_needs_new_readiness_and_stale_uuid_ignored(nav):
    run(nav.submit(cmd("A03")))
    assert not nav.fixture_result("A03", "0" * 32, "ARRIVED")
    nav.fixture_result("A03", nav.rows["A03"]["goal_uuid"], "FAILED")
    assert run(nav.get("A03"))[1]["state"] == "FAILED"
    assert run(nav.submit(cmd("A05", "HOME")))[1]["reason"] == "not_ready"
    nav.fixture_ready(True)
    assert run(nav.submit(cmd("A06", "HOME")))[0] == 200


def test_restart_review_ignores_late_arrival_until_closed(nav):
    run(nav.submit(cmd("A06")))
    nav.fixture_restart()
    assert not nav.fixture_result("A06", nav.rows["A06"]["goal_uuid"], "ARRIVED")
    _, ctx = run(nav.context())
    assert ctx["blocked_reason"] == "review" and ctx["active_command_id"] == "A06" and not ctx["can_cancel"]
    assert run(nav.submit(cmd("A07", "HOME")))[1]["reason"] == "not_ready"
    assert nav.fixture_close_review()
    assert run(nav.get("A06"))[1]["state"] == "CLOSED_UNCONFIRMED"
    _, ctx = run(nav.context())
    assert ctx["current_pose"] is None and ctx["ready"] is False    # 위치 다시 확인 전까지 잠금


def test_retired_only_without_record(nav):
    run(nav.submit(cmd("A03")))
    assert not nav.fixture_retire("A03")
    assert nav.fixture_retire("LOST1")
    assert run(nav.get("LOST1"))[1]["reason"] == "retired_command"
    assert run(nav.submit(cmd("LOST1")))[1]["reason"] == "retired_command"
    assert run(nav.cancel("LOST1"))[1]["reason"] == "retired_command"


def test_logistics_mission_occupies_robot():
    busy = {"v": True}
    a = MockNavigationA(logistics_busy=lambda: busy["v"])
    a.fixture_ready(True)
    assert run(a.context())[1]["blocked_reason"] == "owner_busy"
    assert run(a.submit(cmd("A03")))[1]["reason"] == "owner_busy" and a.accepts == 0


def test_examples_converted_to_v1_http():
    ex = examples_v1()
    assert len(ex) == 13
    assert [(e["http"], e["body"].get("reason") or e["body"]["state"]) for e in ex] == [
        (409, "not_ready"), (409, "unknown_stop_or_map"), (200, "ACCEPTED"), (200, "ACCEPTED"), (409, "command_id_conflict"),
        (409, "owner_busy"), (200, "ACCEPTED"), (200, "ARRIVED"), (200, "ACCEPTED"), (200, "ARRIVED"), (200, "ACCEPTED"),
        (200, "REVIEW"), (409, "not_ready")]
    assert [e["body"].get("revision") for e in ex if e["http"] == 200] == [1, 1, 1, 2, 1, 2, 1, 2]


def test_examples_replayed_against_mock_give_same_http_and_states():
    """기존 13건 순서를 MOCK 계약으로 다시 실행 (UUID 는 무작위라 비교 제외)."""
    a, ex = MockNavigationA(), examples_v1()
    got = [run(a.submit(cmd("A01")))]
    a.fixture_ready(True)
    got += [run(a.submit(cmd("A02", "S1", "map-old"))), run(a.submit(cmd("A03"))), run(a.submit(cmd("A03"))),
            run(a.submit(cmd("A03", "HOME"))), run(a.submit(cmd("A04", "HOME")))]
    a.fixture_result("A03", "wrong" * 6 + "ab", "ARRIVED")
    got.append(run(a.get("A03")))
    a.fixture_result("A03", a.rows["A03"]["goal_uuid"], "ARRIVED")
    got.append(run(a.get("A03")))
    got.append(run(a.submit(cmd("A05", "HOME"))))
    a.fixture_result("A05", a.rows["A05"]["goal_uuid"], "ARRIVED")
    got.append(run(a.get("A05")))
    got.append(run(a.submit(cmd("A06"))))
    a.fixture_restart()
    a.fixture_result("A06", a.rows["A06"]["goal_uuid"], "ARRIVED")
    got.append(run(a.get("A06")))
    got.append(run(a.submit(cmd("A07", "HOME"))))
    strip = lambda b: {k: v for k, v in b.items() if k != "goal_uuid"}
    assert [(s, strip(b)) for s, b in got] == [(e["http"], strip(e["body"])) for e in ex]


# ------------------------------------------------------------ E 경로
def test_e_stores_before_forward_and_passes_status(web):
    http, a, _ = web
    r = http.post("/api/nav/commands", json=cmd("abc_1"))
    assert r.status_code == 409 and r.json()["reason"] == "not_ready"
    row = http.get("/api/nav/history").json()[0]
    assert row["command_id"] == "abc_1" and row["http_status"] == 409 and row["reason"] == "not_ready"
    a.fixture_ready(True)
    r = http.post("/api/nav/commands", json=cmd("abc_2"))
    assert r.status_code == 200 and r.json()["state"] == "ACCEPTED"
    assert r.headers["cache-control"] == "no-store"
    assert http.get("/api/nav/commands/abc_2").json()["revision"] == 1
    assert http.get("/api/nav/commands/zzz").status_code == 404
    assert http.post("/api/nav/commands/abc_2/cancel").json()["state"] == "CANCELING"
    assert http.get("/api/nav/context").json()["can_cancel"] is False


def test_e_lost_response_becomes_503_and_same_id_recovers(web):
    http, a, _ = web
    a.fixture_ready(True)
    a.drop_next = True
    r = http.post("/api/nav/commands", json=cmd("lost_1"))
    assert r.status_code == 503 and r.json() == {"error": "unconfirmed", "reason": "result_unknown"}
    row = http.get("/api/nav/history").json()[0]                              # 응답은 잃었지만 E가 같은 ID로 바로 조회
    assert row["command_id"] == "lost_1" and row["state"] == "ACCEPTED" and row["attempts"] == 1
    assert http.get("/api/nav/commands/lost_1").json()["state"] == "ACCEPTED"  # 같은 ID 조회
    assert http.post("/api/nav/commands", json=cmd("lost_1")).status_code == 200 and a.accepts == 1


def test_e_forwards_only_three_fields_and_rejects_others(web):
    http, a, _ = web
    a.fixture_ready(True)
    r = http.post("/api/nav/commands", json={**cmd("x1"), "goal_uuid": "f" * 32, "x_m": 1})
    assert r.status_code == 422 and a.accepts == 0
    assert http.post("/api/nav/commands", content=b"{bad").status_code == 422


def test_logistics_mission_blocks_navigation_and_existing_routes_unchanged(web):
    http, a, mock_a = web
    a.fixture_ready(True)
    http.post("/api/job-requests", json={"pickup": "PICKUP_1", "dropoff": "DROP_1"})
    mid = http.get("/api/state").json()["a_state"]["mission_id"]
    assert http.post("/api/mission/run", json={"mission_id": mid}).json()["outcome"] == "accepted"
    assert http.get("/api/nav/context").json()["blocked_reason"] == "owner_busy"
    assert http.post("/api/nav/commands", json=cmd("n1")).json()["reason"] == "owner_busy" and a.accepts == 0
    assert http.get("/navigate").status_code == 200 and http.get("/handoff").status_code == 200


def test_navigation_unavailable_locks_only_this_screen(db_path, mock_a):
    with TestClient(create_app(db_path=db_path, client=mock_a, run_mode="MOCK", auto_sync=False, nav_mode="REAL")) as http:
        assert http.get("/api/nav/config").json()["available"] is False
        assert http.get("/api/nav/context").status_code == 503
        assert http.post("/api/nav/commands", json=cmd("r1")).status_code == 503
        assert http.post("/api/nav/mock/ready", json={}).status_code in (404, 405)
        assert http.get("/api/state").status_code == 200                       # 물류는 그대로


def test_restart_does_not_bind_old_arrival_to_current_pose(db_path, mock_a):
    # S1 도착 뒤 물류가 로봇을 HOME으로 옮겼다. E만 같은 DB로 다시 연다.
    nav = MockNavigationA()
    nav.fixture_ready(True)

    def connect():
        return TestClient(create_app(db_path=db_path, client=mock_a, run_mode="MOCK",
                                     auto_sync=False, nav_client=nav))

    with connect() as web:
        r = web.post("/api/nav/commands", json=cmd("leg1")).json()
        assert nav.fixture_dispatch()
        assert nav.fixture_result("leg1", r["goal_uuid"], "ARRIVED")
        assert web.get("/api/nav/commands/leg1").json()["state"] == "ARRIVED"
    nav.fixture_pose(True)
    with connect() as reopened:
        summary = reopened.portal.call(reopened.app.state.nav_refresh)
        assert summary["arrival"] is None
        assert reopened.get("/api/nav/commands/leg1").json()["state"] == "ARRIVED"


@pytest.mark.parametrize("mode", ["AUTO", "A", "MOCK"])
def test_sim_never_enables_no_load_backend(db_path, mock_a, monkeypatch, mode):
    monkeypatch.setenv("NAV_MODE", mode)
    monkeypatch.setenv("NAV_A_URL", "http://127.0.0.1:1")
    nav = MockNavigationA()
    with TestClient(create_app(db_path=db_path, client=mock_a, run_mode="SIM",
                               auto_sync=False, nav_client=nav)) as http:
        assert http.get("/api/nav/config").json()["available"] is False
        assert http.post("/api/nav/commands", json=cmd("s1")).status_code == 503
        assert http.post("/api/nav/commands/s1/cancel").status_code == 503
        assert http.get("/api/nav/history").json() == []
        assert http.get("/api/state").status_code == 200
        assert nav.accepts == 0


def test_auto_uses_same_ledger_as_logistics(db_path, mock_a, monkeypatch):
    monkeypatch.setenv("NAV_A_URL", "http://127.0.0.1:1")
    mock_a.base_url = "http://127.0.0.1:2"
    app = create_app(db_path=db_path, client=mock_a, run_mode="MOCK",
                     auto_sync=False, nav_mode="AUTO")
    assert app.state.nav.base_url == mock_a.base_url
