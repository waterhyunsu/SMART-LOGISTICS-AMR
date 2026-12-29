"""MOCK 가상 적재함 2칸 (bag_slots). 실물 적외선 센서 도착 전 화면 시연용.
필드 이름·의미는 관제화면·S24 인계화면 개발 요청서 §3을 따른다 (A 게이트웨이 bag_slots 코드는 아직 main에 없음)."""
import pytest
from .conftest import waiting_step

from app.main import load_waypoints
from app.mock_mission import MockMissionManager


@pytest.fixture
def mock_a():
    """두 칸 모드 A 대역 (A monitor_bag_slots:=true 와 같은 규칙). 자동 센서 변경은 끄고 테스트가 직접 바꾼다."""
    a = MockMissionManager(load_waypoints(), auto_run=False, run_id="", bag_sensors=True)
    a.sensor_auto = False
    return a


def slots(http):
    return http.get("/api/state").json()["a_state"]["bag_slots"]


def handoff(http, mid, step, expect="ACCEPTED"):
    r = http.post("/api/handoffs", json={"mission_id": mid, "step_id": step})
    assert r.status_code == 201 and r.json()["status"] == expect, r.text


def next_waiting(a):
    goal = a.claim_next_goal()
    assert goal and goal["step_id"] and a.arrive(goal["step_id"])
    return goal["step_id"]


def test_pickup_targets_first_empty_slot_and_needs_sensor(make_client, mock_a):
    http = make_client(mock_a)
    mid, step = waiting_step(http, mock_a)
    b = slots(http)
    assert b["target_slot"] == 1 and b["jobs"] == [None, None] and b["occupied"] == [False, False]
    assert b["handoff_ready"] is False                     # 아직 넣지 않음
    http.post("/api/mock/sensors", json={"slot": 1, "value": True})
    b = slots(http)
    assert b["handoff_ready"] is True and b["alarm"] is False


def test_accepted_pickup_records_job_and_dropoff_clears_it(make_client, mock_a):
    http = make_client(mock_a)
    mid, step = waiting_step(http, mock_a)
    http.post("/api/mock/sensors", json={"slot": 1, "value": True})
    handoff(http, mid, step)
    job = step.rsplit("-", 1)[0]
    b = slots(http)
    assert b["jobs"] == [job, None] and b["target_slot"] is None and b["dispatch_ready"] is True

    drop = next_waiting(mock_a)
    b = slots(http)
    assert b["target_slot"] == 1 and b["handoff_ready"] is False   # 하역: 비워야 준비
    http.post("/api/mock/sensors", json={"slot": 1, "value": False})
    assert slots(http)["handoff_ready"] is True
    handoff(http, mid, drop)
    assert slots(http)["jobs"] == [None, None]


def test_second_order_goes_to_slot_two_while_first_is_aboard(make_client, mock_a):
    http = make_client(mock_a)
    mid, first = waiting_step(http, mock_a)
    http.post("/api/job-requests", json={"pickup": "PICKUP_1", "dropoff": "DROP_1"})
    http.post("/api/mock/sensors", json={"slot": 1, "value": True})
    handoff(http, mid, first)
    job1 = first.rsplit("-", 1)[0]
    second = next(s for s in mock_a.order if s.endswith("PICKUP"))
    mock_a.order = [second] + [s for s in mock_a.order if s != second]   # C가 두 번째 적재를 먼저 승인한 경우
    assert next_waiting(mock_a) == second
    b = slots(http)
    assert b["target_slot"] == 2 and b["jobs"][0] == job1 and b["alarm"] is False
    http.post("/api/mock/sensors", json={"slot": 2, "value": True})
    handoff(http, mid, second)
    assert slots(http)["jobs"] == [job1, second.rsplit("-", 1)[0]]


def test_wrong_slot_change_raises_alarm_and_handoff_is_rejected(make_client, mock_a):
    http = make_client(mock_a)
    mid, step = waiting_step(http, mock_a)
    http.post("/api/mock/sensors", json={"slot": 1, "value": True})
    handoff(http, mid, step)
    drop = next_waiting(mock_a)
    http.post("/api/mock/sensors", json={"slot": 1, "value": False})
    http.post("/api/mock/sensors", json={"slot": 2, "value": True})   # 대상이 아닌 2번 칸에 물건
    b = slots(http)
    assert b["alarm"] is True and b["handoff_ready"] is False and b["dispatch_ready"] is False
    handoff(http, mid, drop, expect="REJECTED")                        # A와 같게 센서 조건이 안 맞으면 거부


def test_handoff_without_sensor_change_is_rejected(make_client, mock_a):
    http = make_client(mock_a)
    mid, step = waiting_step(http, mock_a)
    handoff(http, mid, step, expect="REJECTED")
    http.post("/api/mock/sensors", json={"slot": 1, "value": True})
    handoff(http, mid, step)                                            # 새 요청으로 다시 누르면 수락


def test_other_slot_unknown_blocks_handoff(make_client, mock_a):
    http = make_client(mock_a)
    waiting_step(http, mock_a)
    http.post("/api/mock/sensors", json={"slot": 1, "value": True})
    http.post("/api/mock/sensors", json={"slot": 2, "value": None})
    b = slots(http)
    assert b["handoff_ready"] is False and b["alarm"] is False


def test_dispatch_waits_until_slots_match(make_client, mock_a):
    http = make_client(mock_a)
    http.post("/api/job-requests", json={"pickup": "PICKUP_1", "dropoff": "DROP_1"})
    http.post("/api/mock/sensors", json={"slot": 2, "value": True})    # 출발 전 빈 칸에 물건
    r = http.post("/api/mission/run", json={"mission_id": mock_a.mission_id}).json()
    assert r["outcome"] == "rejected" and "bag sensors" in r["reason"]
    http.post("/api/mock/sensors", json={"slot": 2, "value": False})
    assert http.post("/api/mission/run", json={"mission_id": mock_a.mission_id}).json()["outcome"] == "accepted"


def test_unknown_sensor_is_not_ready(make_client, mock_a):
    http = make_client(mock_a)
    waiting_step(http, mock_a)
    http.post("/api/mock/sensors", json={"slot": 1, "value": None})
    b = slots(http)
    assert b["occupied"][0] is None and b["handoff_ready"] is False


def test_sensors_disabled_removes_bag_slots_and_manual_handoff_still_works(make_client, mock_a):
    mock_a.sensor_auto = True
    http = make_client(mock_a)
    http.post("/api/mock/sensors", json={"enabled": False})
    mid, step = waiting_step(http, mock_a)
    assert "bag_slots" not in http.get("/api/state").json()["a_state"]
    handoff(http, mid, step)                                            # 센서 미사용 → 기존 수동 인계


def test_auto_sensor_fills_target_after_arrival(make_client, mock_a, monkeypatch):
    import app.mock_mission as mm
    mock_a.sensor_auto = True
    http = make_client(mock_a)
    waiting_step(http, mock_a)
    t = mm.time.monotonic()
    monkeypatch.setattr(mm.time, "monotonic", lambda: t + 2)
    mock_a._auto_sensor()
    assert slots(http)["handoff_ready"] is True


def test_sensor_endpoint_validates_slot(make_client, mock_a):
    http = make_client(mock_a)
    assert http.post("/api/mock/sensors", json={"slot": 3, "value": True}).status_code == 422


def test_handoff_page_is_served_with_shared_judgement(make_client, mock_a):
    """현장 인계 화면 /handoff 는 같은 서버에서 열리고, PC와 같은 판정(common.js)을 쓴다."""
    http = make_client(mock_a)
    r = http.get("/handoff")
    assert r.status_code == 200 and "수하물 인계" in r.text
    assert "/common.js" in r.text and "/handoff.js" in r.text
    assert http.get("/handoff.js").status_code == 200 and http.get("/handoff.css").status_code == 200
    assert "judgeHandoff" in http.get("/common.js").text


def test_screen_files_are_never_served_stale(make_client, mock_a):
    """화면 파일은 Cache-Control: no-cache — 수정 후 휴대폰·PC가 옛 화면(예: 지운 안내 문구)을 계속 쓰지 않는다.
    바뀌지 않은 파일은 ETag 재확인으로 304 를 받는다."""
    http = make_client(mock_a)
    for path in ("/", "/handoff", "/handoff.js", "/handoff.css", "/common.js", "/app.js", "/style.css"):
        r = http.get(path)
        assert r.status_code == 200 and r.headers.get("cache-control") == "no-cache", path
    etag = http.get("/handoff.js").headers["etag"]
    assert http.get("/handoff.js", headers={"If-None-Match": etag}).status_code == 304
    assert "가로로 돌려" not in http.get("/handoff").text


def test_alarm_from_travel_stays_until_slots_match_assignment(make_client, mock_a):
    """A 44ecf8b 와 같게: 이동 중 바뀐 칸 경보는 도착 후에도 남고, 두 칸이 배정과 정확히 같아져야 풀린다."""
    http = make_client(mock_a)
    mid, step = waiting_step(http, mock_a)
    http.post("/api/mock/sensors", json={"slot": 1, "value": True})
    handoff(http, mid, step)
    mock_a.claim_next_goal()                                           # 다음 목표로 이동 중 (대기 아님)
    http.post("/api/mock/sensors", json={"slot": 2, "value": True})    # 이동 중 빈 2번 칸에 물건
    assert slots(http)["alarm"] is True
    mock_a.arrive(mock_a.current)                                      # 그대로 도착
    b = slots(http)
    assert b["alarm"] is True and b["handoff_ready"] is False          # 경보 유지
    http.post("/api/mock/sensors", json={"slot": 2, "value": False})   # 배정대로 되돌림
    assert slots(http)["alarm"] is False


def test_mock_unloading_clock_and_sensor_break(make_client, mock_a):
    now = [100.]
    mock_a._alert_clock = lambda: now[0]
    http = make_client(mock_a)
    mid, pickup = waiting_step(http, mock_a)
    now[0] += 60
    assert "unloading_alert" not in http.get("/api/state").json()["a_state"]
    mock_a.set_sensor(1, True)
    handoff(http, mid, pickup)
    drop = next_waiting(mock_a)

    def state():
        return http.get("/api/state").json()["a_state"]

    now[0] += 29
    assert "unloading_alert" not in state()
    now[0] += 1
    staff = state()["unloading_alert"]
    assert staff["step_id"] == drop and staff["target_slot"] == 1
    assert staff["attempt_id"] == state()["current_goal"]["attempt_id"]
    assert staff["level"] == "staff" and staff["elapsed_sec"] == 30
    now[0] += 29
    assert state()["unloading_alert"]["alert_id"] == staff["alert_id"]
    mock_a.set_sensor(2, None)
    mock_a.set_sensor(2, False)
    now[0] += 1
    assert "unloading_alert" not in state()
    now[0] += 59
    control = state()["unloading_alert"]
    assert control["level"] == "control" and control["alert_id"] != staff["alert_id"]
    mock_a.set_sensor(1, False)
    assert "unloading_alert" not in state()
    assert state()["waiting_confirmation"] and state()["bag_slots"]["handoff_ready"]
