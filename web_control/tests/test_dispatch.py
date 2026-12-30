"""공항 시연의 접수·센서 인계·관제 정지를 PC 출발 요청 없이 검증한다."""
from uuid import uuid4

from fastapi.testclient import TestClient

from app.main import create_app, DEFAULT_WAYPOINTS


def order(http, pickup, dropoff):
    reply = http.post("/api/job-requests", json={
        "intent_id": uuid4().hex, "origin": "kiosk", "pickup": pickup, "dropoff": dropoff})
    assert reply.status_code == 201 and reply.json()["status"] == "ACCEPTED", reply.text
    return reply.json()["job_id"]


def test_dispatch_and_control(db_path, monkeypatch):
    monkeypatch.setenv("MOCK_BAG_SLOTS", "1")
    app = create_app(db_path, run_mode="MOCK", waypoints_file=DEFAULT_WAYPOINTS["SIM"],
                     nav_mode="OFF", auto_sync=False)
    a = app.state.client
    a.auto_run = a.sensor_auto = False  # 명시적 시간·센서 주입
    mid = {"mission_id": a.mission_id}
    with TestClient(app) as http:
        first = order(http, "S1", "G5")
        assert a.run_authorized
        a.tick()
        initial = a.current_goal()
        assert initial["waypoint_id"] == "S1"
        a.move["t0"] -= a.move["dur"] * 0.4
        a.tick()
        before = a.robot.copy()
        hold = http.post("/api/mission/hold", json=mid).json()
        assert hold["outcome"] == "accepted" and hold["hold_id"]
        assert http.post("/api/mission/hold", json=mid).json() == hold
        assert http.post("/api/mission/run", json=mid).json()["outcome"] == "rejected"
        second = order(http, "S2", "G6")
        a.tick()
        assert a.robot == before and a.current_goal() == initial
        assert not a.run_authorized and a.candidate and second in a.candidate[0]
        release = dict(mid, hold_id=hold["hold_id"])
        assert http.post("/api/mission/release", json=dict(mid, hold_id="old")).status_code == 409
        a.set_sensor(1, None)
        assert http.post("/api/mission/release", json=release).status_code == 409
        a.set_sensor(1, False)
        assert http.post("/api/mission/release", json=release).json()["outcome"] == "accepted"
        assert http.post("/api/mission/release", json=release).status_code == 409
        a.tick()
        assert abs(a.robot["x"] - before["x"]) < 0.1 and a.current_goal() == initial
        for _ in range(4):
            a.tick()
            if a.move:
                a.move["t0"] -= a.move["dur"]
                a.tick()
            assert a.waiting
            confirm = dict(mid, step_id=a.current)
            assert http.post("/api/handoffs", json=confirm).json()["status"] != "ACCEPTED"
            slot = a.target_slot()
            a.set_sensor(slot, not a.occupied[slot - 1])
            assert a.waiting
            assert http.post("/api/handoffs", json=confirm).json()["status"] == "ACCEPTED"
        assert a.job_status(first) == a.job_status(second) == "completed"
        # 마지막 인수와 다음 배차 사이에 정지해도 HOME 복귀를 재개할 수 있다.
        assert a.mission_status == "returning_home" and not a.current_goal()
        gap = http.post("/api/mission/hold", json=mid).json()
        assert http.post("/api/mission/release", json=dict(mid, hold_id=gap["hold_id"])).status_code == 200
        a.tick()
        assert a.current_goal()["waypoint_id"] == "HOME"
        returning = http.post("/api/mission/hold", json=mid).json()
        assert http.post("/api/mission/release", json=dict(mid, hold_id=returning["hold_id"])).json()["outcome"] == "accepted"
        a.tick()
        assert a.move and a.move["to"] == "HOME"
        a.move["t0"] -= a.move["dur"]
        a.tick()
        assert a.mission_status == "completed"
        a.set_sensor(1, None)
        a.tick()
        assert not a.run_authorized and a.hold_id is None


def test_dispatch_awaits_sensors_and_exclusive_control(db_path, monkeypatch):
    monkeypatch.setenv("MOCK_BAG_SLOTS", "1")
    app = create_app(db_path, run_mode="MOCK", waypoints_file=DEFAULT_WAYPOINTS["SIM"],
                     nav_mode="MOCK", auto_sync=False)
    a = app.state.client
    a.auto_run = False
    with TestClient(app) as http:
        a.set_sensor(2, None)
        app.state.nav.active = "moving"
        order(http, "S1", "G5")
        a.tick()
        assert not a.run_authorized
        a.set_sensor(2, False)
        a.tick()
        assert not a.run_authorized
        app.state.nav.active = None
        a.tick()
        assert a.run_authorized
        assert http.post("/api/mock/sensors", json={"enabled": False}).status_code == 409


def test_last_slot_reply_lost_never_adds_another_order(db_path, monkeypatch):
    monkeypatch.setenv("MOCK_BAG_SLOTS", "1")
    app = create_app(db_path, run_mode="MOCK", waypoints_file=DEFAULT_WAYPOINTS["SIM"],
                     nav_mode="OFF", auto_sync=False)
    a = app.state.client
    a.auto_run = False
    with TestClient(app) as http:
        for i in range(3):
            order(http, f"S{i+1}", "G8")
        a.drop_next_ack = True
        job = http.post("/api/job-requests", json={"pickup": "S4", "dropoff": "G8", "origin": "kiosk"}).json()
        assert job["status"] == "UNCONFIRMED" and job["mission_id"] == a.mission_id
        assert http.post("/api/job-requests/" + job["request_id"] + "/retry").json()["status"] == "ACCEPTED"
        assert len(a.steps) == 8
