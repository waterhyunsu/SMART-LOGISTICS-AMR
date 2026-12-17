"""운행 기록 (경고·정지·복구·도착). E는 A 상태가 바뀐 순간만 적는다 — 상태를 확정하지 않는다."""
from app.db import Database
from app.timeline import Timeline


def snap(**kw):
    a = {"mission_id": "M1", "mission_status": "active", "recovery_required": False, "bag_resume": None,
         "waiting_confirmation": False, "plan_status": "applied", "current_goal": None, "steps": [
             {"step_id": "J-1-PICKUP", "job_id": "JOB-1A2B", "kind": "PICKUP", "waypoint_id": "S4"}],
         "bag_slots": {"occupied": [False, False], "jobs": [None, None], "alarm": False}}
    conn = kw.pop("conn", True)
    for k, v in kw.items():
        if k in ("occupied", "jobs", "alarm"):
            a["bag_slots"][k] = v
        else:
            a[k] = v
    return {"a_connected": conn, "a_state": a}


def codes(tl):
    return [e["code"] for e in reversed(tl.recent())]


def test_first_observation_is_baseline_only(tmp_path):
    tl = Timeline(Database(tmp_path / "t.db"))
    assert tl.observe(snap(recovery_required=True)) is False   # 재시작 직후 상태는 기준으로만
    assert tl.recent() == []


def test_slot_stop_then_cleared(tmp_path):
    """빈 칸 감지로 정지 → 꺼냄: 정지는 'recovery_slot'으로 남아 화면이 '칸 정상 · 관제 확인'을 고를 수 있다."""
    tl = Timeline(Database(tmp_path / "t.db"))
    goal = {"waypoint_id": "S4", "step_id": "J-1-PICKUP"}
    tl.observe(snap(current_goal=goal))
    assert tl.observe(snap(current_goal=goal, recovery_required=True, alarm=True, occupied=[True, False]))
    tl.observe(snap(current_goal=goal, recovery_required=True, alarm=False, occupied=[False, False]))
    assert codes(tl) == ["recovery_slot", "slot_alarm_end"]
    assert "1번 칸 상태가 배정과 다름" in tl.recent()[-1]["text"]
    assert tl.observe(snap(current_goal=goal, recovery_required=True)) is False   # 같은 상태는 다시 적지 않음


def test_a_back_already_stopped_and_no_unpaired_ok(tmp_path):
    """A가 끊겼다 돌아왔는데 이미 정지 중 → 끊기기 전과 비교해 정지 시작을 남긴다 (12/10 SIM H2).
    E가 켜질 때 A가 아직 없거나 센서 미확인이었던 것은 '다시 받음'을 짝 없이 남기지 않는다."""
    tl = Timeline(Database(tmp_path / "t.db"))
    goal = {"waypoint_id": "G8", "step_id": "J-1-PICKUP"}
    tl.observe(snap(conn=False))                                      # E 시작 때 A 없음
    tl.observe(snap(current_goal=goal, occupied=[None, None]))        # 첫 연결 = 기준 (센서 미확인)
    tl.observe(snap(current_goal=goal))
    assert codes(tl) == []
    tl.observe(snap(conn=False))
    tl.observe(snap(current_goal=goal, recovery_required=True, mission_status="recovery_required"))
    assert codes(tl) == ["a_offline", "a_online", "recovery"]


def test_home_stop_and_a_offline(tmp_path):
    tl = Timeline(Database(tmp_path / "t.db"))
    home = {"waypoint_id": "HOME", "step_id": None}
    tl.observe(snap(mission_status="returning_home", current_goal=home))
    tl.observe(snap(mission_status="recovery_required", current_goal=home, recovery_required=True))
    tl.observe(snap(conn=False))
    tl.observe(snap(mission_status="returning_home", current_goal=home, recovery_required=True))
    assert codes(tl) == ["recovery_home", "a_offline", "a_online"]


def test_arrival_alarm_unknown_completed(tmp_path):
    tl = Timeline(Database(tmp_path / "t.db"))
    goal = {"waypoint_id": "S4", "step_id": "J-1-PICKUP"}
    tl.observe(snap(current_goal=goal))
    tl.observe(snap(current_goal=goal, alarm=True, occupied=[False, True]))           # 이동 중 2번 감지
    tl.observe(snap(current_goal=goal, waiting_confirmation=True, alarm=True, occupied=[False, True]))
    tl.observe(snap(current_goal=goal, waiting_confirmation=True, occupied=[False, None]))
    tl.observe(snap(current_goal=goal, waiting_confirmation=True))
    tl.observe(snap(mission_status="completed"))
    assert codes(tl) == ["slot_alarm", "arrived", "slot_alarm_end", "sensor_unknown", "sensor_ok", "completed"]
    rows = list(reversed(tl.recent()))
    assert rows[0]["text"] == "S4 이동 중 · 2번 칸 상태가 배정과 다름"
    assert rows[1]["text"] == "S4 도착 · 적재 대기 (#1A2B)"


def test_state_has_events_and_csv(make_client, mock_a):
    http = make_client(mock_a)
    assert http.get("/api/state").json()["events"] == []
    r = http.get("/api/events.csv")
    assert r.status_code == 200 and r.headers["content-type"].startswith("text/csv")
    assert r.text.lstrip("﻿").splitlines()[0] == "시각(UTC),구분,미션,상태,내용,오류·사유"
    http.post("/api/job-requests", json={"pickup": "PICKUP_1", "dropoff": "DROP_1"})
    assert ",주문," in http.get("/api/events.csv").text


def test_alarm_with_only_unknown_sensor_text(tmp_path):
    """경보는 켜졌는데 배정과 다른 칸이 없고 센서만 미확인 → '칸 칸' 같은 문구가 나오지 않는다."""
    tl = Timeline(Database(tmp_path / "t.db"))
    goal = {"waypoint_id": "S4", "step_id": "J-1-PICKUP"}
    tl.observe(snap(current_goal=goal))
    tl.observe(snap(current_goal=goal, alarm=True, occupied=[None, False]))
    assert list(reversed(tl.recent()))[0]["text"] == "S4 이동 중 · 칸 경보 (센서 확인 필요)"


def test_new_mission_never_inherits_previous_recovery_or_alarm(tmp_path):
    tl = Timeline(Database(tmp_path / "t.db"))
    tl.observe(snap())
    tl.observe(snap(recovery_required=True, alarm=True, occupied=[None, False]))
    tl.observe(snap(mission_id="M2"))
    assert not [r for r in tl.every() if r["mission_id"] == "M2"]
    tl.observe(snap(mission_id="M2", recovery_required=True))
    tl.observe(snap(mission_id="M2"))
    assert [e["code"] for e in tl.every() if e["mission_id"] == "M2"] == ["recovery", "recovery_end"]


def test_failed_observation_can_be_retried_without_half_written_events(tmp_path):
    import sqlite3
    import pytest

    db = Database(tmp_path / "t.db")
    tl = Timeline(db)
    tl.observe(snap())
    db.execute("""CREATE TRIGGER fail_second BEFORE INSERT ON state_events
                  WHEN NEW.code='sensor_unknown' BEGIN SELECT RAISE(ABORT,'busy'); END""")
    changed = snap(recovery_required=True, alarm=True, occupied=[None, False])
    with pytest.raises(sqlite3.IntegrityError, match="busy"):
        tl.observe(changed)
    assert tl.every() == []
    db.execute("DROP TRIGGER fail_second")
    assert tl.observe(changed)
    assert not tl.observe(changed)
    assert codes(tl) == ["recovery_slot", "sensor_unknown"]


def test_poll_retries_after_temporary_timeline_write_error(db_path):
    import asyncio
    from app.main import create_app

    async def scenario():
        first = asyncio.Event()
        failed = asyncio.Event()
        published = asyncio.Event()

        class Mission:
            async def snapshot(self):
                if not first.is_set():
                    first.set()
                    return {"mission_id": "M1", "mission_status": "active"}
                if failed.is_set():
                    published.set()
                return {"mission_id": "M1", "mission_status": "completed"}

        app = create_app(db_path, Mission(), run_mode="SIM", auto_sync=False)
        db = app.state.db
        db._conn.create_function("mark_failure", 0, lambda: failed.set())
        db.execute("""CREATE TRIGGER busy BEFORE INSERT ON state_events
                      BEGIN SELECT mark_failure(); SELECT RAISE(ABORT,'busy'); END""")
        async with app.router.lifespan_context(app):
            await asyncio.wait_for(failed.wait(), 2)
            db.execute("DROP TRIGGER busy")
            await asyncio.wait_for(published.wait(), 2)
            assert db.all("SELECT mission_id,code FROM state_events") == [{"mission_id": "M1", "code": "completed"}]

    asyncio.run(scenario())
