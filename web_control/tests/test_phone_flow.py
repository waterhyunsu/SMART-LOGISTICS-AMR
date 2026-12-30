"""자동 배차 휴대폰에서 같은 지점의 서로 다른 주문과 인계를 구별한다."""
import json

import pytest
from fastapi.testclient import TestClient

from app.main import DEFAULT_WAYPOINTS, create_app
from .test_dispatch import order

pw = pytest.importorskip("playwright.sync_api")
from .test_handoff_browser import dashboard  # noqa: E402


@pytest.fixture
def airport(db_path, monkeypatch):
    monkeypatch.setenv("MOCK_BAG_SLOTS", "1")
    app = create_app(db_path, run_mode="MOCK", waypoints_file=DEFAULT_WAYPOINTS["SIM"],
                     nav_mode="OFF", auto_sync=False)
    robot = app.state.client
    robot.auto_run = robot.sensor_auto = False
    with TestClient(app) as http:
        yield http, robot


def test_auto_dispatch_does_not_offer_manual_navigation(airport):
    http, robot = airport
    with dashboard(http, "/handoff", http.get("/api/state").json()) as (page, streams, _):
        pw.expect(page.locator("#po-open")).to_be_visible()
        assert not page.locator("#navgo").is_visible()
        assert not page.locator("#navframe").get_attribute("src")
        robot.set_sensor(2, None)
        streams[0].send(http.get("/api/state").text)
        pw.expect(page.locator("#say")).to_contain_text("2번 칸")
        assert "무적재 이동" not in page.locator("#sub").inner_text()
        assert "비워" not in page.locator("#say").inner_text()


def test_touch_survives_a_state_broadcast(airport):
    http, _ = airport
    with dashboard(http, "/handoff", http.get("/api/state").json()) as (page, streams, _):
        page.locator("#po-open").tap()
        chip = page.locator("#po-drop [data-id=G8]")
        box = chip.bounding_box()
        page.mouse.move(box["x"] + box["width"] / 2, box["y"] + box["height"] / 2)
        page.mouse.down()
        snapshot = http.get("/api/state")
        streams[0].send(snapshot.text)
        page.wait_for_function("n => H.snap.read_id === n", arg=snapshot.json()["read_id"])
        page.mouse.up()
        assert chip.get_attribute("aria-pressed") == "true"
        assert box["height"] >= 44
        for selector in ("#po-pick", "#po-drop", "#po-btn", "#po-close"):
            pw.expect(page.locator(selector)).to_be_in_viewport(ratio=1)


@pytest.mark.parametrize("width,height", [(780, 360), (844, 390)])
def test_two_orders_at_same_stop_follow_current_goal_and_slot(airport, width, height):
    http, robot = airport
    first = order(http, "S4", "G8")
    robot.tick()
    with dashboard(http, "/handoff", http.get("/api/state").json()) as (page, streams, confirm):
        page.set_default_timeout(3000)
        page.set_viewport_size({"width": width, "height": height})

        def update():
            snap = http.get("/api/state")
            streams[0].send(snap.text)
            page.wait_for_function("n => H.snap.read_id === n", arg=snap.json()["read_id"])

        trip = page.locator("#trip-next")
        pw.expect(page.locator("#say")).to_contain_text("S4")
        pw.expect(trip).to_contain_text("G8")
        page.locator("#po-open").tap()
        page.locator("#po-pick [data-id=S4]").tap()
        page.locator("#po-drop [data-id=G8]").tap()
        pw.expect(page.locator("#po-btn")).to_contain_text("별도 짐", timeout=800)
        pw.expect(page.locator("#po-btn")).to_be_in_viewport(ratio=1)
        page.locator("#po-btn").tap()
        pw.expect(trip).to_contain_text("인계 후")
        assert "G8" not in trip.inner_text()
        assert first[-4:].upper() in page.locator("#order").inner_text()
        second, = {st["job_id"] for st in robot.steps.values()} - {first}
        robot.tick()
        robot.arrive(robot.current)
        robot.set_sensor(1, True)
        update()
        pw.expect(confirm).to_be_enabled()
        assert "인계 후" in page.locator("#note").inner_text()
        confirm.tap()
        pw.expect(trip).to_contain_text("S4")
        assert "첫 목적지" not in trip.inner_text()
        assert second[-4:].upper() in trip.inner_text()

        # SIM은 좌표만 보내며 위치 이름은 없다. 다음 목표 선점 전에도 같은 곳을 떠난다고 알리지 않는다.
        snap = http.get("/api/state").json()
        snap["a_state"]["robot"].pop("at")
        streams[0].send(json.dumps(snap))
        page.wait_for_function("n => H.snap.read_id === n", arg=snap["read_id"])
        assert "같은 지점" in trip.inner_text()
        assert "출발" not in page.locator("#sub").inner_text()
        robot.tick()
        update()
        pw.expect(confirm).to_be_disabled()
        pw.expect(page.locator("#slots .target")).to_contain_text("2번 칸")
        robot.set_sensor(2, True)
        update()
        pw.expect(confirm).to_be_enabled()
        mid = {"mission_id": robot.mission_id}
        hold = http.post("/api/mission/hold", json=mid).json()
        update()
        pw.expect(confirm).to_be_disabled()
        pw.expect(trip).to_be_hidden()
        pw.expect(page.locator("#where")).to_contain_text("관제 정지")
        http.post("/api/mission/release", json=dict(mid, hold_id=hold["hold_id"])).raise_for_status()
        update()
        pw.expect(confirm).to_be_enabled()
        confirm.tap()
        pw.expect(trip).to_contain_text("G8")

        robot.tick()
        update()
        pw.expect(page.locator("#say")).to_contain_text("G8")
        assert "같은 지점" in trip.inner_text() and "다음" in trip.inner_text()
        robot.arrive(robot.current)
        update()
        slot = robot.target_slot()
        other = 3 - slot
        assert f"{other}번 칸" in trip.inner_text()
        assert robot.slot_jobs[other - 1][-4:].upper() in trip.inner_text()
        robot.set_sensor(other, False)
        update()
        pw.expect(confirm).to_be_disabled()
        robot.set_sensor(other, True)
        robot.set_sensor(slot, False)
        update()
        pw.expect(confirm).to_be_enabled()
        for selector in ("#order", "#where", "#say", "#trip-next", "#slots", "#btn", "#note"):
            pw.expect(page.locator(selector)).to_be_in_viewport(ratio=1)
        confirm.tap()
        pw.expect(confirm).to_be_hidden()
        robot.tick()
        update()
        pw.expect(trip).to_contain_text("HOME")
        robot.set_sensor(other, False)
        update()
        pw.expect(confirm).to_have_text(f"{other}번 칸 짐 인수 확인")
        confirm.tap()
        pw.expect(page.locator("#say")).to_contain_text("HOME")
        assert len(http.get("/api/state").json()["handoffs"]) == 4
