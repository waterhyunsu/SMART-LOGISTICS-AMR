"""현장 휴대폰의 공항 MOCK 주문과 적재 안내를 실제 가로 뷰포트에서 검사한다."""
import pytest
from fastapi.testclient import TestClient

from app.main import DEFAULT_WAYPOINTS, create_app, load_waypoints
from app.mock_mission import MockMissionManager
from .conftest import waiting_step

pw = pytest.importorskip("playwright.sync_api")
from .test_handoff_browser import dashboard  # noqa: E402


@pytest.mark.parametrize("width,height", [(800, 360), (844, 390)])
def test_phone_order_and_arrival_fit_without_scrolling(db_path, width, height):
    points = DEFAULT_WAYPOINTS["SIM"]
    robot = MockMissionManager(load_waypoints(points), auto_run=False, run_id="")
    robot.bag_sensors = True
    app = create_app(db_path, robot, run_mode="MOCK", waypoints_file=points,
                     map_file="", auto_sync=False)
    with TestClient(app) as http:
        size = {"width": width, "height": height}
        with dashboard(http, "/handoff", http.get("/api/state").json()) as (page, _, _):
            page.set_viewport_size(size)
            page.locator("#po-open").tap(timeout=4000)
            page.locator("#po-pick").get_by_text("S4", exact=True).tap()
            page.locator("#po-drop").get_by_text("G8", exact=True).tap()
            pw.expect(page.locator("#po-btn")).to_have_text("S4 → G8 운반 요청")
            pw.expect(page.locator("#po-drop .chip2[aria-pressed=true]")).to_have_text("G8")
            pw.expect(page.get_by_text("출발은 관제 PC에서 승인합니다.")).to_be_visible()
            for selector in ("#po-pick", "#po-drop", "#po-btn", "#po-close", "#navgo"):
                pw.expect(page.locator(selector)).to_be_in_viewport(ratio=1)
            assert page.locator("#navgo").bounding_box()["height"] < page.locator("#po-btn").bounding_box()["height"]

        waiting_step(http, robot, "S4", "G8")
        robot.set_sensor(1, True)
        snap = http.get("/api/state").json()
        with dashboard(http, "/handoff", snap, clock=True) as (page, _, button):
            page.set_viewport_size(size)
            pw.expect(button).to_be_enabled()
            pw.expect(button).to_have_text("1번 칸 적재 확인")
            pw.expect(page.locator("#order")).to_contain_text("S4 → G8")
            pw.expect(page.locator("#slots .target")).to_contain_text("대상 칸")
            pw.expect(page.locator("#slot-summary")).to_have_text("감지 1/2")
            for selector in ("#order", "#where", "#say", "#slots", "#btn", "#note"):
                pw.expect(page.locator(selector)).to_be_in_viewport(ratio=1)
            assert button.bounding_box()["height"] >= 64
            page.clock.fast_forward(8000)
            pw.expect(button).to_be_disabled()
            pw.expect(page.locator("#slot-summary")).to_have_text("마지막 수신")


def test_phone_requests_then_loads_and_confirms_delivery(db_path):
    import json
    from .conftest import run_mission
    points = DEFAULT_WAYPOINTS["SIM"]
    robot = MockMissionManager(load_waypoints(points), auto_run=False, run_id="", bag_sensors=True)
    with TestClient(create_app(db_path, robot, run_mode="MOCK", waypoints_file=points,
                               map_file="", auto_sync=False)) as http:
        def state():
            return http.get("/api/state").json()

        with dashboard(http, "/handoff", state()) as (page, streams, confirm):
            page.set_default_timeout(3000)
            page.set_viewport_size({"width": 800, "height": 360})

            def update():
                snap = state()
                streams[0].send(json.dumps(snap))
                page.wait_for_function("n => H.snap.read_id === n", arg=snap["read_id"])

            page.locator("#po-open").click()
            pw.expect(page.locator("#po-btn")).to_be_disabled()
            page.locator("#po-pick [data-id=S1]").tap()
            page.locator("#po-drop [data-id=G5]").tap()
            page.locator("#po-btn").tap()
            pw.expect(page.locator("#my-order")).to_contain_text("승인 대기")
            snap = state()
            assert snap["job_requests"][0]["origin"] == "phone"
            assert not snap["a_state"]["run_authorized"]
            run_mission(http, robot)
            first = robot.claim_next_goal()
            update()
            pw.expect(page.locator("#say")).to_contain_text("S1")
            pw.expect(page.locator("#trip-next")).to_contain_text("G5")
            pw.expect(page.locator("#my-order")).to_contain_text("수거 중")
            robot.arrive(first["step_id"])
            update()
            pw.expect(confirm).to_be_disabled()
            robot.set_sensor(1, True)
            update()
            pw.expect(confirm).to_have_text("1번 칸 적재 확인")
            confirm.tap()
            pw.expect(page.locator("#my-order")).to_contain_text("적재 완료")
            delivery = robot.claim_next_goal()
            update()
            pw.expect(page.locator("#say")).to_contain_text("G5")
            pw.expect(page.locator("#trip-next")).to_contain_text("HOME")
            robot.arrive(delivery["step_id"])
            update()
            pw.expect(confirm).to_be_disabled()
            robot.set_sensor(1, False)
            update()
            pw.expect(confirm).to_have_text("1번 칸 짐 인수 확인")
            confirm.tap()
            pw.expect(page.locator("#my-order")).to_contain_text("전달 완료")
            assert len(state()["handoffs"]) == 2
            assert robot.claim_next_goal()["waypoint_id"] == "HOME"
