"""공항 MOCK에서 좌우 탑승동 사이의 위치는 표시용 경로를 따라간다."""
import pytest
from fastapi.testclient import TestClient

from app.main import DEFAULT_MAPS, DEFAULT_WAYPOINTS, create_app, load_waypoints
from app.mock_mission import MockMissionManager
from .conftest import waiting_step

pw = pytest.importorskip("playwright.sync_api")
from .test_handoff_browser import dashboard  # noqa: E402


def test_mock_position_follows_airport_corridor(db_path):
    points = DEFAULT_WAYPOINTS["SIM"]
    robot = MockMissionManager(load_waypoints(points), auto_run=False, run_id="")
    app = create_app(db_path, robot, run_mode="MOCK", waypoints_file=points,
                     map_file=DEFAULT_MAPS["SIM"], auto_sync=False)
    with TestClient(app) as http:
        mission, step = waiting_step(http, robot, "S1", "G5")
        http.post("/api/handoffs", json={"mission_id": mission, "step_id": step})
        robot.tick()
        robot.move["t0"] -= robot.move["dur"] / 2
        robot.tick()
        snap = http.get("/api/state").json()
        pos = snap["a_state"]["robot"]
        # 대역의 직선 보간 좌표는 지도 밖이다. 운행 로직은 그대로 둔다.
        assert pos["moving_to"] == "G5" and pos["y"] > 9
        with dashboard(http, "/", snap) as (page, _, _):
            page.wait_for_function("S.map?.grid && S.snap", timeout=4000)
            pw.expect(page.locator("#map-gap")).to_be_hidden(timeout=1500)
            label = page.locator("#robot-text").inner_text()
            assert "MOCK 예상 위치" in label
            assert float(label.split(" y ")[1]) < 4  # 두 탑승동을 잇는 중앙 통로
            # 외부에서 받은 좌표는 추정값으로 대체하지 않는다.
            page.evaluate("draw({...S.snap.a_state, source: 'SIM'})")
            assert f'y {pos["y"]:.2f}' in page.locator("#robot-text").inner_text()
            # 실제로 통로가 막히면 경고를 유지하고 위치를 그리지 않는다.
            page.evaluate("S.paths.clear(); S.map.grid.blocked.fill(1); draw(S.snap.a_state)")
            pw.expect(page.locator("#map-gap")).to_be_visible()
            pw.expect(page.locator("#lg-robot")).to_be_hidden()
