"""Jazzy A state machine → E SIM HTTP adapter → dashboard HTTP and WebSocket.

The optimizer result, arrivals, monotonic clock, slot observations and HTTP
transport are simulated. No real navigation client or network is used.
"""
from types import SimpleNamespace

import httpx
import pytest
from fastapi.testclient import TestClient

from app.http_mission import HttpMissionClient
from app.main import create_app


@pytest.fixture
def delivery(tmp_path, monkeypatch):
    node_mod = pytest.importorskip("mission_manager.node")
    from logistics_msgs.msg import TaskStep
    from logistics_msgs.srv import OptimizeRoute
    from mission_manager.web_gateway import WebMission
    from rclpy.context import Context
    from rclpy.parameter import Parameter

    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "OFF")
    monkeypatch.setenv("SKIP_DEFAULT_XML", "1")
    monkeypatch.setenv("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp")
    for key in ("ROS_STATIC_PEERS", "ROS_DISCOVERY_SERVER", "ROS_LOCALHOST_ONLY",
                "FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_DEFAULT_PROFILES_FILE"):
        monkeypatch.delenv(key, raising=False)
    now = [100.]
    monkeypatch.setattr(node_mod, "monotonic", lambda: now[0])
    context = Context()
    context.init(args=[], domain_id=116)
    manager = node_mod.MissionManager(context=context, parameter_overrides=[
        Parameter("database_path", value=str(tmp_path / "a.db")),
        Parameter("max_payload_bags", value=2),
        Parameter("monitor_bag_slots", value=True)])
    try:
        state = manager.state
        steps = []
        for job in ("a", "b"):
            steps.extend([
                TaskStep(job_id=job, step_id=job+"-p", kind=TaskStep.PICKUP, waypoint_id="S4"),
                TaskStep(job_id=job, step_id=job+"-d", kind=TaskStep.DROPOFF,
                         waypoint_id="G8", prerequisite_ids=[job+"-p"])])
        state.add_steps(steps)
        req = state.request("HOME", "demo")
        assert state.apply(OptimizeRoute.Response(
            success=True, mission_id=req.mission_id, request_id=req.request_id,
            base_version=req.base_version, cost_revision=req.cost_revision, method="mock",
            estimated_distance_m=1.0, ordered_step_ids=["a-p", "b-p", "b-d", "a-d"]))
        sent = []
        service = SimpleNamespace(service_is_ready=lambda: True)
        navigation = SimpleNamespace(dispatch_client=service, lookup_client=service, dispatch=sent.append)
        manager.optimizer.service_is_ready = lambda: True
        gateway = WebMission(manager, navigation, "demo", {"S4", "G8", "HOME"})
        manager.observe_slots(False, False)
        assert gateway.run(state.mission_id)["outcome"] == "accepted"
        for step, pair in (("a-p", (True, False)), ("b-p", (True, True))):
            gateway.advance()
            assert manager.arrive(step)
            manager.observe_slots(*pair)
            assert gateway.handoff(state.mission_id, step, step)["outcome"] == "accepted"
        gateway.advance()
        assert manager.arrive("b-d")
        manager.observe_slots(True, True)
        yield now, gateway, sent
    finally:
        manager.destroy_node()
        context.shutdown()


def test_alert_survives_gateway_and_websocket_rejoin(delivery, db_path):
    now, gateway, sent = delivery
    snapshot = {}

    def read(request):
        assert (request.method, request.url.path) == ("GET", "/v1/state")
        return httpx.Response(200, json=snapshot)

    client = HttpMissionClient("http://gateway.test", transport=httpx.MockTransport(read))
    with TestClient(create_app(db_path, client, "SIM", False)) as http:
        def check():
            # A owns its SQLite connection in this test thread.
            nonlocal snapshot
            snapshot = gateway.snapshot()
            with http.websocket_connect("/ws") as ws:
                for frame in (ws.receive_json(), http.get("/api/state").json()):
                    assert frame["a_connected"]
                    assert frame["a_state"] == snapshot
            return snapshot.get("unloading_alert")

        alerts = {}
        for tick in range(1, 121):
            now[0] += .5
            gateway.manager.observe_slots(True, True)
            gateway.advance()
            if tick in (58, 60, 118, 120):
                alerts[tick // 2] = check()
        assert alerts[29] is None
        assert alerts[30]["level"] == "staff"
        assert alerts[30]["target_slot"] == 2
        assert alerts[30]["alert_id"] == alerts[59]["alert_id"]
        assert alerts[60]["level"] == "control"
        assert alerts[60]["alert_id"] != alerts[30]["alert_id"]
        assert check() == alerts[60]
        gateway.manager.observe_slots(True, False)
        assert check() is None
        assert snapshot["waiting_confirmation"]
        assert len(sent) == 3


@pytest.mark.parametrize("path", ["/", "/handoff"])
def test_control_alert_from_sim_state_in_browser(delivery, db_path, path):
    """Do not patch any fields between the A snapshot and the browser."""
    from .test_handoff_browser import dashboard, pw

    now, gateway, sent = delivery
    for _ in range(120):
        now[0] += .5
        gateway.manager.observe_slots(True, True)
        gateway.advance()
    snapshot = gateway.snapshot()
    client = HttpMissionClient("http://gateway.test", transport=httpx.MockTransport(
        lambda request: httpx.Response(200, json=snapshot)))
    with TestClient(create_app(db_path, client, "SIM", False)) as http:
        with http.websocket_connect("/ws") as ws:
            frame = ws.receive_json()
        with dashboard(http, path, frame) as (page, _, button):
            alert = page.locator("#unloading-alert")
            pw.expect(alert).to_be_visible()
            pw.expect(alert).to_have_attribute("data-level", "control")
            pw.expect(alert).to_contain_text("2번 칸")
            pw.expect(button).to_be_disabled()
    assert len(sent) == 3
