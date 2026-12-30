"""A 알림 계약의 합성 프레임으로 실제 E 화면 두 개를 검사한다. 외부 서버·기체 연결 없음."""
import json

import pytest
from fastapi.testclient import TestClient

from app.main import DEFAULT_WAYPOINTS, create_app
from .conftest import waiting_step

pw = pytest.importorskip("playwright.sync_api")
from .test_handoff_browser import dashboard  # noqa: E402


@pytest.mark.parametrize("path,screen", [("/", "S"), ("/handoff", "H")])
@pytest.mark.parametrize("mode,slot", [("MOCK", 1), ("SIM", 2)])
def test_unloading_alerts_follow_only_current_server_event(db_path, mock_a, path, screen, mode, slot):
    mock_a.bag_sensors = True
    app = create_app(db_path, mock_a, run_mode=mode, auto_sync=False,
                     waypoints_file=DEFAULT_WAYPOINTS["MOCK"], map_file="")
    with TestClient(app) as http:
        mission, pickup = waiting_step(http, mock_a)
        mock_a.set_sensor(1, True)
        http.post("/api/handoffs", json={"mission_id": mission, "step_id": pickup}).raise_for_status()
        assert mock_a.arrive(mock_a.claim_next_goal()["step_id"])
        snap = http.get("/api/state").json()
        state = snap["a_state"]
        state.update(source=mode, handoff_requires_run=False)
        goal = state["current_goal"]
        goal["attempt_id"] = "attempt-1"
        slots = state["bag_slots"]
        slots.update(target_slot=slot, observed_after_arrival=True)
        if slot == 2:
            slots["jobs"].reverse()
            slots["occupied"].reverse()
        target = {key: goal[key] for key in ("mission_id", "step_id", "attempt_id", "waypoint_id")}
        staff = dict(target, alert_id="first", level="staff", elapsed_sec=30, target_slot=slot)
        control = dict(staff, alert_id="second", level="control", elapsed_sec=60)

        with dashboard(http, path, None, clock=True) as (page, streams, button):
            page.wait_for_function(f"{screen}.sock?.readyState === 1")
            alert = page.locator("#unloading-alert")
            writes = []
            # 화면이 열릴 때 센서 모드를 묻는 빈 요청({})은 조작이 아니므로 세지 않는다 (늦게 도착할 수 있음)
            page.on("request", lambda req: writes.append(req.method) if req.method == "POST" and not (
                req.url.endswith("/api/mock/sensors") and req.post_data == "{}") else None)

            def send(event):
                if event is None:
                    state.pop("unloading_alert", None)
                else:
                    state["unloading_alert"] = event
                snap["read_id"] += 1
                streams[-1].send(json.dumps(snap))
                page.wait_for_function(f"{screen}.snap?.read_id === {snap['read_id']}")

            # A가 30초 미만에 필드를 생략하면 표시하지 않는다.
            send(None)
            pw.expect(alert).to_be_hidden()
            pw.expect(button).to_be_disabled()
            # Count actual Web Audio starts, without relying on a physical speaker.
            page.evaluate("""() => {
                window.pulses = 0;
                const start = OscillatorNode.prototype.start;
                OscillatorNode.prototype.start = function(...args) {
                    window.pulses++;
                    return start.apply(this, args);
                };
            }""")
            page.locator("#unload-toggle").click()
            pw.expect(page.locator("#unload-toggle")).to_have_attribute("aria-label", "알림음 끄기")
            assert page.evaluate("window.pulses") == 2  # user-initiated preview
            for event in (staff, dict(staff, elapsed_sec=59), control, control):
                send(event)
                assert page.evaluate("window.pulses") == (4 if event["level"] == "staff" else 7)
                pw.expect(alert).to_have_count(1)
                pw.expect(alert).to_be_visible()
                pw.expect(alert).to_have_attribute("data-level", event["level"])
                pw.expect(alert).to_contain_text(f"{slot}번 칸")
                pw.expect(alert).to_contain_text("관제" if event["level"] == "control" else "하역")
                pw.expect(button).to_be_disabled()
                if path == "/handoff":
                    pw.expect(alert).to_be_in_viewport(ratio=1)
                    pw.expect(button).to_be_in_viewport(ratio=1)
                if event is control:
                    # 같은 경보를 다시 받더라도 라이브 영역의 텍스트 노드를 교체하지 않는다.
                    assert alert.evaluate("""el => {
                        window.controlMessage ??= el.firstChild;
                        return el.firstChild === window.controlMessage;
                    }""")

            popup = page.locator("#unload-popup")
            pw.expect(popup).to_be_visible()
            pw.expect(popup).to_have_attribute("data-level", "control")
            pw.expect(popup).to_contain_text(f"{slot}번 칸")
            popup.locator(".unload-sound").click()
            pw.expect(popup.locator(".unload-sound")).to_have_text("알림음 켜기")
            popup.locator(".unload-close").click()
            send(control)
            pw.expect(popup).to_be_hidden()
            pw.expect(alert).to_be_visible()
            pw.expect(button).to_be_disabled()
            send(dict(control, alert_id="another"))
            assert page.evaluate("window.pulses") == 7
            pw.expect(popup).to_be_visible()

            for key in target:
                send(dict(control, **{key: "old"}))
                pw.expect(popup).to_be_hidden()
                pw.expect(alert).to_be_hidden()
            for invalid in ({"target_slot": 3 - slot}, {"alert_id": ""}, {"level": "other"},
                            {"elapsed_sec": -1}):
                send(dict(control, **invalid))
                pw.expect(alert).to_be_hidden()
            goal["mission_id"] = "previous-mission"
            send(control)
            pw.expect(alert).to_be_hidden()
            goal["mission_id"] = mission
            state.update(handoff_requires_run=True, run_authorized=False)
            send(control)
            pw.expect(alert).to_be_hidden()
            pw.expect(button).to_be_disabled()
            state.update(handoff_requires_run=False, run_authorized=True)

            send(control)
            pw.expect(alert).to_be_visible()
            streams[-1].close()
            page.wait_for_function(f"!{screen}.ws")
            pw.expect(alert).to_be_hidden()
            page.clock.run_for(2200)
            page.wait_for_function(f"{screen}.sock?.readyState === 1")
            send(control)
            pw.expect(alert).to_be_visible()

            slots["occupied"][slot - 1] = None
            slots["dispatch_ready"] = False
            send(control)
            pw.expect(alert).to_be_hidden()
            pw.expect(button).to_be_disabled()
            slots["occupied"][slot - 1] = False
            slots["handoff_ready"] = True
            send(None)
            pw.expect(alert).to_be_hidden()
            pw.expect(button).to_be_enabled()
            # 칸이 비어도 인계가 끝난 것은 아니다. 확인 전까지 새 경보 없이 행동을 안내한다.
            hint = page.locator("#now-action" if path == "/" else "#sub")
            confirm_text = "하역 확인을 눌러 주세요" if path == "/" else "짐 인수 확인을 눌러 주세요"
            for _ in range(2):
                send(None)
                pw.expect(hint).to_contain_text(confirm_text)
                pw.expect(hint).to_be_in_viewport(ratio=1)
                pw.expect(button).to_be_in_viewport(ratio=1)
                pw.expect(popup).to_be_hidden()
            slots["occupied"][slot - 1] = None
            send(None)
            pw.expect(button).to_be_disabled()
            pw.expect(hint).not_to_contain_text(confirm_text)
            assert not writes and goal["step_id"] not in mock_a.handoff_accept_count
