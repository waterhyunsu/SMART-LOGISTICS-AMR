"""PR #61 무적재 화면. 실제 E 앱과 휴대폰 뷰포트, 가상 적재함을 사용하며 외부 서버에 접속하지 않는다."""
from urllib.parse import urlsplit

import pytest

pw = pytest.importorskip("playwright.sync_api")


@pytest.fixture
def navigation(make_client, mock_a):
    mock_a.bag_sensors = True
    client = make_client(mock_a)
    nav = client.app.state.nav
    nav.fixture_ready(True)
    client.get("/api/state")

    def serve(route):
        req = route.request
        res = client.request(req.method, urlsplit(req.url).path, json=req.post_data_json)
        route.fulfill(status=res.status_code, body=res.content, content_type=res.headers["content-type"])

    with pw.sync_playwright() as engine:
        try:
            browser = engine.chromium.launch()
        except pw.Error as exc:
            if "Executable doesn't exist" in str(exc):
                pytest.skip("Playwright Chromium 미설치")
            raise
        page = browser.new_page(viewport={"width": 780, "height": 360}, has_touch=True)
        page.route("**/*", serve)
        page.route_web_socket("**/ws", lambda ws: None)
        page.goto("http://127.0.0.1/navigate")
        pw.expect(page.locator("#go")).to_be_enabled()
        yield page, client, nav
        browser.close()


@pytest.mark.parametrize("occupied,reason", [(True, "cargo_on_board"), (None, "cargo_unknown")])
def test_cargo_rejected_before_forwarding_releases_phone(navigation, mock_a, occupied, reason):
    page, client, nav = navigation

    def late_sensor(route):
        # 이동 버튼이 활성화된 후 POST가 E에 도착하기 직전에 적재 상태만 바뀐다.
        mock_a.set_sensor(1, occupied)
        client.get("/api/state")
        route.fallback()

    page.route("**/api/nav/commands", late_sensor, times=1)
    go = page.locator("#go")
    with page.expect_response("**/api/nav/commands") as res:
        go.click()
    assert (res.value.status, res.value.json()["reason"]) == (409, reason)
    page.wait_for_function('!P.sending')
    rejected = res.value.request.post_data_json["command_id"]
    assert nav.accepts == 0 and rejected not in nav.rows
    mock_a.set_sensor(1, False)
    client.get("/api/state")
    page.reload()
    pw.expect(go).to_be_enabled(timeout=3000)
    assert nav.accepts == 0
    with page.expect_response("**/api/nav/commands") as retried:
        go.click()
    assert retried.value.status == 200 and nav.accepts == 1
    assert retried.value.request.post_data_json["command_id"] != rejected


def test_missing_context_disables_actions_even_when_summary_succeeds(navigation):
    page, _, nav = navigation
    page.route("**/api/nav/context", lambda route: route.abort())
    with page.expect_response("**/api/nav/summary") as summary:
        page.wait_for_event("requestfailed", predicate=lambda r: r.url.endswith("/api/nav/context"))
    assert summary.value.ok
    pw.expect(page.locator("#go")).to_be_disabled(timeout=2000)
    pw.expect(page.locator("#home")).to_be_disabled(timeout=2000)
    page.unroute("**/api/nav/context")
    pw.expect(page.locator("#go")).to_be_enabled()
    assert nav.accepts == 0


def test_new_store_cannot_clear_an_unconfirmed_request(navigation):
    page, _, nav = navigation
    # 첫 제출이 끊기고 E DB도 교체됨. A가 접수 여부를 확정할 때까지 조회만 한다.
    page.route("**/api/nav/commands", lambda route: route.abort(), times=1)
    with page.expect_event("requestfailed", predicate=lambda r: r.method == "POST") as lost:
        page.locator("#go").click()
    cmd = lost.value.post_data_json["command_id"]
    page.route("**/api/nav/config", lambda route: route.fulfill(
        json={"store_id": "other", "available": True, "nav_mode": "MOCK", "mock": True}))
    with page.expect_response("**/api/nav/summary"):
        page.reload()
    assert page.evaluate("JSON.parse(localStorage.getItem('moveit.navigate.v1')).mine?.id") == cmd
    pw.expect(page.locator("#go")).to_be_disabled()
    assert nav.accepts == 0


@pytest.mark.parametrize("returned,expected", [(False, "S1"), (True, "HOME")])
def test_arrival_polled_after_pose_change_does_not_override_position(navigation, returned, expected):
    page, client, nav = navigation

    def finish_before_poll(route):
        response = client.post("/api/nav/commands", json=route.request.post_data_json)
        receipt = response.json()
        assert receipt["waypoint_id"] == "S1"
        assert nav.fixture_dispatch()
        assert nav.fixture_result(receipt["command_id"], receipt["goal_uuid"], "ARRIVED")
        if returned:
            nav.fixture_pose(True)  # S1 도착 응답을 조회하기 전에 다른 운행으로 HOME에 돌아왔다.
        route.fulfill(status=response.status_code, json=receipt)

    page.route("**/api/nav/commands", finish_before_poll, times=1)
    page.locator("#go").click()
    page.wait_for_function('P.mine?.r?.state === "ARRIVED"')
    pw.expect(page.locator("#here")).to_have_text(expected, timeout=3000)
    pw.expect(page.locator("#home" if returned else "#go")).to_be_disabled()
    nav.fixture_map("other-map")
    page.wait_for_function('P.ctx?.body?.map_revision === "other-map"')
    pw.expect(page.locator("#here")).to_have_text("지점 미확인")
