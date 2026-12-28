"""Read-only MOCK/SIM reminder panel, with optional local Chromium smoke test."""
import asyncio
import os

from aiohttp.test_utils import TestClient, TestServer
import pytest

from mission_manager.web_gateway import make_app
from test_bag_slots import monitored
from test_unloading import deliver, gateway, wait


def test_read_only_panel(tmp_path):
    async def scenario(bridge):
        async with TestClient(TestServer(make_app(bridge), host='127.0.0.1')) as client:
            response = await client.get('/monitor')
            assert response.status == 200 and response.content_type == 'text/html'
            assert 'no-store' in response.headers['Cache-Control']
            assert "fetch('/v1/state'" in await response.text()
            assert (await client.post('/monitor')).status == 405

    with monitored(tmp_path / 'db') as node:
        bridge, sent = gateway(node)
        asyncio.run(scenario(bridge))
        assert not sent


@pytest.mark.skipif(os.getenv('MOVEIT_TEST_MONITOR') != '1', reason='optional Chromium test')
def test_two_browsers_share_only_one_reminder_per_level(tmp_path, monkeypatch):
    from playwright.async_api import async_playwright

    clock = [100.]
    monkeypatch.setattr('mission_manager.node.monotonic', lambda: clock[0])

    async def check(bridge):
        async with async_playwright() as pw:
            browser = await pw.chromium.launch(executable_path=os.getenv('MOVEIT_CHROMIUM'))
            try:
                pages = [await browser.new_page(viewport={'width': w, 'height': h})
                         for w, h in [(1280, 720), (740, 360)]]

                async def expect(text):
                    for page in pages:
                        await page.get_by_text(text, exact=False).first.wait_for(timeout=5000)
                        assert await page.evaluate(
                            'document.documentElement.scrollWidth <= innerWidth')

                async with TestServer(make_app(bridge), host='127.0.0.1') as server:
                    for page in pages:
                        await page.goto(str(server.make_url('/monitor')))
                    await expect('짐을 꺼내 주세요')
                    wait(clock, bridge, 30)
                    await expect('하역 재알림')
                    await pages[1].reload()
                    await expect('하역 재알림')
                    wait(clock, bridge, 30)
                    await expect('현장 지원')
                    node.observe_slots(True, None)
                    await expect('센서 상태 미확인')
                    node.observe_slots(False, True)
                    await expect('직원 확인 대기')
                    node.state.recovery_required = True
                    await expect('로봇이 계속 움직일 수 있습니다')
                    assert node.state.db.execute(
                        'SELECT COUNT(*) FROM unloading_alerts').fetchone() == (2,)
                await expect('연결 끊김')
            finally:
                await browser.close()

    with monitored(tmp_path / 'db') as node:
        bridge, sent = gateway(node)
        deliver(node, bridge)
        asyncio.run(check(bridge))
        assert len(sent) == 3 and node.state.waiting
