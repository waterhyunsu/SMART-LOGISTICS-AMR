"""Optional Playwright smoke test against a fresh local virtual slot lab."""
import argparse

from playwright.sync_api import expect, sync_playwright


def verify_alerts(page):
    panel = page.context.new_page()
    panel.set_viewport_size({'width': 740, 'height': 360})
    panel.goto('http://127.0.0.1:8012/lab/monitor')
    expect(panel.locator('#message')).to_contain_text('2번 칸')
    for level in ('staff', 'control'):
        page.wait_for_function(
            'level => snap?.a_connected && snap.a_state.unloading_alert?.level === level',
            arg=level, timeout=40000)
        alert = page.evaluate('snap.a_state.unloading_alert')
        assert alert['waypoint_id'] == 'G8' and alert['target_slot'] == 2
        assert alert['elapsed_sec'] >= (30 if level == 'staff' else 60)
        expect(panel.locator('main')).to_have_attribute('data-level', level)
        expect(page.locator('#confirm')).to_be_disabled()
        panel.reload()
        expect(panel.locator('main')).to_have_attribute('data-level', level)
        assert page.evaluate('snap.a_state.unloading_alert.alert_id') == alert['alert_id']
    return panel


def verify(page, *, alerts=False):
    page.goto('http://127.0.0.1:8012/lab/')
    page.set_default_timeout(10000)

    def check(condition):
        page.wait_for_function('snap?.a_connected && (' + condition + ')')

    check("snap.a_state.source==='MOCK' && snap.a_state.bag_slots.dispatch_ready")
    assert page.evaluate('virtual') == [False, False], 'use the virtual lab only'
    assert not page.evaluate('snap.a_state.jobs.length'), 'restart the lab first'
    page.click('#pair')
    check('snap.a_state.jobs.length===2 && snap.a_state.order.length===4')
    page.click('#run')
    for index, target in enumerate([1, 2, 2, 1]):
        check("snap.a_state.waiting_confirmation && "
              f"snap.a_state.steps.filter(s=>s.status==='completed').length==={index}")
        assert page.evaluate('snap.a_state.bag_slots.target_slot') == target
        expect(page.locator('#confirm')).to_be_disabled()
        if index == 0:
            page.click('#s2-1')
            check('snap.a_state.bag_slots.alarm')
            expect(page.locator('#confirm')).to_be_disabled()
            page.click('#s2-x')
            check('snap.a_state.bag_slots.occupied[1]===null')
            expect(page.locator('#confirm')).to_be_disabled()
            page.click('#s2-0')
            check('snap.a_state.bag_slots.occupied[1]===false')
        panel = verify_alerts(page) if alerts and index == 2 else None
        page.click(f'#s{target}-{int(index < 2)}')
        check('snap.a_state.bag_slots.handoff_ready')
        if panel:
            assert not page.evaluate('snap.a_state.unloading_alert')
            expect(panel.locator('#message')).to_contain_text('직원 확인 대기')
            panel.close()
        page.click('#confirm')
    check("snap.a_state.mission_status==='completed'")
    assert page.evaluate("snap.handoffs.filter(h=>h.status==='ACCEPTED').length") == 4
    assert page.evaluate('snap.a_state.bag_slots.jobs') == [None, None]
    page.goto('http://127.0.0.1:8012/')
    expect(page.locator('#mission-status')).to_contain_text('완료')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--alerts', action='store_true', help='hold the G8 bag for 60 seconds')
    args = parser.parse_args()
    with sync_playwright() as playwright:
        browser = playwright.chromium.launch()
        try:
            verify(browser.new_context().new_page(), alerts=args.alerts)
            print('PASS: wrong slot, unknown, four handoffs, HOME, E dashboard')
        finally:
            browser.close()
